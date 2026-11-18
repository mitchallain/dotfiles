/**
 * @file imports for pi context files
 *
 * Mimics Claude Code's `@path/to/file` import behavior for pi's
 * AGENTS.md / CLAUDE.md context files. Pi ships context files verbatim,
 * so lines like `@~/synced-data/CLAUDE.md` are treated as plain text.
 * This extension expands them inline in the system prompt at the start
 * of every agent turn.
 *
 * Rules (kept close to Claude Code's memory imports):
 *   - `@` must be at start-of-line or preceded by whitespace (avoids
 *     matching email addresses, npm scopes like @foo/bar in prose, etc.)
 *   - The referenced path must start with `/`, `~/`, `./`, or `../` — a
 *     reasonable proxy for "this is really a filesystem path, not an
 *     @-mention".
 *   - If the file exists and is readable, the `@path` token is replaced
 *     with the file's contents.
 *   - If it doesn't exist, the token is left untouched.
 *   - Imports are expanded recursively, with cycle detection and a max
 *     depth of 5 (matches Claude Code).
 *   - Fenced code blocks (``` … ```) are skipped so code examples stay
 *     literal.
 *   - Results are cached by absolute-path + mtime, so we don't re-read
 *     files on every turn.
 */

import { readFileSync, realpathSync, statSync } from "node:fs";
import { homedir } from "node:os";
import { basename, dirname, isAbsolute, relative, resolve, sep } from "node:path";
import type { ExtensionAPI, ExtensionContext } from "@earendil-works/pi-coding-agent";

export const MAX_DEPTH = 5;

// Matches `@<path>` where `@` is at SOL or preceded by whitespace, and the
// path begins with `/`, `~/`, `./`, or `../` and continues with non-whitespace.
// The path chars exclude trailing punctuation we never want to capture.
export const IMPORT_RE = /(^|\s)@((?:~\/|\.\.?\/|\/)[^\s)`'"]+)/gm;

// Cache: absolute path -> { mtimeMs, content }
const fileCache = new Map<string, { mtimeMs: number; content: string }>();

/** Clear the file cache. Useful in tests. */
export function clearCache(): void {
	fileCache.clear();
}

function expandTilde(p: string, home: string = homedir()): string {
	if (p === "~") return home;
	if (p.startsWith("~/")) return resolve(home, p.slice(2));
	return p;
}

function resolvePath(
	p: string,
	baseDir: string = process.cwd(),
	home: string = homedir(),
): string {
	const expanded = expandTilde(p, home);
	return isAbsolute(expanded) ? resolve(expanded) : resolve(baseDir, expanded);
}

function isWithin(root: string, target: string): boolean {
	const rel = relative(root, target);
	return rel === "" || (!rel.startsWith(`..${sep}`) && rel !== ".." && !isAbsolute(rel));
}

const ALLOWED_DOTENV_EXAMPLES = new Set([
	".env.example",
	".env.sample",
	".env.template",
	".env.dist",
]);

const SENSITIVE_BASENAMES = new Set([
	".netrc",
	".npmrc",
	".pypirc",
	".git-credentials",
	".credentials.json",
	"secrets.sh",
	"id_rsa",
	"id_ed25519",
	"id_ecdsa",
	"id_dsa",
]);

function isSinglePathSensitive(p: string, home: string): boolean {
	const norm = resolve(p);
	const base = basename(norm);

	if (norm === "/etc/shadow" || norm === "/etc/gshadow") return true;
	if (SENSITIVE_BASENAMES.has(base)) return true;
	if ((base === ".env" || base.startsWith(".env.")) && !ALLOWED_DOTENV_EXAMPLES.has(base)) {
		return true;
	}
	if (/\.(pem|key|p12|pfx)$/i.test(base)) return true;

	if (home) {
		const normHome = resolve(home);
		const sensitiveHomeDirs = [
			resolve(normHome, ".ssh"),
			resolve(normHome, ".gnupg"),
			resolve(normHome, ".aws"),
			resolve(normHome, ".kube"),
			resolve(normHome, ".config", "gh"),
			resolve(normHome, ".config", "gcloud"),
		];
		for (const dir of sensitiveHomeDirs) {
			if (isWithin(dir, norm)) return true;
		}
		if (norm === resolve(normHome, ".docker", "config.json")) return true;
	}

	return false;
}

/**
 * True when `absPath` (or its symlink target) points to a credential/secret
 * file that must never be inlined into an LLM system prompt.
 */
export function isSensitivePath(absPath: string, home: string = homedir()): boolean {
	if (isSinglePathSensitive(absPath, home)) return true;
	try {
		const real = realpathSync(absPath);
		if (real !== absPath && isSinglePathSensitive(real, home)) return true;
	} catch {
		// Non-existent path — lexical check above is sufficient.
	}
	return false;
}

function isUserGlobalContextPath(rawPath: string, home: string): boolean {
	if (!home) return false;
	const normHome = resolve(home);
	const resolved = resolve(expandTilde(rawPath, home));
	return (
		isWithin(resolve(normHome, ".pi"), resolved) ||
		isWithin(resolve(normHome, ".claude"), resolved)
	);
}

export interface ExpandSystemPromptOptions {
	projectTrusted: boolean;
	home?: string;
	cwd?: string;
}

/**
 * Expand `@imports` in `systemPrompt` respecting Pi project trust:
 * - When `projectTrusted` is true, expand across the prompt (still subject to
 *   `isSensitivePath` checks inside `expandImports`).
 * - When `projectTrusted` is false, only expand inside user-global sections
 *   (`<addendum>` and `<project_instructions path="...">` under `~/.pi` or
 *   `~/.claude`), leaving untrusted repo context files untouched.
 *
 * Relative `@./` and `@../` imports inside `<project_instructions path="...">`
 * resolve against that context file's directory; outer sections resolve against
 * `opts.cwd` (defaulting to `process.cwd()`).
 */
export function expandSystemPromptImports(
	systemPrompt: string,
	opts: ExpandSystemPromptOptions,
): string {
	if (!systemPrompt.includes("@")) return systemPrompt;
	const home = opts.home ?? homedir();
	const baseCwd = resolve(opts.cwd ?? process.cwd());
	const projectInstrRe =
		/(<project_instructions\s+path="([^"]+)">)([\s\S]*?)(<\/project_instructions>)/g;

	if (opts.projectTrusted) {
		const chunks: string[] = [];
		let cursor = 0;
		for (const match of systemPrompt.matchAll(projectInstrRe)) {
			const index = match.index ?? 0;
			if (index > cursor) {
				chunks.push(expandImports(systemPrompt.slice(cursor, index), new Set(), 0, home, baseCwd));
			}
			const [, open, instrPath, body, close] = match;
			const resolvedInstr = resolvePath(instrPath, baseCwd, home);
			const seen = new Set<string>([resolvedInstr]);
			chunks.push(`${open}${expandImports(body, seen, 0, home, dirname(resolvedInstr))}${close}`);
			cursor = index + match[0].length;
		}
		if (cursor < systemPrompt.length) {
			chunks.push(expandImports(systemPrompt.slice(cursor), new Set(), 0, home, baseCwd));
		}
		return chunks.join("");
	}

	let result = systemPrompt.replace(
		/(<addendum>)([\s\S]*?)(<\/addendum>)/g,
		(_m, open: string, body: string, close: string) =>
			`${open}${expandImports(body, new Set(), 0, home, baseCwd)}${close}`,
	);
	result = result.replace(
		projectInstrRe,
		(full, open: string, instrPath: string, body: string, close: string) => {
			if (!isUserGlobalContextPath(instrPath, home)) return full;
			const resolvedInstr = resolvePath(instrPath, baseCwd, home);
			const seen = new Set<string>([resolvedInstr]);
			return `${open}${expandImports(body, seen, 0, home, dirname(resolvedInstr))}${close}`;
		},
	);
	return result;
}

function readCached(absPath: string): string | null {
	let stat;
	try {
		stat = statSync(absPath);
	} catch {
		return null;
	}
	if (!stat.isFile()) return null;

	const cached = fileCache.get(absPath);
	if (cached && cached.mtimeMs === stat.mtimeMs) return cached.content;

	let content: string;
	try {
		content = readFileSync(absPath, "utf8");
	} catch {
		return null;
	}
	fileCache.set(absPath, { mtimeMs: stat.mtimeMs, content });
	return content;
}

/**
 * Expand `@path` imports in `text`. Splits on fenced code blocks (``` … ```)
 * so code examples are left literal. Recursive with cycle detection.
 *
 * Exported for testing; callers typically don't need to use this directly.
 */
export function expandImports(
	text: string,
	seen: Set<string> = new Set(),
	depth = 0,
	home: string = homedir(),
	baseDir: string = process.cwd(),
): string {
	if (depth > MAX_DEPTH) return text;

	// Split on fenced code blocks, preserving fences.
	const parts = text.split(/(```[\s\S]*?```)/g);
	return parts
		.map((part) => {
			if (part.startsWith("```")) return part;
			return part.replace(IMPORT_RE, (match, lead: string, rawPath: string) => {
				const abs = resolvePath(rawPath, baseDir, home);
				if (seen.has(abs) || isSensitivePath(abs, home)) {
					// Cycle or sensitive path — leave the original reference verbatim.
					return match;
				}
				const content = readCached(abs);
				if (content === null) return match;
				seen.add(abs);
				const expanded = expandImports(content, seen, depth + 1, home, dirname(abs));
				seen.delete(abs);
				// Preserve the leading whitespace/anchor so surrounding layout stays intact.
				return `${lead}${expanded}`;
			});
		})
		.join("");
}

export default function (pi: ExtensionAPI) {
	pi.on("before_agent_start", (event, ctx: ExtensionContext) => {
		const current = event.systemPrompt;
		if (!current.includes("@")) return;
		const projectTrusted =
			typeof ctx?.isProjectTrusted === "function" ? ctx.isProjectTrusted() : false;
		const next = expandSystemPromptImports(current, {
			projectTrusted,
			cwd: ctx?.cwd,
		});
		if (next === current) return;
		return { systemPrompt: next };
	});
}
