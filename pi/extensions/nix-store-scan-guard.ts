/**
 * nix-store-scan-guard — block recursive traversals rooted at the entire
 * `/nix/store`, or at the whole filesystem root `/`.
 *
 * Problem
 * -------
 * `/nix/store` on a Nix/NixOS box is enormous — hundreds of thousands of
 * derivation outputs, often hundreds of gigabytes. A command like
 * `find /nix/store`, `rg pat /nix/store`, `fd foo /nix/store`, or
 * `grep -r pat /nix/store` walks that entire tree. It pins I/O for minutes,
 * blows the tool-output limit, and burns a turn for nothing. Agents fall into
 * this out of habit (e.g. "search the pi install") when they should scope the
 * search to a SPECIFIC store path like `/nix/store/<hash>-pi-0.80.3/...`.
 *
 * The same failure mode shows up as `find /`, `fd . /`, `rg pat /`, etc. — a
 * scan rooted at the filesystem root, which walks `/nix/store` and every
 * other mount too. That case is blocked the same way.
 *
 * A CLAUDE.md note is advisory; this makes it deterministic. The `tool_call`
 * event fires before bash runs, so we inspect the command and block a
 * whole-store scan with a self-correcting message the model can act on.
 *
 * Scope
 * -----
 * Only recursive-search tools are considered: `find`, `fd`/`fdfind`,
 * `rg`/`ripgrep`, `ag`, and the grep family (`grep`/`egrep`/`fgrep` **only**
 * when given a recursive flag like `-r`/`-R`/`-rn`, plus always-recursive
 * `rgrep`). A command is blocked only when one of its arguments points at the
 * WHOLE store:
 *   - `/nix/store`, `/nix/store/` (trailing slashes), `/nix/store/.`
 *   - a top-level glob: `/nix/store/*`, `/nix/store/*-foo`, or `/nix/store/*` + `/bin`
 *
 * A concrete store path is always allowed, even with globs deeper inside it:
 *   - `/nix/store/dsdk...-pi-0.80.3`
 *   - `/nix/store/dsdk...-pi-0.80.3/lib/.../doc.md` (globs deeper inside are fine)
 *   - `/nix/store/abc-*`  (literal-prefixed glob — the shell narrows it)
 *
 * Or at the WHOLE filesystem root:
 *   - `/`, `//` (trailing slashes), `/.`, `/..`
 *   - a top-level glob: `/*`
 *
 * A concrete top-level directory (`/etc`, `/home`, `/usr/local/...`) is
 * always allowed.
 *
 * Detection is scoped per shell segment and per command word (leading
 * `VAR=val`, `sudo`, `env`, `xargs`, ... wrappers are peeled off first), so an
 * `echo "find /nix/store"` or an unrelated tool in a pipeline is not flagged.
 *
 * Override
 * --------
 * Set `NIX_STORE_SCAN_OK=1` in the environment, or include the marker
 * `nix-store-scan-ok` anywhere in the command, to bypass the guard for a
 * genuinely intentional whole-store scan.
 */

import type { BashToolCallEvent, ExtensionAPI, ToolCallEvent } from "@earendil-works/pi-coding-agent";

const BYPASS_MARKER = "nix-store-scan-ok";

/** Tools that recurse into a directory tree by default. */
const RECURSIVE_SEARCH_TOOLS = new Set(["find", "fd", "fdfind", "rg", "ripgrep", "ag"]);
/** grep family — only dangerous with a recursive flag (except always-recursive rgrep). */
const GREP_TOOLS = new Set(["grep", "egrep", "fgrep", "rgrep"]);

const ENV_OPTS_WITH_ARG = new Set(["-u", "-C", "-S", "--unset", "--chdir", "--split-string"]);
const SUDO_OPTS_WITH_ARG = new Set([
	"-u",
	"--user",
	"-g",
	"--group",
	"-C",
	"--close-from",
	"-D",
	"--chdir",
	"-R",
	"--chroot",
	"-T",
	"--command-timeout",
	"-h",
	"--host",
	"-p",
	"--prompt",
	"-r",
	"--role",
	"-t",
	"--type",
	"-U",
	"--other-user",
]);
const DOAS_OPTS_WITH_ARG = new Set(["-u", "-C"]);
const IONICE_OPTS_WITH_ARG = new Set(["-c", "-n", "-p", "-P", "-u", "--class", "--classdata", "--pid", "--pgid", "--uid"]);
const XARGS_OPTS_WITH_ARG = new Set([
	"-I",
	"-J",
	"-L",
	"-n",
	"-P",
	"-s",
	"-d",
	"-a",
	"-E",
	"--replace",
	"--max-lines",
	"--max-args",
	"--max-procs",
	"--max-chars",
	"--delimiter",
	"--arg-file",
	"--eof",
]);

const RG_SHORT_OPTS_WITH_ARG = new Set(["e", "f", "E", "m", "j", "g", "d", "t", "T", "A", "B", "C", "M", "r"]);
const RG_LONG_OPTS_WITH_ARG = new Set([
	"--regexp",
	"--file",
	"--pre",
	"--pre-glob",
	"--dfa-size-limit",
	"--encoding",
	"--engine",
	"--max-count",
	"--regex-size-limit",
	"--threads",
	"--glob",
	"--iglob",
	"--ignore-file",
	"--max-depth",
	"--max-filesize",
	"--type",
	"--type-not",
	"--type-add",
	"--type-clear",
	"--after-context",
	"--before-context",
	"--color",
	"--colors",
	"--context",
	"--context-separator",
	"--field-context-separator",
	"--field-match-separator",
	"--hostname-bin",
	"--hyperlink-format",
	"--max-columns",
	"--path-separator",
	"--replace",
	"--sort",
	"--sortr",
	"--generate",
]);
const RG_NO_PATTERN_LONG_OPTS = new Set(["--files", "--type-list", "--pcre2-version"]);

const GREP_SHORT_OPTS_WITH_ARG = new Set(["e", "f", "m", "A", "B", "C", "d", "D"]);
const GREP_LONG_OPTS_WITH_ARG = new Set([
	"--regexp",
	"--file",
	"--max-count",
	"--after-context",
	"--before-context",
	"--context",
	"--color",
	"--colour",
	"--devices",
	"--directories",
	"--exclude",
	"--exclude-from",
	"--exclude-dir",
	"--include",
	"--label",
	"--binary-files",
]);

const FD_SHORT_OPTS_WITH_ARG = new Set(["d", "E", "t", "e", "S", "o", "c", "j", "C"]);
const FD_LONG_OPTS_WITH_ARG = new Set([
	"--and",
	"--max-depth",
	"--min-depth",
	"--exact-depth",
	"--exclude",
	"--type",
	"--extension",
	"--size",
	"--changed-within",
	"--change-newer-than",
	"--newer",
	"--changed-after",
	"--changed-before",
	"--change-older-than",
	"--older",
	"--owner",
	"--format",
	"--batch-size",
	"--ignore-file",
	"--color",
	"--ignore-contain",
	"--threads",
	"--max-results",
	"--base-directory",
	"--path-separator",
	"--search-path",
]);

const AG_SHORT_OPTS_WITH_ARG = new Set(["A", "B", "C", "G", "g", "m", "p"]);
const AG_LONG_OPTS_WITH_ARG = new Set([
	"--after",
	"--before",
	"--context",
	"--depth",
	"--file-search-regex",
	"--filename-pattern",
	"--ignore",
	"--ignore-dir",
	"--max-count",
	"--path-to-ignore",
	"--workers",
]);

interface ShellToken {
	raw: string;
	value: string;
	quoted: boolean;
	isRedirect?: boolean;
	redirectNeedsTarget?: boolean;
}

function isBashToolCall(event: ToolCallEvent): event is BashToolCallEvent {
	return event.toolName === "bash";
}

/** Strip a single layer of surrounding quotes from a token. */
function stripQuotes(token: string): string {
	return token.replace(/^['"]/, "").replace(/['"]$/, "");
}

/** Strip a leading path so `/nix/store/.../bin/find` compares equal to `find`. */
function basename(value: string): string {
	const cleaned = stripQuotes(value);
	return cleaned.split("/").pop() ?? cleaned;
}

/**
 * True when a token points at the WHOLE filesystem root `/` rather than some
 * specific subtree. Accepted forms: `/`, `/.`, `/..`, any of those with
 * extra trailing slashes, and a top-level glob (`/*`).
 */
export function isWholeRootPath(token: string): boolean {
	const t = stripQuotes(token);
	if (!t.startsWith("/")) return false;

	const afterSlashes = t.replace(/^\/+/, "");
	if (afterSlashes === "") return true; // "/", "//", ...
	if (afterSlashes === "." || afterSlashes === "..") return true; // "/.", "/.."

	const firstComponent = afterSlashes.split("/")[0];
	// A glob that begins the first component spans the whole filesystem.
	if (/^[*?\[]/.test(firstComponent)) return true;

	return false;
}

/**
 * True when a token points at the WHOLE `/nix/store` rather than a specific
 * derivation output. See the module header for the exact accepted forms.
 */
export function isWholeNixStorePath(token: string): boolean {
	const t = stripQuotes(token);
	if (!t.startsWith("/nix/store")) return false;

	const rest = t.slice("/nix/store".length);
	if (rest === "") return true; // exactly /nix/store
	if (!rest.startsWith("/")) return false; // /nix/storefoo — not the store

	const afterSlashes = rest.replace(/^\/+/, "");
	if (afterSlashes === "") return true; // /nix/store/ (trailing slashes only)

	const firstComponent = afterSlashes.split("/")[0];
	if (firstComponent === "." || firstComponent === "..") return true; // /nix/store/.
	// A glob that begins the first component spans the whole store
	// (`*`, `**`, `*-foo`). A literal-prefixed glob (`abc-*`) is narrowed by the
	// shell to a handful of concrete outputs, so it is left alone.
	if (/^[*?\[]/.test(firstComponent)) return true;

	return false; // concrete derivation directory → specific path, allowed
}

const REDIRECT_OPS = ["<<<", "<<-", ">>", ">&", "<&", "<>", ">|", "<<", "&>>", "&>", ">", "<"];

function matchRedirectOp(command: string, index: number): string | null {
	for (const op of REDIRECT_OPS) {
		if (command.startsWith(op, index)) return op;
	}
	return null;
}

/**
 * Tokenize a shell command into top-level segments, respecting single quotes,
 * double quotes, backslash escapes (including `\\\n` line continuations),
 * `#` comments, I/O redirections, and segment separators.
 */
function tokenizeSegments(command: string): ShellToken[][] {
	const segments: ShellToken[][] = [];
	let currentSegment: ShellToken[] = [];

	let inToken = false;
	let tokenStart = 0;
	let value = "";
	let quoted = false;

	const flushToken = (end: number) => {
		if (!inToken) return;
		currentSegment.push({
			raw: command.slice(tokenStart, end),
			value,
			quoted,
		});
		inToken = false;
		value = "";
		quoted = false;
	};

	const flushSegment = (end: number) => {
		flushToken(end);
		if (currentSegment.length > 0) {
			const cleaned: ShellToken[] = [];
			for (let k = 0; k < currentSegment.length; k++) {
				const tok = currentSegment[k];
				if (tok.isRedirect) continue;
				if (tok.redirectNeedsTarget) {
					k += 1;
					continue;
				}
				cleaned.push(tok);
			}
			if (cleaned.length > 0) segments.push(cleaned);
			currentSegment = [];
		}
	};

	let i = 0;
	while (i < command.length) {
		const ch = command[i];

		if (ch === "\\" && command[i + 1] === "\n") {
			i += 2;
			continue;
		}

		if (!inToken) {
			if (ch === " " || ch === "\t" || ch === "\r") {
				i += 1;
				continue;
			}
			if (ch === "#") {
				while (i < command.length && command[i] !== "\n") i += 1;
				continue;
			}
		}

		const canStartRedirect =
			(!inToken && (ch === "<" || ch === ">" || (ch === "&" && command[i + 1] === ">"))) ||
			(inToken && !quoted && /^\d+$/.test(value) && (ch === "<" || ch === ">"));
		if (canStartRedirect) {
			const op = matchRedirectOp(command, i);
			if (op) {
				const redirStart = inToken ? tokenStart : i;
				inToken = false;
				value = "";
				quoted = false;
				i += op.length;
				const targetStart = i;
				while (i < command.length) {
					const tc = command[i];
					if (
						tc === " " ||
						tc === "\t" ||
						tc === "\r" ||
						tc === "\n" ||
						tc === ";" ||
						tc === "|" ||
						tc === "&" ||
						tc === "(" ||
						tc === ")" ||
						tc === "`" ||
						tc === "<" ||
						tc === ">"
					) {
						break;
					}
					if (tc === "'") {
						i += 1;
						while (i < command.length && command[i] !== "'") i += 1;
						if (i < command.length) i += 1;
					} else if (tc === '"') {
						i += 1;
						while (i < command.length && command[i] !== '"') {
							if (command[i] === "\\" && i + 1 < command.length) i += 2;
							else i += 1;
						}
						if (i < command.length) i += 1;
					} else if (tc === "\\" && i + 1 < command.length) {
						i += 2;
					} else {
						i += 1;
					}
				}
				const hasAttachedTarget = i > targetStart;
				currentSegment.push({
					raw: command.slice(redirStart, i),
					value: command.slice(redirStart, i),
					quoted: false,
					isRedirect: hasAttachedTarget,
					redirectNeedsTarget: !hasAttachedTarget,
				});
				continue;
			}
		}

		if (ch === "\n" || ch === ";" || ch === "(" || ch === ")" || ch === "`") {
			flushSegment(i);
			i += 1;
			continue;
		}
		if (ch === "|") {
			flushSegment(i);
			i += command[i + 1] === "|" ? 2 : 1;
			continue;
		}
		if (ch === "&") {
			flushSegment(i);
			i += command[i + 1] === "&" ? 2 : 1;
			continue;
		}

		if (ch === " " || ch === "\t" || ch === "\r") {
			flushToken(i);
			i += 1;
			continue;
		}

		if (ch === "'") {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			i += 1;
			while (i < command.length && command[i] !== "'") {
				value += command[i];
				i += 1;
			}
			if (i < command.length) i += 1;
			continue;
		}

		if (ch === '"') {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			i += 1;
			while (i < command.length && command[i] !== '"') {
				if (command[i] === "\\" && i + 1 < command.length) {
					const next = command[i + 1];
					if (next === "\n") {
						i += 2;
					} else if (next === '"' || next === "\\" || next === "$" || next === "`") {
						value += next;
						i += 2;
					} else {
						value += command[i];
						i += 1;
					}
				} else {
					value += command[i];
					i += 1;
				}
			}
			if (i < command.length) i += 1;
			continue;
		}

		if (ch === "\\") {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			if (i + 1 < command.length) {
				value += command[i + 1];
				i += 2;
			} else {
				value += "\\";
				i += 1;
			}
			continue;
		}

		if (!inToken) {
			inToken = true;
			tokenStart = i;
		}
		value += ch;
		i += 1;
	}

	flushSegment(command.length);
	return segments;
}

function isEnvAssignment(token: ShellToken): boolean {
	return !token.quoted && /^[A-Za-z_][A-Za-z0-9_]*=/.test(token.value);
}

/**
 * Peel leading `VAR=val` assignments and wrapper commands (`sudo`, `doas`,
 * `env`, `timeout`, `xargs`, ..., plus their flags and flag arguments) off a
 * token list and return the real command token and its arguments.
 */
function resolveCommand(tokens: ShellToken[]): { tool: string | null; args: ShellToken[] } {
	let idx = 0;
	while (idx < tokens.length) {
		if (isEnvAssignment(tokens[idx])) {
			idx += 1;
			continue;
		}

		const cmd = basename(tokens[idx].value);

		if (cmd === "env") {
			idx += 1;
			while (idx < tokens.length) {
				const tok = tokens[idx];
				const v = tok.value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (isEnvAssignment(tok)) {
					idx += 1;
					continue;
				}
				if (ENV_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "sudo") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (SUDO_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "doas") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (DOAS_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "command") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v.startsWith("-") && v !== "-") {
					if (/^-[A-Za-z]*[vV]/.test(v)) return { tool: null, args: [] };
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "builtin" || cmd === "exec" || cmd === "nohup" || cmd === "time") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (cmd === "exec" && v === "-a") {
					idx += 2;
					continue;
				}
				if (cmd === "time" && (v === "-f" || v === "-o" || v === "--format" || v === "--output")) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "nice") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-n" || v === "--adjustment") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "ionice") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (IONICE_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "timeout") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-k" || v === "-s" || v === "--kill-after" || v === "--signal") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			idx += 1; // mandatory DURATION argument
			continue;
		}

		if (cmd === "stdbuf") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-i" || v === "-o" || v === "-e" || v === "--input" || v === "--output" || v === "--error") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "xargs") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (XARGS_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		return { tool: tokens[idx].value, args: tokens.slice(idx + 1) };
	}
	return { tool: null, args: [] };
}

/** Extract starting-point paths from `find` (tokens before the first predicate/operator). */
function extractFindPaths(args: ShellToken[]): string[] {
	let i = 0;
	while (i < args.length) {
		const v = args[i].value;
		if (v === "--") {
			i += 1;
			break;
		}
		if (v === "-D") {
			i += 2;
			continue;
		}
		if (v === "-H" || v === "-L" || v === "-P" || /^-O\d*$/.test(v)) {
			i += 1;
			continue;
		}
		break;
	}

	const paths: string[] = [];
	while (i < args.length) {
		const v = args[i].value;
		if (v === "!" || v === "(" || v === ")" || v === "," || v.startsWith("-")) {
			break;
		}
		paths.push(v);
		i += 1;
	}
	return paths;
}

/** Extract search-root paths from `fd`/`fdfind`. */
function extractFdPaths(args: ShellToken[]): string[] {
	const explicitPaths: string[] = [];
	const positionals: string[] = [];
	let expecting: "ignore" | "path" | null = null;
	let endOfOptions = false;

	for (let i = 0; i < args.length; i++) {
		const v = args[i].value;

		if (expecting) {
			if (expecting === "path") explicitPaths.push(v);
			expecting = null;
			continue;
		}

		if (endOfOptions) {
			positionals.push(v);
			continue;
		}

		if (v === "--") {
			endOfOptions = true;
			continue;
		}

		// `-x`/`--exec` and `-X`/`--exec-batch` consume command tokens up to `;` (escaped `\;`).
		if (v === "-x" || v === "--exec" || v === "-X" || v === "--exec-batch") {
			i += 1;
			while (i < args.length && args[i].value !== ";") i += 1;
			continue;
		}

		if (v.startsWith("--")) {
			const eq = v.indexOf("=");
			if (eq !== -1) {
				const opt = v.slice(0, eq);
				const val = v.slice(eq + 1);
				if (opt === "--search-path" || opt === "--base-directory") {
					explicitPaths.push(val);
				}
				continue;
			}
			if (v === "--search-path" || v === "--base-directory") {
				expecting = "path";
			} else if (FD_LONG_OPTS_WITH_ARG.has(v)) {
				expecting = "ignore";
			}
			continue;
		}

		if (v.startsWith("-") && v !== "-") {
			const chars = v.slice(1);
			for (let k = 0; k < chars.length; k++) {
				const ch = chars[k];
				if (ch === "x" || ch === "X") {
					i += 1;
					while (i < args.length && args[i].value !== ";") i += 1;
					break;
				}
				if (FD_SHORT_OPTS_WITH_ARG.has(ch)) {
					if (k < chars.length - 1) {
						if (ch === "C") explicitPaths.push(chars.slice(k + 1));
					} else {
						expecting = ch === "C" ? "path" : "ignore";
					}
					break;
				}
			}
			continue;
		}

		positionals.push(v);
	}

	// First positional in `fd [pattern] [path]...` is the search pattern.
	return [...explicitPaths, ...positionals.slice(1)];
}

/** Extract search-root paths from `rg`/`ripgrep`. */
function extractRgPaths(args: ShellToken[]): string[] {
	const positionals: string[] = [];
	let expectingArg = false;
	let endOfOptions = false;
	let patternProvidedOrOmitted = false;

	for (const tok of args) {
		const v = tok.value;

		if (expectingArg) {
			expectingArg = false;
			continue;
		}
		if (endOfOptions) {
			positionals.push(v);
			continue;
		}
		if (v === "--") {
			endOfOptions = true;
			continue;
		}
		if (v.startsWith("--")) {
			const eq = v.indexOf("=");
			const opt = eq === -1 ? v : v.slice(0, eq);
			if (opt === "--regexp" || opt === "--file" || RG_NO_PATTERN_LONG_OPTS.has(opt) || opt === "--generate") {
				patternProvidedOrOmitted = true;
			}
			if (eq === -1 && RG_LONG_OPTS_WITH_ARG.has(opt)) {
				expectingArg = true;
			}
			continue;
		}
		if (v.startsWith("-") && v !== "-") {
			const chars = v.slice(1);
			for (let k = 0; k < chars.length; k++) {
				const ch = chars[k];
				if (ch === "e" || ch === "f") {
					patternProvidedOrOmitted = true;
				}
				if (RG_SHORT_OPTS_WITH_ARG.has(ch)) {
					if (k === chars.length - 1) expectingArg = true;
					break;
				}
			}
			continue;
		}

		positionals.push(v);
	}

	return patternProvidedOrOmitted ? positionals : positionals.slice(1);
}

/** Extract search-root paths from `ag`. */
function extractAgPaths(args: ShellToken[]): string[] {
	const positionals: string[] = [];
	let expectingArg = false;
	let endOfOptions = false;
	let filenamePatternMode = false;

	for (const tok of args) {
		const v = tok.value;

		if (expectingArg) {
			expectingArg = false;
			continue;
		}
		if (endOfOptions) {
			positionals.push(v);
			continue;
		}
		if (v === "--") {
			endOfOptions = true;
			continue;
		}
		if (v.startsWith("--")) {
			const eq = v.indexOf("=");
			const opt = eq === -1 ? v : v.slice(0, eq);
			if (opt === "--filename-pattern") filenamePatternMode = true;
			if (eq === -1 && AG_LONG_OPTS_WITH_ARG.has(opt)) {
				expectingArg = true;
			}
			continue;
		}
		if (v.startsWith("-") && v !== "-") {
			const chars = v.slice(1);
			for (let k = 0; k < chars.length; k++) {
				const ch = chars[k];
				if (ch === "g") filenamePatternMode = true;
				if (AG_SHORT_OPTS_WITH_ARG.has(ch)) {
					if (k === chars.length - 1) expectingArg = true;
					break;
				}
			}
			continue;
		}

		positionals.push(v);
	}

	return filenamePatternMode ? positionals : positionals.slice(1);
}

/** Parse `grep`/`egrep`/`fgrep`/`rgrep` options, returning recursion status and search paths. */
function parseGrepArgs(base: string, args: ShellToken[]): { recursive: boolean; paths: string[] } {
	const positionals: string[] = [];
	let recursive = base === "rgrep";
	let expecting: "ignore" | "directories" | null = null;
	let endOfOptions = false;
	let explicitPattern = false;

	for (const tok of args) {
		const v = tok.value;

		if (expecting) {
			if (expecting === "directories" && v === "recurse") recursive = true;
			expecting = null;
			continue;
		}
		if (endOfOptions) {
			positionals.push(v);
			continue;
		}
		if (v === "--") {
			endOfOptions = true;
			continue;
		}
		if (v.startsWith("--")) {
			const eq = v.indexOf("=");
			const opt = eq === -1 ? v : v.slice(0, eq);
			const val = eq === -1 ? null : v.slice(eq + 1);
			if (opt === "--recursive" || opt === "--dereference-recursive") {
				recursive = true;
			} else if (opt === "--directories" && val === "recurse") {
				recursive = true;
			}
			if (opt === "--regexp" || opt === "--file") {
				explicitPattern = true;
			}
			if (eq === -1 && GREP_LONG_OPTS_WITH_ARG.has(opt)) {
				expecting = opt === "--directories" ? "directories" : "ignore";
			}
			continue;
		}
		if (v.startsWith("-") && v !== "-") {
			const chars = v.slice(1);
			for (let k = 0; k < chars.length; k++) {
				const ch = chars[k];
				if (ch === "r" || ch === "R") {
					recursive = true;
					continue;
				}
				if (ch === "e" || ch === "f") {
					explicitPattern = true;
				}
				if (GREP_SHORT_OPTS_WITH_ARG.has(ch)) {
					if (k < chars.length - 1) {
						if (ch === "d" && chars.slice(k + 1) === "recurse") recursive = true;
					} else {
						expecting = ch === "d" ? "directories" : "ignore";
					}
					break;
				}
			}
			continue;
		}

		positionals.push(v);
	}

	return {
		recursive,
		paths: explicitPattern ? positionals : positionals.slice(1),
	};
}

/**
 * Return the offending `{ tool, path, kind }` for the first recursive-search
 * command in `command` that is rooted at the whole `/nix/store` or the whole
 * filesystem root `/`, or null if none.
 */
export function findWholeStoreScan(
	command: string,
): { tool: string; path: string; kind: "store" | "root" } | null {
	for (const segment of tokenizeSegments(command)) {
		const { tool, args } = resolveCommand(segment);
		if (!tool) continue;

		const base = basename(tool);
		const isRecursiveTool = RECURSIVE_SEARCH_TOOLS.has(base);
		const isGrep = GREP_TOOLS.has(base);
		if (!isRecursiveTool && !isGrep) continue;

		let candidatePaths: string[] = [];
		if (base === "find") {
			candidatePaths = extractFindPaths(args);
		} else if (base === "fd" || base === "fdfind") {
			candidatePaths = extractFdPaths(args);
		} else if (base === "rg" || base === "ripgrep") {
			candidatePaths = extractRgPaths(args);
		} else if (base === "ag") {
			candidatePaths = extractAgPaths(args);
		} else if (isGrep) {
			const parsed = parseGrepArgs(base, args);
			if (!parsed.recursive) continue;
			candidatePaths = parsed.paths;
		}

		for (const p of candidatePaths) {
			if (isWholeNixStorePath(p)) return { tool: base, path: stripQuotes(p), kind: "store" };
			if (isWholeRootPath(p)) return { tool: base, path: stripQuotes(p), kind: "root" };
		}
	}
	return null;
}

export default function nixStoreScanGuard(pi: ExtensionAPI) {
	pi.on("tool_call", (event) => {
		if (!isBashToolCall(event)) return;

		const command = event.input.command;
		if (!command) return;

		if (process.env.NIX_STORE_SCAN_OK || command.includes(BYPASS_MARKER)) return;

		const hit = findWholeStoreScan(command);
		if (!hit) return;

		if (hit.kind === "root") {
			return {
				block: true,
				reason:
					`Blocked \`${hit.tool}\` recursing over the entire filesystem root \`${hit.path}\`. ` +
					`A whole-root scan walks every mount (including \`/nix/store\`, \`/proc\`, network ` +
					`mounts, etc.), pinning I/O for minutes and flooding the output. Scope the search to a ` +
					`SPECIFIC directory instead (e.g. your repo, \`~\`, or a known install prefix). If you ` +
					`really must scan the whole filesystem, add the marker \`# ${BYPASS_MARKER}\` or set ` +
					`NIX_STORE_SCAN_OK=1 to bypass this guard.`,
			};
		}

		return {
			block: true,
			reason:
				`Blocked \`${hit.tool}\` recursing over the entire \`${hit.path}\`. The Nix ` +
				`store holds hundreds of thousands of derivation outputs (often hundreds of GB); ` +
				`scanning all of it pins I/O for minutes and floods the output. ` +
				`Scope the search to a SPECIFIC store path instead — e.g. ` +
				`\`${hit.tool} ... /nix/store/<hash>-<name>/...\` (a concrete package dir), which is ` +
				`allowed. To find which package provides a file, use \`nix-locate\`/\`nix-index\`. ` +
				`If you really must scan the whole store, add the marker \`# ${BYPASS_MARKER}\` ` +
				`or set NIX_STORE_SCAN_OK=1 to bypass this guard.`,
		};
	});
}

