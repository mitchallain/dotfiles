/**
 * Hybrid `@` file/directory autocomplete provider for Pi.
 *
 * Combines Pi's built-in `CombinedAutocompleteProvider` (`fd`/filesystem-backed)
 * with FFF's indexed fuzzy + frecency search (`@ff-labs/pi-fff` SDK):
 *
 *   1. Explicit filesystem paths (`@/...`, `@~/...`, `@./...`, `@../...`) and
 *      trailing-slash directory listings (`@docs/`, `@pi/extensions/`) delegate
 *      to Pi's built-in provider (supplemented with immediate on-disk entries
 *      when `.gitignore` hides a directory or file, such as `@.claude/`).
 *   2. Workspace queries (`@`, `@custom`, `@pi/ext/cp`) use FFF's `mixedSearch`
 *      for fuzzy subsequence + git-status + frecency ranking, filtering out the
 *      bogus empty root directory entry (`relativePath === ""`) and pruning weak
 *      scattered subsequence noise when strong matches exist.
 *   3. Scoped directory queries (`@docs/tok` where `docs/` exists under `cwd`)
 *      use FFF's path-scoped syntax (`"docs/ tok"`) and clamp results to
 *      `docs/...` so unrelated directories never leak in.
 *   4. Immediate unindexed files in `cwd` (or a scoped directory) that FFF/fd
 *      skip due to `.gitignore` — such as `HANDOFF.md`, `AUDIT.md`, or
 *      `CLAUDE.local.md` — are surfaced when their names match the query.
 */

import * as fs from "node:fs";
import * as os from "node:os";
import * as path from "node:path";
import { pathToFileURL } from "node:url";

import type { AutocompleteItem, AutocompleteProvider } from "@earendil-works/pi-tui";

// ---------- FFF structural types ----------

export interface FffFileItem {
	relativePath: string;
	fileName: string;
	gitStatus?: string;
	totalFrecencyScore?: number;
	accessFrecencyScore?: number;
}

export interface FffDirItem {
	relativePath: string;
	dirName: string;
	maxAccessFrecency?: number;
}

export type FffMixedItem =
	| { type: "file"; item: FffFileItem }
	| { type: "directory"; item: FffDirItem };

export interface FffScore {
	total: number;
	baseScore?: number;
	filenameBonus?: number;
	frecencyBoost?: number;
	exactMatch?: boolean;
	matchType?: string;
}

export interface FffMixedSearchResult {
	items: FffMixedItem[];
	scores: FffScore[];
	totalMatched?: number;
	totalFiles?: number;
	totalDirs?: number;
}

export type FffResult<T> = { ok: true; value: T } | { ok: false; error: string };

export interface FffFinderLike {
	readonly isDestroyed?: boolean;
	mixedSearch(query: string, options?: { pageSize?: number }): FffResult<FffMixedSearchResult>;
	waitForScan?(timeoutMs?: number): Promise<FffResult<boolean>>;
	destroy(): void;
}

export interface AtAutocompleteOptions {
	cwd: string;
	getFinder: (cwd: string) => Promise<FffFinderLike | null>;
	maxResults?: number;
}

// ---------- Constants ----------

const DEFAULT_MAX_RESULTS = 20;
const FFF_FETCH_LIMIT = 35;
const SCAN_WAIT_MS = 3_000;

const PATH_DELIMITERS = new Set([" ", "\t", '"', "'", "="]);
const PATH_WRAPPERS: Record<string, string> = {
	"(": ")",
	"[": "]",
	"{": "}",
	"<": ">",
	"`": "`",
};

/** Heavy build/dependency dirs we never surface via unindexed fallback unless typed explicitly. */
const IGNORED_NOISE_DIRS = new Set([
	"node_modules",
	"bower_components",
	".direnv",
	".cache",
	".pytest_cache",
	".mypy_cache",
	".ruff_cache",
	"__pycache__",
	".venv",
	"venv",
	"target",
	"CMakeFiles",
]);

// ---------- `@` prefix parsing ----------

export interface ParsedAtPrefix {
	/** Exact slice in the line to replace on completion (e.g. `"@foo"`, `'@"my dir/foo'`). */
	prefix: string;
	/** Path query without leading `@` or opening `"` (e.g. `"foo"`, `"my dir/foo"`). */
	rawQuery: string;
	/** True when prefix started with `@"`. */
	isQuoted: boolean;
}

function findUnclosedQuoteStart(text: string): number | null {
	let inQuotes = false;
	let quoteStart = -1;
	for (let i = 0; i < text.length; i += 1) {
		if (text[i] === '"') {
			inQuotes = !inQuotes;
			if (inQuotes) quoteStart = i;
		}
	}
	return inQuotes ? quoteStart : null;
}

function isTokenStart(text: string, index: number): boolean {
	let start = index;
	while (start > 0 && PATH_WRAPPERS[text[start - 1] ?? ""]) {
		start -= 1;
	}
	if (start === 0) return true;
	const prev = text[start - 1] ?? "";
	return PATH_DELIMITERS.has(prev) || /\s/u.test(prev);
}

function findLastDelimiter(text: string): number {
	let last = -1;
	for (let i = 0; i < text.length; i += 1) {
		const ch = text[i] ?? "";
		if (PATH_DELIMITERS.has(ch) || /\s/u.test(ch)) {
			last = i;
		}
	}
	return last;
}

function stripLeadingWrappers(token: string): string {
	let result = token;
	while (result.length > 0) {
		const closer = PATH_WRAPPERS[result[0] ?? ""];
		if (!closer || result.includes(closer, 1)) {
			break;
		}
		result = result.slice(1);
	}
	return result;
}

/**
 * Extract an active `@` file-mention token immediately before the cursor.
 * Returns `null` for plain text, email addresses (`a@b.com`), `npm:@pkg`, etc.
 */
export function extractAtMentionPrefix(textBeforeCursor: string): ParsedAtPrefix | null {
	const quoteStart = findUnclosedQuoteStart(textBeforeCursor);
	if (quoteStart !== null) {
		if (quoteStart > 0 && textBeforeCursor[quoteStart - 1] === "@") {
			if (!isTokenStart(textBeforeCursor, quoteStart - 1)) return null;
			return {
				prefix: textBeforeCursor.slice(quoteStart - 1),
				rawQuery: textBeforeCursor.slice(quoteStart + 1),
				isQuoted: true,
			};
		}
		return null;
	}

	const lastDelim = findLastDelimiter(textBeforeCursor);
	const rawToken = lastDelim === -1 ? textBeforeCursor : textBeforeCursor.slice(lastDelim + 1);
	const token = stripLeadingWrappers(rawToken);
	if (!token.startsWith("@")) return null;

	return {
		prefix: token,
		rawQuery: token.slice(1),
		isQuoted: false,
	};
}

/**
 * True when `rawQuery` uses explicit filesystem navigation (`/...`, `~/...`,
 * `./...`, `../...`) that Pi's built-in path provider resolves directly.
 */
export function shouldDelegateAtQueryToBuiltin(rawQuery: string): boolean {
	const norm = rawQuery.replace(/\\/g, "/");
	return (
		norm === "~" ||
		norm.startsWith("~/") ||
		norm.startsWith("/") ||
		norm === "." ||
		norm === ".." ||
		norm.startsWith("./") ||
		norm.startsWith("../")
	);
}

// ---------- Formatting & helpers ----------

function toPosix(p: string): string {
	return p.replace(/\\/g, "/");
}

export function buildAtCompletionValue(relPath: string, isQuoted: boolean): string {
	const needsQuotes = isQuoted || /\s/u.test(relPath);
	return needsQuotes ? `@"${relPath}"` : `@${relPath}`;
}

function isTestFile(relPath: string): boolean {
	const lower = relPath.toLowerCase();
	return (
		lower.includes(".test.") ||
		lower.includes(".spec.") ||
		lower.includes("/__tests__/") ||
		lower.includes("/test-fixtures/")
	);
}

function safeResolveWithinCwd(cwd: string, relPosix: string): string | null {
	const resolvedCwd = path.resolve(cwd);
	const target = path.resolve(resolvedCwd, relPosix);
	const rel = path.relative(resolvedCwd, target);
	if (rel === "" || (!rel.startsWith(`..${path.sep}`) && rel !== ".." && !path.isAbsolute(rel))) {
		return target;
	}
	return null;
}

function isExistingDirWithinCwd(cwd: string, relDirPosix: string): boolean {
	const abs = safeResolveWithinCwd(cwd, relDirPosix);
	if (!abs) return false;
	try {
		return fs.statSync(abs).isDirectory();
	} catch {
		return false;
	}
}

// ---------- Unindexed / gitignored immediate file discovery ----------

interface UnindexedCandidate {
	item: AutocompleteItem;
	relPath: string;
	depth: number;
	/** 0 = exact name/stem, 1 = prefix (>=2 chars), 2 = segment/substring (>=3 chars), 3 = 1-char prefix */
	tier: 0 | 1 | 2 | 3;
	nameLength: number;
}

function stripExtension(fileName: string): string {
	const dot = fileName.indexOf(".");
	return dot > 0 ? fileName.slice(0, dot) : fileName;
}

function scoreImmediateEntry(name: string, query: string): 0 | 1 | 2 | 3 | null {
	const lowerName = name.toLowerCase();
	const lowerQuery = query.toLowerCase();
	const lowerStem = stripExtension(lowerName);

	if (lowerName === lowerQuery || lowerStem === lowerQuery) return 0;

	if (lowerName.startsWith(lowerQuery)) {
		return lowerQuery.length >= 2 ? 1 : 3;
	}

	if (lowerQuery.length >= 3) {
		const normName = lowerName.replace(/[._]/g, "-");
		const normQuery = lowerQuery.replace(/[._]/g, "-");
		const segments = normName.split("-");
		for (let i = 1; i < segments.length; i++) {
			if (segments.slice(i).join("-").startsWith(normQuery)) return 2;
		}
		if (lowerName.includes(lowerQuery)) return 2;
	}

	return null;
}

function readDirEntriesSafe(absDir: string): fs.Dirent[] {
	try {
		return fs.readdirSync(absDir, { withFileTypes: true });
	} catch {
		return [];
	}
}

function resolveEntryIsDirectory(absDir: string, entry: fs.Dirent): boolean {
	if (entry.isDirectory()) return true;
	if (entry.isSymbolicLink()) {
		try {
			return fs.statSync(path.join(absDir, entry.name)).isDirectory();
		} catch {
			return false;
		}
	}
	return false;
}

/**
 * List immediate children of an existing workspace-relative directory `dirPrefix`
 * (ending with `/`), used when trailing-slash `@dir/` targets a gitignored folder
 * or contains gitignored files omitted by `fd`.
 */
function listImmediateDirectoryItems(
	cwd: string,
	dirPrefix: string,
	isQuoted: boolean,
): AutocompleteItem[] {
	const absDir = safeResolveWithinCwd(cwd, dirPrefix);
	if (!absDir) return [];

	const entries = readDirEntriesSafe(absDir);
	const dirs: AutocompleteItem[] = [];
	const files: AutocompleteItem[] = [];

	for (const entry of entries) {
		if (entry.name === ".git") continue;
		const isDir = resolveEntryIsDirectory(absDir, entry);
		const relPath = isDir ? `${dirPrefix}${entry.name}/` : `${dirPrefix}${entry.name}`;
		const label = isDir ? `${entry.name}/` : entry.name;
		const item: AutocompleteItem = {
			value: buildAtCompletionValue(relPath, isQuoted),
			label,
			description: relPath,
		};
		if (isDir) dirs.push(item);
		else files.push(item);
	}

	dirs.sort((a, b) => a.label.localeCompare(b.label));
	files.sort((a, b) => a.label.localeCompare(b.label));
	return [...dirs, ...files];
}

/**
 * Find immediate files/dirs inside `dirPrefix` (`""` for `cwd` root, or `"docs/"`)
 * matching non-empty `subQuery`, so gitignored working docs like `HANDOFF.md` or
 * `AUDIT.md` remain completable via `@`.
 */
function findUnindexedImmediateMatches(
	cwd: string,
	dirPrefix: string,
	subQuery: string,
	isQuoted: boolean,
): UnindexedCandidate[] {
	if (!subQuery) return [];
	const absDir = safeResolveWithinCwd(cwd, dirPrefix || ".");
	if (!absDir) return [];

	const showHidden = subQuery.startsWith(".");
	const lowerQuery = subQuery.toLowerCase();
	const depth = dirPrefix ? dirPrefix.split("/").filter(Boolean).length + 1 : 1;
	const out: UnindexedCandidate[] = [];

	for (const entry of readDirEntriesSafe(absDir)) {
		const name = entry.name;
		if (name === ".git") continue;
		if (!showHidden && name.startsWith(".")) continue;

		const isDir = resolveEntryIsDirectory(absDir, entry);
		if (isDir && IGNORED_NOISE_DIRS.has(name) && !(subQuery.length >= 3 && name.toLowerCase().startsWith(lowerQuery))) {
			continue;
		}

		const tier = scoreImmediateEntry(name, subQuery);
		if (tier === null) continue;

		const relPath = isDir ? `${dirPrefix}${name}/` : `${dirPrefix}${name}`;
		const label = isDir ? `${name}/` : name;
		out.push({
			item: {
				value: buildAtCompletionValue(relPath, isQuoted),
				label,
				description: relPath,
			},
			relPath,
			depth,
			tier,
			nameLength: name.length,
		});
	}

	out.sort((a, b) => a.tier - b.tier || a.nameLength - b.nameLength || a.relPath.localeCompare(b.relPath));
	return out;
}

// ---------- FFF conversion & ranking ----------

interface RankedFffEntry {
	item: AutocompleteItem;
	relPath: string;
	fileName: string;
	depth: number;
	score: number;
	isTest: boolean;
}

function normalizeMixedItem(
	mixed: FffMixedItem,
	isQuoted: boolean,
): { item: AutocompleteItem; relPath: string; fileName: string; depth: number } | null {
	const rawRel = toPosix(mixed.item.relativePath).replace(/^\/+/, "");
	if (!rawRel || rawRel === "/") return null;

	if (mixed.type === "directory") {
		const relPath = rawRel.endsWith("/") ? rawRel : `${rawRel}/`;
		const base = path.posix.basename(relPath.slice(0, -1));
		if (!base) return null;
		const label = `${base}/`;
		return {
			item: {
				value: buildAtCompletionValue(relPath, isQuoted),
				label,
				description: relPath,
			},
			relPath,
			fileName: base,
			depth: relPath.split("/").filter(Boolean).length,
		};
	}

	const relPath = rawRel.replace(/\/+$/, "");
	const fileName = mixed.item.fileName || path.posix.basename(relPath);
	if (!relPath || !fileName) return null;
	return {
		item: {
			value: buildAtCompletionValue(relPath, isQuoted),
			label: fileName,
			description: relPath,
		},
		relPath,
		fileName,
		depth: relPath.split("/").filter(Boolean).length,
	};
}

function rankAndFilterFffResults(
	result: FffMixedSearchResult,
	options: {
		isQuoted: boolean;
		scopedDir: string | null;
		effectivePattern: string;
	},
): RankedFffEntry[] {
	const { isQuoted, scopedDir, effectivePattern } = options;
	const entries: RankedFffEntry[] = [];

	for (let i = 0; i < result.items.length; i += 1) {
		const mixed = result.items[i];
		if (!mixed) continue;
		const normalized = normalizeMixedItem(mixed, isQuoted);
		if (!normalized) continue;

		if (scopedDir) {
			if (!normalized.relPath.startsWith(scopedDir) || normalized.relPath === scopedDir) {
				continue;
			}
		}

		const score = result.scores[i]?.total ?? 0;
		entries.push({
			...normalized,
			score,
			isTest: isTestFile(normalized.relPath),
		});
	}

	if (entries.length === 0) return [];

	// Prune scattered single-letter fuzzy noise when strong matches exist on 4+ char patterns.
	if (effectivePattern.length >= 4) {
		const topScore = entries[0]?.score ?? 0;
		const strongThreshold = effectivePattern.length * 14;
		if (topScore >= strongThreshold) {
			const minKeepScore = Math.floor(topScore * 0.7);
			const lowerPat = effectivePattern.toLowerCase();
			const filtered = entries.filter(
				(e) => e.score >= minKeepScore || e.relPath.toLowerCase().includes(lowerPat),
			);
			if (filtered.length > 0) {
				entries.length = 0;
				entries.push(...filtered);
			}
		}
	}

	// Preserve FFF's native score order; only break exact score ties by preferring
	// non-test implementation files over test/fixture files.
	entries.sort((a, b) => {
		if (b.score !== a.score) return b.score - a.score;
		if (a.isTest !== b.isTest) return a.isTest ? 1 : -1;
		return 0;
	});

	return entries;
}

function mergeRankedWithUnindexed(
	fffEntries: RankedFffEntry[],
	unindexed: UnindexedCandidate[],
	subQuery: string,
	maxResults: number,
): AutocompleteItem[] {
	const seen = new Set(fffEntries.map((e) => e.relPath));
	const novel = unindexed.filter((u) => !seen.has(u.relPath));
	if (novel.length === 0) {
		return fffEntries.slice(0, maxResults).map((e) => e.item);
	}

	const lowerSub = subQuery.toLowerCase();
	const frontExact: AutocompleteItem[] = [];
	const frontPrefix: UnindexedCandidate[] = [];
	const tail: AutocompleteItem[] = [];

	for (const cand of novel) {
		if (cand.tier === 0) {
			frontExact.push(cand.item);
		} else if (cand.tier === 1) {
			frontPrefix.push(cand);
		} else {
			tail.push(cand.item);
		}
	}

	const merged: AutocompleteItem[] = [];
	let fffIdx = 0;

	// Keep any exact-filename FFF matches at the same or shallower depth first.
	while (fffIdx < fffEntries.length) {
		const entry = fffEntries[fffIdx]!;
		const lowerName = entry.fileName.toLowerCase();
		const isExact = lowerName === lowerSub || stripExtension(lowerName) === lowerSub;
		if (!isExact) break;
		merged.push(entry.item);
		fffIdx += 1;
	}

	merged.push(...frontExact);

	// Insert prefix-matched unindexed entries right after FFF prefix matches at <= depth.
	for (const pref of frontPrefix) {
		while (fffIdx < fffEntries.length) {
			const entry = fffEntries[fffIdx]!;
			const isPrefixAtShallowerOrEqualDepth =
				entry.depth <= pref.depth && entry.fileName.toLowerCase().startsWith(lowerSub);
			if (!isPrefixAtShallowerOrEqualDepth) break;
			merged.push(entry.item);
			fffIdx += 1;
		}
		merged.push(pref.item);
	}

	while (fffIdx < fffEntries.length) {
		merged.push(fffEntries[fffIdx]!.item);
		fffIdx += 1;
	}

	merged.push(...tail);
	return merged.slice(0, maxResults);
}

// ---------- AutocompleteProvider wrapper ----------

export function createAtPathAutocompleteProvider(
	current: AutocompleteProvider,
	options: AtAutocompleteOptions,
): AutocompleteProvider {
	const maxResults = options.maxResults ?? DEFAULT_MAX_RESULTS;

	async function handleTrailingSlashDirectory(
		lines: string[],
		cursorLine: number,
		cursorCol: number,
		reqOptions: { signal: AbortSignal; force?: boolean },
		parsed: ParsedAtPrefix,
		normQuery: string,
	): Promise<{ items: AutocompleteItem[]; prefix: string } | null> {
		if (isExistingDirWithinCwd(options.cwd, normQuery)) {
			const builtinRes = await current.getSuggestions(lines, cursorLine, cursorCol, reqOptions);
			if (reqOptions.signal.aborted) return null;

			const immediate = listImmediateDirectoryItems(options.cwd, normQuery, parsed.isQuoted);
			if (!builtinRes || builtinRes.items.length === 0) {
				return immediate.length > 0
					? { items: immediate.slice(0, maxResults), prefix: parsed.prefix }
					: null;
			}

			// Supplement any immediate gitignored entries omitted by `fd`.
			const existingValues = new Set(builtinRes.items.map((it) => it.value));
			const missingImmediate = immediate.filter((it) => !existingValues.has(it.value));
			if (missingImmediate.length === 0) return builtinRes;

			return {
				items: [...builtinRes.items, ...missingImmediate].slice(0, maxResults),
				prefix: builtinRes.prefix,
			};
		}

		// Abbreviated non-existent directory prefix with trailing `/` (e.g. `@pi/ext/`):
		// fall through to FFF without the trailing `/` so directory-only mode doesn't hide files.
		const trimmed = normQuery.replace(/\/+$/, "");
		if (!trimmed) return null;
		return queryFff(trimmed, parsed, reqOptions.signal);
	}

	async function queryFff(
		normQuery: string,
		parsed: ParsedAtPrefix,
		signal: AbortSignal,
	): Promise<{ items: AutocompleteItem[]; prefix: string } | null> {
		let scopedDir: string | null = null;
		let subQuery = normQuery;
		let fffQuery = normQuery;

		const lastSlash = normQuery.lastIndexOf("/");
		if (lastSlash > 0) {
			const candidateDir = normQuery.slice(0, lastSlash + 1);
			const remainder = normQuery.slice(lastSlash + 1);
			if (isExistingDirWithinCwd(options.cwd, candidateDir)) {
				scopedDir = candidateDir;
				subQuery = remainder;
				// Space after `dir/` instructs FFF's query parser to apply a path constraint
				// rather than treating the whole string as a directory-only or fuzzy path query.
				fffQuery = `${candidateDir} ${remainder}`;
			}
		}

		const unindexed =
			scopedDir !== null
				? findUnindexedImmediateMatches(options.cwd, scopedDir, subQuery, parsed.isQuoted)
				: lastSlash === -1
					? findUnindexedImmediateMatches(options.cwd, "", normQuery, parsed.isQuoted)
					: [];

		const finder = await options.getFinder(options.cwd);
		if (signal.aborted) return null;

		if (!finder) {
			return unindexed.length > 0
				? { items: unindexed.slice(0, maxResults).map((u) => u.item), prefix: parsed.prefix }
				: null;
		}

		const searchRes = finder.mixedSearch(fffQuery, { pageSize: FFF_FETCH_LIMIT });
		if (signal.aborted || !searchRes.ok) {
			return unindexed.length > 0
				? { items: unindexed.slice(0, maxResults).map((u) => u.item), prefix: parsed.prefix }
				: null;
		}

		const ranked = rankAndFilterFffResults(searchRes.value, {
			isQuoted: parsed.isQuoted,
			scopedDir,
			effectivePattern: subQuery,
		});

		const items = mergeRankedWithUnindexed(ranked, unindexed, subQuery, maxResults);
		return items.length > 0 ? { items, prefix: parsed.prefix } : null;
	}

	return {
		...(current.triggerCharacters ? { triggerCharacters: current.triggerCharacters } : {}),

		async getSuggestions(lines, cursorLine, cursorCol, reqOptions) {
			const currentLine = lines[cursorLine] ?? "";
			const textBeforeCursor = currentLine.slice(0, cursorCol);
			const parsed = extractAtMentionPrefix(textBeforeCursor);

			if (!parsed) {
				return current.getSuggestions(lines, cursorLine, cursorCol, reqOptions);
			}

			if (reqOptions.signal.aborted) return null;

			if (shouldDelegateAtQueryToBuiltin(parsed.rawQuery)) {
				return current.getSuggestions(lines, cursorLine, cursorCol, reqOptions);
			}

			const normQuery = toPosix(parsed.rawQuery);
			if (normQuery.endsWith("/")) {
				return handleTrailingSlashDirectory(
					lines,
					cursorLine,
					cursorCol,
					reqOptions,
					parsed,
					normQuery,
				);
			}

			try {
				const fffSuggestions = await queryFff(normQuery, parsed, reqOptions.signal);
				if (reqOptions.signal.aborted) return null;
				if (fffSuggestions && fffSuggestions.items.length > 0) {
					return fffSuggestions;
				}
			} catch {
				// Fall back to Pi's built-in provider when FFF is unavailable.
			}

			return current.getSuggestions(lines, cursorLine, cursorCol, reqOptions);
		},

		applyCompletion(lines, cursorLine, cursorCol, item, prefix) {
			return current.applyCompletion(lines, cursorLine, cursorCol, item, prefix);
		},

		shouldTriggerFileCompletion(lines, cursorLine, cursorCol) {
			return current.shouldTriggerFileCompletion?.(lines, cursorLine, cursorCol) ?? true;
		},
	};
}

// ---------- Lazy workspace FFF finder loader ----------

interface FffSdkStatic {
	create(options: {
		basePath: string;
		frecencyDbPath?: string;
		historyDbPath?: string;
		disableMmapCache?: boolean;
		disableContentIndexing?: boolean;
		aiMode?: boolean;
		enableFsRootScanning?: boolean;
		enableHomeDirScanning?: boolean;
		followSymlinks?: boolean;
	}): FffResult<FffFinderLike>;
}

function resolveAgentDir(): string {
	return process.env.PI_CODING_AGENT_DIR ?? path.join(os.homedir(), ".pi", "agent");
}

function existingDir(dirPath: string): string | undefined {
	try {
		return fs.statSync(dirPath).isDirectory() ? dirPath : undefined;
	} catch {
		return undefined;
	}
}

function resolveDefaultDbPaths(agentDir: string): { frecency: string; history: string } {
	const home = os.homedir();
	const xdgCache = process.env.XDG_CACHE_HOME ?? path.join(home, ".cache");
	const xdgData = process.env.XDG_DATA_HOME ?? path.join(home, ".local", "share");
	return {
		frecency:
			existingDir(path.join(xdgCache, "nvim", "fff_nvim")) ??
			path.join(agentDir, "fff", "frecency"),
		history:
			existingDir(path.join(xdgData, "nvim", "fff_queries")) ??
			path.join(agentDir, "fff", "history"),
	};
}

async function loadInstalledPiFffSdk(agentDir: string): Promise<FffSdkStatic | null> {
	const sdkPath = path.join(
		agentDir,
		"npm",
		"node_modules",
		"@ff-labs",
		"pi-fff",
		"src",
		"sdk.ts",
	);
	if (!fs.existsSync(sdkPath)) return null;

	try {
		const mod = (await import(sdkPath)) as {
			loadSdk?: () => Promise<{ FileFinder: FffSdkStatic }>;
		};
		if (typeof mod.loadSdk === "function") {
			const loaded = await mod.loadSdk();
			return loaded.FileFinder;
		}
	} catch {
		try {
			const mod = (await import(pathToFileURL(sdkPath).href)) as {
				loadSdk?: () => Promise<{ FileFinder: FffSdkStatic }>;
			};
			if (typeof mod.loadSdk === "function") {
				const loaded = await mod.loadSdk();
				return loaded.FileFinder;
			}
		} catch {
			return null;
		}
	}
	return null;
}

export interface WorkspaceFffHandle {
	getFinder(cwd: string): Promise<FffFinderLike | null>;
	dispose(): void;
}

/**
 * Manages a lightweight path-only `FileFinder` (`disableMmapCache: true`,
 * `disableContentIndexing: true`) for `@` autocomplete, initialized lazily on
 * first `@` query and cleaned up on `session_shutdown`.
 */
export function createWorkspaceFffHandle(): WorkspaceFffHandle {
	let finder: FffFinderLike | null = null;
	let finderCwd: string | null = null;
	let inflight: Promise<FffFinderLike | null> | null = null;

	function dispose(): void {
		inflight = null;
		if (finder && !finder.isDestroyed) {
			try {
				finder.destroy();
			} catch {
				// Ignore teardown errors.
			}
		}
		finder = null;
		finderCwd = null;
	}

	function getFinder(cwd: string): Promise<FffFinderLike | null> {
		const resolvedCwd = path.resolve(cwd);
		// Never auto-index filesystem root `/`.
		if (path.dirname(resolvedCwd) === resolvedCwd) {
			return Promise.resolve(null);
		}

		if (finder && !finder.isDestroyed && finderCwd === resolvedCwd) {
			return Promise.resolve(finder);
		}

		if (inflight && finderCwd === resolvedCwd) {
			return inflight;
		}

		dispose();
		finderCwd = resolvedCwd;

		const currentInflight = (async (): Promise<FffFinderLike | null> => {
			const agentDir = resolveAgentDir();
			const FileFinder = await loadInstalledPiFffSdk(agentDir);
			if (!FileFinder) return null;

			const dbs = resolveDefaultDbPaths(agentDir);
			const baseOpts = {
				basePath: resolvedCwd,
				aiMode: true,
				disableMmapCache: true,
				disableContentIndexing: true,
				enableFsRootScanning: false,
				enableHomeDirScanning: resolvedCwd !== path.resolve(os.homedir()),
				followSymlinks: true,
			};

			let created = FileFinder.create({
				...baseOpts,
				frecencyDbPath: dbs.frecency,
				historyDbPath: dbs.history,
			});
			if (!created.ok) {
				created = FileFinder.create(baseOpts);
			}
			if (!created.ok) return null;

			if (finderCwd !== resolvedCwd) {
				created.value.destroy();
				return null;
			}

			await created.value.waitForScan?.(SCAN_WAIT_MS);
			if (finderCwd !== resolvedCwd) {
				created.value.destroy();
				return null;
			}

			finder = created.value;
			return finder;
		})().finally(() => {
			if (inflight === currentInflight) {
				inflight = null;
			}
		});

		inflight = currentInflight;
		return currentInflight;
	}

	return { getFinder, dispose };
}
