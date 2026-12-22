/**
 * Pure Markdown block extraction and session-branch collection for copy-block.
 *
 * Uses `import type` only for Pi types so this module runs directly under `node --test`.
 */

import type { SessionEntry } from "@earendil-works/pi-coding-agent";

export type BlockKind = "quote" | "code";
export type KindFilter = "all" | BlockKind;

export interface ExtractedBlock {
	kind: BlockKind;
	lang?: string;
	text: string;
	lineCount: number;
}

export interface SessionBlock extends ExtractedBlock {
	/** 0 = latest assistant message with text, 1 = previous assistant message, etc. */
	messageIndex: number;
	/** 0-based index of this block within its assistant message */
	blockIndex: number;
	/** Total extracted blocks in that assistant message */
	totalInMessage: number;
}

export interface CollectedSessionBlocks {
	/** Blocks from the most recent assistant turn (all assistant messages since the last user message) */
	latest: SessionBlock[];
	/** Blocks across all assistant messages on the current branch (newest message first, document order within each message) */
	all: SessionBlock[];
}

/** Home-row-first hint keys matching Alacritty's alphabet, reserving `j`/`k` for scroll and omitting `q`. */
export const HINT_ALPHABET = "fdlsahgurieowp";

const FENCE_OPEN_RE = /^[ \t]*(`{3,}|~{3,})([^\r\n]*)$/;
const QUOTE_LINE_RE = /^[ \t]*>(?:[ \t]?)(.*)$/;

function isClosingFence(line: string, fenceChar: string, fenceLen: number): boolean {
	const trimmed = line.replace(/^[ \t]+/, "");
	if (!trimmed.startsWith(fenceChar)) return false;
	let count = 0;
	while (count < trimmed.length && trimmed[count] === fenceChar) count++;
	if (count < fenceLen) return false;
	return trimmed.slice(count).trim().length === 0;
}

function parseFenceInfo(info: string, fenceChar: string): string | undefined | null {
	// Per CommonMark, backtick fence info strings cannot contain backticks.
	if (fenceChar === "`" && info.includes("`")) return null;
	const token = info.trim().split(/\s+/)[0];
	return token ? token : undefined;
}

function trimBlankEdgeLines(lines: string[]): string[] {
	let start = 0;
	let end = lines.length;
	while (start < end && lines[start]!.trim() === "") start++;
	while (end > start && lines[end - 1]!.trim() === "") end--;
	return lines.slice(start, end);
}

/**
 * Extract Markdown blockquotes (`> ...`) and fenced code blocks (```` ``` ```` / `~~~`)
 * in document order.
 *
 * - Blockquotes have one leading `> ` (or `>`) stripped per line, preserving
 *   multi-paragraph blank lines, lists, and nested structure.
 * - Fenced code blocks drop the opening/closing fence lines and keep verbatim code.
 * - `>` lines inside fenced code blocks are ignored as quotes; fenced code blocks
 *   nested inside a blockquote stay part of the enclosing blockquote.
 */
export function extractBlocks(markdown: string): ExtractedBlock[] {
	const lines = markdown.replace(/\r\n/g, "\n").split("\n");
	const blocks: ExtractedBlock[] = [];

	let i = 0;
	while (i < lines.length) {
		const line = lines[i]!;

		// 1. Fenced code block
		const fenceMatch = FENCE_OPEN_RE.exec(line);
		if (fenceMatch) {
			const marker = fenceMatch[1]!;
			const fenceChar = marker[0]!;
			const fenceLen = marker.length;
			const lang = parseFenceInfo(fenceMatch[2] ?? "", fenceChar);

			if (lang !== null) {
				const codeLines: string[] = [];
				i++;
				while (i < lines.length && !isClosingFence(lines[i]!, fenceChar, fenceLen)) {
					codeLines.push(lines[i]!);
					i++;
				}
				// Consume closing fence line if present
				if (i < lines.length) i++;

				const text = codeLines.join("\n");
				if (text.trim().length > 0) {
					blocks.push({
						kind: "code",
						...(lang ? { lang } : {}),
						text,
						lineCount: codeLines.length,
					});
				}
				continue;
			}
		}

		// 2. Contiguous blockquote block
		if (QUOTE_LINE_RE.test(line)) {
			const quoteLines: string[] = [];
			while (i < lines.length) {
				const qMatch = QUOTE_LINE_RE.exec(lines[i]!);
				if (!qMatch) break;
				quoteLines.push(qMatch[1]!);
				i++;
			}

			const cleaned = trimBlankEdgeLines(quoteLines);
			if (cleaned.length > 0) {
				blocks.push({
					kind: "quote",
					text: cleaned.join("\n"),
					lineCount: cleaned.length,
				});
			}
			continue;
		}

		i++;
	}

	return blocks;
}

function isUserMessage(entry: SessionEntry): boolean {
	if (entry.type !== "message") return false;
	const msg = entry.message;
	return Boolean(msg && "role" in msg && msg.role === "user");
}

function getAssistantMessageText(entry: SessionEntry): string | null {
	if (entry.type !== "message") return null;
	const msg = entry.message;
	if (!msg || !("role" in msg) || msg.role !== "assistant") return null;
	if (!Array.isArray(msg.content)) return null;

	const parts: string[] = [];
	for (const part of msg.content) {
		if (part && typeof part === "object" && part.type === "text" && typeof part.text === "string") {
			parts.push(part.text);
		}
	}
	if (parts.length === 0) return null;
	const joined = parts.join("\n");
	return joined.trim().length > 0 ? joined : null;
}

/**
 * Walk a session branch backwards across assistant messages and collect extracted blocks.
 * Messages are ordered newest-first; blocks within each message keep document order.
 * `latest` includes all assistant messages since the most recent user message.
 */
export function collectSessionBlocks(entries: readonly SessionEntry[]): CollectedSessionBlocks {
	const latest: SessionBlock[] = [];
	const all: SessionBlock[] = [];

	let assistantMsgIndex = 0;
	let inLatestTurn = true;
	for (let i = entries.length - 1; i >= 0; i--) {
		const entry = entries[i]!;
		if (isUserMessage(entry)) {
			inLatestTurn = false;
			continue;
		}

		const text = getAssistantMessageText(entry);
		if (text === null) continue;

		const extracted = extractBlocks(text);
		const msgBlocks: SessionBlock[] = extracted.map((block, blockIndex) => ({
			...block,
			messageIndex: assistantMsgIndex,
			blockIndex,
			totalInMessage: extracted.length,
		}));

		if (inLatestTurn) {
			latest.push(...msgBlocks);
		}
		all.push(...msgBlocks);
		assistantMsgIndex++;
	}

	return { latest, all };
}

export function filterBlocks(blocks: readonly SessionBlock[], filter: KindFilter): SessionBlock[] {
	if (filter === "all") return [...blocks];
	return blocks.filter((b) => b.kind === filter);
}

export function formatBlockLabel(block: Pick<ExtractedBlock, "kind" | "lang">): string {
	if (block.kind === "quote") return "quote";
	return block.lang ? `code:${block.lang}` : "code";
}

export function previewLines(text: string, maxLines = 2): string[] {
	const nonEmpty = text
		.split("\n")
		.map((l) => l.trimEnd())
		.filter((l) => l.trim().length > 0);
	if (nonEmpty.length === 0) return [""];
	return nonEmpty.slice(0, maxLines);
}

export function singleLinePreview(text: string, maxChars = 60): string {
	const collapsed = text.replace(/\s+/g, " ").trim();
	if (collapsed.length <= maxChars) return collapsed;
	return `${collapsed.slice(0, Math.max(1, maxChars - 1))}…`;
}

export function hintKeyForIndex(index: number): string | undefined {
	if (index < 0 || index >= HINT_ALPHABET.length) return undefined;
	return HINT_ALPHABET[index];
}

export function indexForHintKey(key: string): number {
	if (key.length !== 1) return -1;
	return HINT_ALPHABET.indexOf(key.toLowerCase());
}

export type ScopeMode = "all" | "latest";

export function parseCopyBlockArgs(args: string): { scope: ScopeMode; filter: KindFilter } {
	const tokens = args
		.trim()
		.toLowerCase()
		.split(/\s+/)
		.filter(Boolean);

	let scope: ScopeMode = "all";
	let filter: KindFilter = "all";

	for (const tok of tokens) {
		if (tok === "all" || tok === "history" || tok === "session") {
			scope = "all";
		} else if (tok === "latest" || tok === "last") {
			scope = "latest";
		} else if (tok === "quote" || tok === "quotes" || tok === "q") {
			filter = "quote";
		} else if (tok === "code" || tok === "snippet" || tok === "snippets") {
			filter = "code";
		}
	}

	return { scope, filter };
}
