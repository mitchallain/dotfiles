import assert from "node:assert/strict";
import { test } from "node:test";
import type { SessionEntry } from "@earendil-works/pi-coding-agent";
import {
	collectSessionBlocks,
	extractBlocks,
	filterBlocks,
	formatBlockLabel,
	HINT_ALPHABET,
	hintKeyForIndex,
	indexForHintKey,
	parseCopyBlockArgs,
	previewLines,
	singleLinePreview,
} from "./extract.ts";

function assistantEntry(text: string): SessionEntry {
	return {
		type: "message",
		message: {
			role: "assistant",
			content: [{ type: "text", text }],
		},
	} as unknown as SessionEntry;
}

function userEntry(text: string): SessionEntry {
	return {
		type: "message",
		message: {
			role: "user",
			content: [{ type: "text", text }],
		},
	} as unknown as SessionEntry;
}

test("extractBlocks strips leading quote margin and preserves multi-paragraph structure", () => {
	const md = [
		"Here is a draft reply:",
		"",
		"> Hey team,",
		">",
		"> Looks good to me — one small note on the retry budget:",
		"> - cap retries at 3",
		"> - add jitter",
		"",
		"Let me know if you want edits.",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.equal(blocks.length, 1);
	assert.deepEqual(blocks[0], {
		kind: "quote",
		text: [
			"Hey team,",
			"",
			"Looks good to me — one small note on the retry budget:",
			"- cap retries at 3",
			"- add jitter",
		].join("\n"),
		lineCount: 5,
	});
});

test("extractBlocks preserves nested blockquote markers and trims edge blank lines", () => {
	const md = [
		">",
		"> Top level",
		"> > Nested quote",
		">",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.equal(blocks.length, 1);
	assert.equal(blocks[0]!.text, "Top level\n> Nested quote");
	assert.equal(blocks[0]!.lineCount, 2);
});

test("extractBlocks extracts fenced backtick and tilde code blocks with languages", () => {
	const md = [
		"Run this:",
		"```bash",
		"git status -s",
		"git diff --stat",
		"```",
		"",
		"Or plain:",
		"~~~",
		"  indented line",
		"~~~",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.equal(blocks.length, 2);
	assert.deepEqual(blocks[0], {
		kind: "code",
		lang: "bash",
		text: "git status -s\ngit diff --stat",
		lineCount: 2,
	});
	assert.deepEqual(blocks[1], {
		kind: "code",
		text: "  indented line",
		lineCount: 1,
	});
});

test("extractBlocks ignores > lines inside fenced code blocks and keeps fences inside quotes", () => {
	const md = [
		"```sh",
		"echo hi > out.txt",
		"> not a blockquote",
		"```",
		"",
		"> Draft with embedded code:",
		"> ```ts",
		"> const x = 1;",
		"> ```",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.equal(blocks.length, 2);
	assert.equal(blocks[0]!.kind, "code");
	assert.equal(blocks[0]!.text, "echo hi > out.txt\n> not a blockquote");

	assert.equal(blocks[1]!.kind, "quote");
	assert.equal(blocks[1]!.text, "Draft with embedded code:\n```ts\nconst x = 1;\n```");
});

test("extractBlocks handles 4-backtick fences containing triple backticks", () => {
	const md = [
		"````markdown",
		"```ts",
		"const a = 1;",
		"```",
		"````",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.equal(blocks.length, 1);
	assert.equal(blocks[0]!.kind, "code");
	assert.equal(blocks[0]!.lang, "markdown");
	assert.equal(blocks[0]!.text, "```ts\nconst a = 1;\n```");
});

test("extractBlocks preserves document order for mixed quotes and code blocks", () => {
	const md = [
		"> First quote",
		"",
		"```py",
		"print(1)",
		"```",
		"",
		"> Second quote",
	].join("\n");

	const blocks = extractBlocks(md);
	assert.deepEqual(
		blocks.map((b) => [b.kind, b.text]),
		[
			["quote", "First quote"],
			["code", "print(1)"],
			["quote", "Second quote"],
		],
	);
});

test("extractBlocks skips empty quotes and empty code blocks", () => {
	const md = [">", ">   ", "", "```ts", "   ", "```"].join("\n");
	assert.deepEqual(extractBlocks(md), []);
});

test("collectSessionBlocks orders newest assistant message first and preserves order within message", () => {
	const entries: SessionEntry[] = [
		userEntry("> user quote should be ignored"),
		assistantEntry("> Old quote\n\n```sh\necho old\n```"),
		userEntry("thanks"),
		assistantEntry("No blocks in this one"),
		assistantEntry("> New quote 1\n\n> New quote 2"),
	];

	const collected = collectSessionBlocks(entries);
	assert.equal(collected.latest.length, 2);
	assert.deepEqual(
		collected.latest.map((b) => [b.messageIndex, b.blockIndex, b.text]),
		[
			[0, 0, "New quote 1"],
			[0, 1, "New quote 2"],
		],
	);

	assert.equal(collected.all.length, 4);
	assert.deepEqual(
		collected.all.map((b) => [b.messageIndex, b.kind, b.text]),
		[
			[0, "quote", "New quote 1"],
			[0, "quote", "New quote 2"],
			[2, "quote", "Old quote"],
			[2, "code", "echo old"],
		],
	);

	assert.equal(filterBlocks(collected.all, "code").length, 1);
	assert.equal(filterBlocks(collected.all, "quote").length, 3);
});

function toolResultEntry(): SessionEntry {
	return {
		type: "message",
		message: {
			role: "toolResult",
			content: [{ type: "text", text: "tool output" }],
		},
	} as unknown as SessionEntry;
}

test("collectSessionBlocks includes all assistant messages in the latest turn", () => {
	const entries: SessionEntry[] = [
		userEntry("earlier turn"),
		assistantEntry("> Earlier quote"),
		userEntry("latest turn"),
		assistantEntry("> Quote before tool call"),
		toolResultEntry(),
		assistantEntry("Done!"),
	];

	const collected = collectSessionBlocks(entries);
	assert.deepEqual(
		collected.latest.map((b) => [b.messageIndex, b.text]),
		[[1, "Quote before tool call"]],
	);
	assert.deepEqual(
		collected.all.map((b) => [b.messageIndex, b.text]),
		[
			[1, "Quote before tool call"],
			[2, "Earlier quote"],
		],
	);
});

test("hint alphabet reserves j/k for scroll, omits q, and maps keys case-insensitively", () => {
	assert.equal(HINT_ALPHABET.includes("q"), false);
	assert.equal(HINT_ALPHABET.includes("j"), false);
	assert.equal(HINT_ALPHABET.includes("k"), false);
	assert.equal(hintKeyForIndex(0), "f");
	assert.equal(indexForHintKey("f"), 0);
	assert.equal(indexForHintKey("F"), 0);
	assert.equal(indexForHintKey("j"), -1);
	assert.equal(indexForHintKey("k"), -1);
	assert.equal(indexForHintKey("q"), -1);
	assert.equal(hintKeyForIndex(999), undefined);
});

test("argument parsing and formatting helpers", () => {
	assert.deepEqual(parseCopyBlockArgs(""), { scope: "all", filter: "all" });
	assert.deepEqual(parseCopyBlockArgs("all"), { scope: "all", filter: "all" });
	assert.deepEqual(parseCopyBlockArgs("latest"), { scope: "latest", filter: "all" });
	assert.deepEqual(parseCopyBlockArgs("last quotes"), { scope: "latest", filter: "quote" });
	assert.deepEqual(parseCopyBlockArgs("quotes"), { scope: "all", filter: "quote" });
	assert.deepEqual(parseCopyBlockArgs("all code"), { scope: "all", filter: "code" });

	assert.equal(formatBlockLabel({ kind: "quote" }), "quote");
	assert.equal(formatBlockLabel({ kind: "code", lang: "ts" }), "code:ts");
	assert.equal(formatBlockLabel({ kind: "code" }), "code");

	assert.deepEqual(previewLines("\n  first line  \n\nsecond\nthird", 2), ["  first line", "second"]);
	assert.equal(singleLinePreview("hello   world\n\nfoo"), "hello world foo");
});
