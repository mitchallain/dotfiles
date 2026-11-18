import assert from "node:assert/strict";
import * as fs from "node:fs";
import * as os from "node:os";
import * as path from "node:path";
import { test } from "node:test";

import {
	buildAtCompletionValue,
	createAtPathAutocompleteProvider,
	extractAtMentionPrefix,
	type FffFinderLike,
	type FffMixedItem,
	type FffMixedSearchResult,
	type FffScore,
	shouldDelegateAtQueryToBuiltin,
} from "./at-autocomplete.ts";

function makeTempWorkspace(files: Record<string, string | null>): string {
	const root = fs.mkdtempSync(path.join(os.tmpdir(), "pi-at-autocomplete-"));
	for (const [rel, content] of Object.entries(files)) {
		const abs = path.join(root, rel);
		if (content === null) {
			fs.mkdirSync(abs, { recursive: true });
		} else {
			fs.mkdirSync(path.dirname(abs), { recursive: true });
			fs.writeFileSync(abs, content, "utf8");
		}
	}
	return root;
}

function makeMockFinder(
	handler: (query: string) => { items: FffMixedItem[]; scores?: FffScore[] },
): FffFinderLike & { queries: string[] } {
	const queries: string[] = [];
	return {
		queries,
		mixedSearch(query: string) {
			queries.push(query);
			const res = handler(query);
			const scores = res.scores ?? res.items.map((_, idx) => ({ total: 100 - idx }));
			const value: FffMixedSearchResult = { items: res.items, scores };
			return { ok: true, value };
		},
		destroy() {},
	};
}

test("extractAtMentionPrefix handles bare, mid-sentence, wrappers, quotes, and ignores non-mentions", () => {
	assert.deepEqual(extractAtMentionPrefix("@"), {
		prefix: "@",
		rawQuery: "",
		isQuoted: false,
	});
	assert.deepEqual(extractAtMentionPrefix("Read @docs/TOKENS.md"), {
		prefix: "@docs/TOKENS.md",
		rawQuery: "docs/TOKENS.md",
		isQuoted: false,
	});
	assert.deepEqual(extractAtMentionPrefix("Look at (@custom"), {
		prefix: "@custom",
		rawQuery: "custom",
		isQuoted: false,
	});
	assert.deepEqual(extractAtMentionPrefix("See `@pi/ext/cp"), {
		prefix: "@pi/ext/cp",
		rawQuery: "pi/ext/cp",
		isQuoted: false,
	});
	assert.deepEqual(extractAtMentionPrefix('Read @"my dir/file'), {
		prefix: '@"my dir/file',
		rawQuery: "my dir/file",
		isQuoted: true,
	});
	assert.deepEqual(extractAtMentionPrefix("--config=@pi/settings.json"), {
		prefix: "@pi/settings.json",
		rawQuery: "pi/settings.json",
		isQuoted: false,
	});

	// Closed wrapper, email, npm scope, ssh git URL -> null
	assert.equal(extractAtMentionPrefix("Look at (@custom)"), null);
	assert.equal(extractAtMentionPrefix("user@example.com"), null);
	assert.equal(extractAtMentionPrefix("npm:@ff-labs/pi-fff"), null);
	assert.equal(extractAtMentionPrefix("git@ghe.anduril.dev:autonomy/cortex.git"), null);
	assert.equal(extractAtMentionPrefix("plain text"), null);
});

test("shouldDelegateAtQueryToBuiltin delegates /, ~/, ./, and ../ prefixes", () => {
	assert.equal(shouldDelegateAtQueryToBuiltin("/tmp/foo"), true);
	assert.equal(shouldDelegateAtQueryToBuiltin("~"), true);
	assert.equal(shouldDelegateAtQueryToBuiltin("~/dotfiles/pi"), true);
	assert.equal(shouldDelegateAtQueryToBuiltin("."), true);
	assert.equal(shouldDelegateAtQueryToBuiltin("./pi/"), true);
	assert.equal(shouldDelegateAtQueryToBuiltin(".."), true);
	assert.equal(shouldDelegateAtQueryToBuiltin("../other"), true);

	// Hidden workspace paths like `.claude/` must NOT be treated as `./`
	assert.equal(shouldDelegateAtQueryToBuiltin(".claude/"), false);
	assert.equal(shouldDelegateAtQueryToBuiltin(".github/workflows"), false);
	assert.equal(shouldDelegateAtQueryToBuiltin("pi/extensions/"), false);
	assert.equal(shouldDelegateAtQueryToBuiltin("custom"), false);
});

test("filters bogus root directory entry, preserves directory slashes, and quotes whitespace", async () => {
	const cwd = makeTempWorkspace({
		"README.md": "# readme",
		"my docs/guide.md": "# guide",
	});
	try {
		const finder = makeMockFinder(() => ({
			items: [
				{ type: "directory", item: { relativePath: "", dirName: "" } },
				{ type: "file", item: { relativePath: "README.md", fileName: "README.md" } },
				{ type: "directory", item: { relativePath: "pi/extensions", dirName: "extensions" } },
				{ type: "file", item: { relativePath: "my docs/guide.md", fileName: "guide.md" } },
			],
			scores: [{ total: 200 }, { total: 100 }, { total: 90 }, { total: 80 }],
		}));

		const baseProvider = {
			async getSuggestions() {
				throw new Error("should not delegate");
			},
			applyCompletion(lines: string[], cursorLine: number, cursorCol: number) {
				return { lines, cursorLine, cursorCol };
			},
		};

		const provider = createAtPathAutocompleteProvider(baseProvider, {
			cwd,
			getFinder: async () => finder,
		});
		const res = await provider.getSuggestions(["@"], 0, 1, {
			signal: new AbortController().signal,
		});

		assert.ok(res);
		assert.equal(res.prefix, "@");
		assert.deepEqual(res.items, [
			{ value: "@README.md", label: "README.md", description: "README.md" },
			{ value: "@pi/extensions/", label: "extensions/", description: "pi/extensions/" },
			{ value: '@"my docs/guide.md"', label: "guide.md", description: "my docs/guide.md" },
		]);
		assert.equal(buildAtCompletionValue("plain/path.ts", true), '@"plain/path.ts"');
	} finally {
		fs.rmSync(cwd, { recursive: true, force: true });
	}
});

test("trailing-slash directory queries delegate to builtin and supplement gitignored entries", async () => {
	const cwd = makeTempWorkspace({
		"docs/TOKENS.md": "# tokens",
		"docs/DRAFT.md": "# ignored draft",
		".claude/settings.local.json": "{}",
	});
	try {
		let builtinCalls = 0;
		const baseProvider = {
			async getSuggestions(lines: string[]) {
				builtinCalls += 1;
				if (lines[0]?.includes("@docs/")) {
					return {
						prefix: "@docs/",
						items: [{ value: "@docs/TOKENS.md", label: "TOKENS.md", description: "docs/TOKENS.md" }],
					};
				}
				// Simulate `.claude/` being gitignored so `fd` returns nothing.
				return null;
			},
			applyCompletion(lines: string[], cursorLine: number, cursorCol: number) {
				return { lines, cursorLine, cursorCol };
			},
		};

		const finder = makeMockFinder(() => ({
			items: [
				{
					type: "file",
					item: { relativePath: "pi/extensions/custom-prompt.ts", fileName: "custom-prompt.ts" },
				},
			],
		}));

		const provider = createAtPathAutocompleteProvider(baseProvider, {
			cwd,
			getFinder: async () => finder,
		});
		const signal = new AbortController().signal;

		// `@docs/` uses builtin + supplements `docs/DRAFT.md`
		const docsRes = await provider.getSuggestions(["Read @docs/"], 0, 11, { signal });
		assert.equal(builtinCalls, 1);
		assert.deepEqual(
			docsRes?.items.map((i) => i.value),
			["@docs/TOKENS.md", "@docs/DRAFT.md"],
		);

		// `@.claude/` still lists `.claude/settings.local.json` even when `fd` returns null
		const claudeRes = await provider.getSuggestions(["@.claude/"], 0, 9, { signal });
		assert.equal(builtinCalls, 2);
		assert.deepEqual(
			claudeRes?.items.map((i) => i.value),
			["@.claude/settings.local.json"],
		);

		// Non-existent abbreviated `@pi/ext/` falls through to FFF with trailing `/` stripped
		const abbrevRes = await provider.getSuggestions(["@pi/ext/"], 0, 8, { signal });
		assert.deepEqual(finder.queries, ["pi/ext"]);
		assert.deepEqual(
			abbrevRes?.items.map((i) => i.value),
			["@pi/extensions/custom-prompt.ts"],
		);
	} finally {
		fs.rmSync(cwd, { recursive: true, force: true });
	}
});

test("scoped existing directory queries use 'dir/ pattern' and clamp out-of-scope FFF leaks", async () => {
	const cwd = makeTempWorkspace({
		"docs/TOKENS.md": "# tokens",
		"crates/lib.rs": "// lib",
	});
	try {
		const finder = makeMockFinder(() => ({
			items: [
				{ type: "directory", item: { relativePath: "docs/", dirName: "docs/" } },
				{ type: "file", item: { relativePath: "docs/TOKENS.md", fileName: "TOKENS.md" } },
				{ type: "file", item: { relativePath: "crates/lib.rs", fileName: "lib.rs" } },
			],
			scores: [{ total: 120 }, { total: 110 }, { total: 50 }],
		}));

		const baseProvider = {
			async getSuggestions() {
				return null;
			},
			applyCompletion(lines: string[], cursorLine: number, cursorCol: number) {
				return { lines, cursorLine, cursorCol };
			},
		};

		const provider = createAtPathAutocompleteProvider(baseProvider, {
			cwd,
			getFinder: async () => finder,
		});
		const signal = new AbortController().signal;

		const res = await provider.getSuggestions(["@docs/tok"], 0, 9, { signal });
		assert.deepEqual(finder.queries, ["docs/ tok"]);
		assert.deepEqual(
			res?.items.map((i) => i.value),
			["@docs/TOKENS.md"],
		);
	} finally {
		fs.rmSync(cwd, { recursive: true, force: true });
	}
});

test("surfaces gitignored root files (HANDOFF.md, AUDIT.md), tie-breaks impl before test, and prunes weak noise", async () => {
	const cwd = makeTempWorkspace({
		"HANDOFF.md": "# handoff",
		"AUDIT.md": "# audit",
	});
	try {
		const finder = makeMockFinder((q) => {
			if (q === "hand") {
				return {
					items: [
						{
							type: "file",
							item: {
								relativePath: "pi/extensions/__tests__/handoff.test.ts",
								fileName: "handoff.test.ts",
							},
						},
						{
							type: "file",
							item: { relativePath: "pi/extensions/handoff.ts", fileName: "handoff.ts" },
						},
					],
					scores: [{ total: 95 }, { total: 95 }],
				};
			}
			if (q === "HANDOFF") {
				return { items: [] };
			}
			if (q === "custom") {
				return {
					items: [
						{
							type: "file",
							item: {
								relativePath: "pi/extensions/custom-prompt.ts",
								fileName: "custom-prompt.ts",
							},
						},
						{
							type: "file",
							item: {
								relativePath: "scripts/claude_stop_hook.sh",
								fileName: "claude_stop_hook.sh",
							},
						},
					],
					scores: [{ total: 99 }, { total: 55 }],
				};
			}
			return { items: [] };
		});

		const baseProvider = {
			async getSuggestions() {
				return null;
			},
			applyCompletion(lines: string[], cursorLine: number, cursorCol: number) {
				return { lines, cursorLine, cursorCol };
			},
		};

		const provider = createAtPathAutocompleteProvider(baseProvider, {
			cwd,
			getFinder: async () => finder,
		});
		const signal = new AbortController().signal;

		// `@HANDOFF` finds gitignored root `HANDOFF.md` even when FFF returns []
		const exactHandoff = await provider.getSuggestions(["Read @HANDOFF"], 0, 13, { signal });
		assert.deepEqual(
			exactHandoff?.items.map((i) => i.value),
			["@HANDOFF.md"],
		);

		// `@hand` puts root `HANDOFF.md` first, then `handoff.ts` ahead of tied `handoff.test.ts`
		const hand = await provider.getSuggestions(["Read @hand"], 0, 10, { signal });
		assert.deepEqual(
			hand?.items.map((i) => i.value),
			[
				"@HANDOFF.md",
				"@pi/extensions/handoff.ts",
				"@pi/extensions/__tests__/handoff.test.ts",
			],
		);

		// `@custom` prunes weak scattered match `claude_stop_hook.sh` (55 vs 99)
		const custom = await provider.getSuggestions(["@custom"], 0, 7, { signal });
		assert.deepEqual(
			custom?.items.map((i) => i.value),
			["@pi/extensions/custom-prompt.ts"],
		);
	} finally {
		fs.rmSync(cwd, { recursive: true, force: true });
	}
});
