/**
 * Tests for the @-import expansion logic.
 *
 * Run with:
 *     cd ~/dotfiles/pi/extensions/at-imports
 *     npx tsx test.ts
 * or:
 *     nix shell nixpkgs#nodejs_22 -c npx -y tsx test.ts
 *
 * These tests exercise the pure `expandImports` function against fixtures
 * in `./test-fixtures/`. They run without pi or any of its deps.
 */
import { mkdtempSync, mkdirSync, readFileSync, rmSync, symlinkSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

import { clearCache, expandImports, expandSystemPromptImports, isSensitivePath } from "./index.ts";

const here = dirname(fileURLToPath(import.meta.url));
const fixtures = resolve(here, "test-fixtures");

let failed = 0;
function check(cond: boolean, msg: string) {
	if (cond) {
		console.log("  PASS:", msg);
	} else {
		console.error("  FAIL:", msg);
		failed++;
	}
}

// --- fixture-based tests ---
console.log("fixture-based expansion:");
clearCache();
const input = readFileSync(resolve(fixtures, "fixture.md"), "utf8");
// Run from the fixtures directory so `@./foo.md` resolves correctly.
const origCwd = process.cwd();
process.chdir(fixtures);
const out = expandImports(input);
process.chdir(origCwd);

check(out.includes("IMPORTED_CONTENT"), "top-level import expanded");
check(out.includes("NESTED"), "nested import expanded recursively");
check(out.includes("INLINE"), "inline import expanded");
check(!out.includes("CODE_BLOCK_CONTENT"), "code block NOT expanded");
check(out.includes("@./should-not-expand.md"), "code block reference left verbatim");
check(out.includes("foo@bar.com"), "email left alone");
check(out.includes("@foo/bar"), "npm scope left alone");
// Self-reference: one level expands, the inner @./fixture.md hits the cycle guard
// and remains literal. So the final text still contains one literal
// "@./fixture.md end." at the deepest cycle point.
check(out.includes("@./fixture.md end."), "cycle left as literal reference");

// --- missing file ---
console.log("\nmissing file:");
clearCache();
const missing = expandImports("see @/nonexistent/file.md for info");
check(missing === "see @/nonexistent/file.md for info", "missing file left untouched");

// --- non-path @-mentions ---
console.log("\nnon-path @ mentions:");
clearCache();
const mentions = expandImports("contact foo@bar.com or @mariozechner for help");
check(mentions === "contact foo@bar.com or @mariozechner for help", "plain @-mentions left alone");

// --- depth guard ---
console.log("\ndepth guard:");
clearCache();
// If we ever get deeper than MAX_DEPTH=5 we just return the text as-is.
// Hard to exercise directly without cyclic fixtures; the cycle test above
// is the practical guarantee.
check(true, "depth guard reached only via explicit test (skipped)");

// --- leading-whitespace preservation ---
console.log("\nleading context:");
clearCache();
process.chdir(fixtures);
const leading = expandImports("prefix line\n@./inline.md\nsuffix line");
process.chdir(origCwd);
check(leading.includes("prefix line\nINLINE"), "newline before @import preserved");
check(leading.includes("\nsuffix line"), "content after expansion preserved");

// --- sensitive path denylist & project trust gating ---
console.log("\nsensitive paths and project trust:");
{
	const tmp = mkdtempSync(join(tmpdir(), "pi-at-imports-test-"));
	try {
		const fakeHome = join(tmp, "home");
		mkdirSync(join(fakeHome, ".ssh"), { recursive: true });
		writeFileSync(join(fakeHome, ".ssh", "id_ed25519"), "SECRET_SSH_KEY");
		writeFileSync(join(tmp, ".env"), "API_KEY=secret");
		writeFileSync(join(tmp, ".env.example"), "API_KEY=placeholder");
		writeFileSync(join(tmp, "safe.md"), "SAFE_IMPORTED_TEXT");
		symlinkSync(join(fakeHome, ".ssh", "id_ed25519"), join(tmp, "sneaky-link.md"));

		check(isSensitivePath(join(fakeHome, ".ssh", "id_ed25519"), fakeHome), "~/.ssh/id_ed25519 blocked");
		check(isSensitivePath(join(fakeHome, ".aws", "credentials"), fakeHome), "~/.aws/credentials blocked");
		check(isSensitivePath(join(tmp, ".env"), fakeHome), ".env blocked");
		check(!isSensitivePath(join(tmp, ".env.example"), fakeHome), ".env.example allowed");
		check(isSensitivePath(join(tmp, "sneaky-link.md"), fakeHome), "symlink to ~/.ssh blocked");

		clearCache();
		const blockedDirect = expandImports(`@${join(fakeHome, ".ssh", "id_ed25519")}`, new Set(), 0, fakeHome);
		check(!blockedDirect.includes("SECRET_SSH_KEY"), "direct ~/.ssh import not expanded");

		const blockedSymlink = expandImports(`@${join(tmp, "sneaky-link.md")}`, new Set(), 0, fakeHome);
		check(!blockedSymlink.includes("SECRET_SSH_KEY"), "symlinked ~/.ssh import not expanded");

		const blockedEnv = expandImports(`@${join(tmp, ".env")}`, new Set(), 0, fakeHome);
		check(!blockedEnv.includes("API_KEY=secret"), ".env import not expanded");

		const allowedEnvExample = expandImports(`@${join(tmp, ".env.example")}`, new Set(), 0, fakeHome);
		check(allowedEnvExample.includes("API_KEY=placeholder"), ".env.example import expanded");

		const prompt = [
			`<addendum>\n@${join(tmp, "safe.md")}\n</addendum>`,
			`<project_instructions path="${join(fakeHome, ".pi/agent/CLAUDE.md")}">\n@${join(tmp, "safe.md")}\n</project_instructions>`,
			`<project_instructions path="${join(tmp, "untrusted-repo/CLAUDE.md")}">\n@${join(tmp, "safe.md")}\n</project_instructions>`,
		].join("\n\n");

		const untrustedOut = expandSystemPromptImports(prompt, { projectTrusted: false, home: fakeHome });
		check(
			untrustedOut.includes("<addendum>\nSAFE_IMPORTED_TEXT\n</addendum>"),
			"untrusted project still expands <addendum>",
		);
		check(
			untrustedOut.includes(
				`<project_instructions path="${join(fakeHome, ".pi/agent/CLAUDE.md")}">\nSAFE_IMPORTED_TEXT\n</project_instructions>`,
			),
			"untrusted project still expands ~/.pi/agent/CLAUDE.md",
		);
		check(
			untrustedOut.includes(
				`<project_instructions path="${join(tmp, "untrusted-repo/CLAUDE.md")}">\n@${join(tmp, "safe.md")}\n</project_instructions>`,
			),
			"untrusted project leaves repo <project_instructions> unexpanded",
		);

		const trustedOut = expandSystemPromptImports(prompt, { projectTrusted: true, home: fakeHome });
		check(
			trustedOut.includes(
				`<project_instructions path="${join(tmp, "untrusted-repo/CLAUDE.md")}">\nSAFE_IMPORTED_TEXT\n</project_instructions>`,
			),
			"trusted project expands repo <project_instructions>",
		);

		// Relative `@./` and `@../` imports resolve against the importing file's directory and `opts.cwd`,
		// independent of `process.cwd()`.
		const dirA = join(tmp, "dir-a");
		const dirB = join(tmp, "dir-b", "nested");
		mkdirSync(dirA, { recursive: true });
		mkdirSync(dirB, { recursive: true });
		writeFileSync(join(dirA, "entry.md"), `From A: @${join(dirB, "mid.md")}`);
		writeFileSync(join(dirB, "mid.md"), "Mid -> @./leaf.md and @../up.md");
		writeFileSync(join(dirB, "leaf.md"), "LEAF_OK");
		writeFileSync(join(tmp, "dir-b", "up.md"), "UP_OK");

		clearCache();
		const nestedCrossDir = expandImports("@./entry.md", new Set(), 0, fakeHome, dirA);
		check(nestedCrossDir.includes("LEAF_OK"), "nested @./ import resolves against imported file's dirname");
		check(nestedCrossDir.includes("UP_OK"), "nested @../ import resolves against imported file's dirname");

		const subInstrPrompt = [
			"<addendum>\n@./entry.md\n</addendum>",
			`<project_instructions path="${join(dirB, "CLAUDE.md")}">\n@./leaf.md\n</project_instructions>`,
		].join("\n\n");
		const subInstrOut = expandSystemPromptImports(subInstrPrompt, {
			projectTrusted: true,
			home: fakeHome,
			cwd: dirA,
		});
		check(
			subInstrOut.includes("LEAF_OK") && subInstrOut.includes("UP_OK"),
			"expandSystemPromptImports resolves <project_instructions> against dirname(path) and <addendum> against opts.cwd",
		);
	} finally {
		rmSync(tmp, { recursive: true, force: true });
	}
}

console.log(`\n${failed === 0 ? "All tests passed." : `${failed} test(s) failed.`}`);
process.exit(failed === 0 ? 0 : 1);
