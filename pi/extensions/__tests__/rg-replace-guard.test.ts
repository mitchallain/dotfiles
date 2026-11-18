import assert from "node:assert/strict";
import test from "node:test";

import rgReplaceGuard, { findRgReplaceFootgun, fixRgReplaceFootgun } from "../rg-replace-guard.ts";

test("detects bundled -r clusters on rg and ripgrep commands", () => {
	assert.equal(findRgReplaceFootgun("rg -rn 'foo' src/"), "-rn");
	assert.equal(findRgReplaceFootgun("rg -nr 'foo' src/"), "-nr");
	assert.equal(findRgReplaceFootgun("rg -rin 'foo' src/"), "-rin");
	assert.equal(findRgReplaceFootgun("/usr/bin/rg -rl foo"), "-rl");
	assert.equal(findRgReplaceFootgun("ripgrep -rc foo"), "-rc");
	assert.equal(findRgReplaceFootgun("rg -.r foo"), "-.r");
	assert.equal(findRgReplaceFootgun("rg \\\n  -rn foo src/"), "-rn");
	assert.equal(findRgReplaceFootgun("files=$(rg -rl foo)"), "-rl");
	assert.equal(findRgReplaceFootgun("git ls-files | xargs -r rg -rn foo"), "-rn");
	assert.equal(findRgReplaceFootgun("FOO=1 env -u BAR sudo -u root rg -rn foo 2>&1"), "-rn");
});

test("ignores non-rg commands, comments, quoted strings, --, flag args, -tr, and -rr", () => {
	assert.equal(findRgReplaceFootgun("node -e 'console.log(\"rg -rr\")'"), null);
	assert.equal(findRgReplaceFootgun("node -e 'console.log(\"rg -rn\")'"), null);
	assert.equal(findRgReplaceFootgun("echo rg -rn"), null);
	assert.equal(findRgReplaceFootgun("command -v rg -rn"), null);
	assert.equal(findRgReplaceFootgun("# rg -rn in comment\nrg -n foo"), null);
	assert.equal(findRgReplaceFootgun('rg "foo -rn bar" src/'), null);
	assert.equal(findRgReplaceFootgun("rg 'foo -rn bar' src/"), null);
	assert.equal(findRgReplaceFootgun('rg "escaped \\" -rn quote" src/'), null);
	assert.equal(findRgReplaceFootgun("rg -- -rn src/"), null);
	assert.equal(findRgReplaceFootgun("rg -e -rn src/"), null);
	assert.equal(findRgReplaceFootgun("rg --regexp -rn src/"), null);
	assert.equal(findRgReplaceFootgun("rg --glob -rn foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg -g -rn foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg -r '$1' foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg --replace='bar' foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg -tr foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg -er src/"), null);
	assert.equal(findRgReplaceFootgun("rg -rr foo src/"), null);
	assert.equal(findRgReplaceFootgun("rg foo src/ | sed -rn 's/a/b/p'"), null);
});

test("still catches bundled -r after valid flag-with-argument pairs", () => {
	assert.equal(findRgReplaceFootgun("rg -t rust -rn foo src/"), "-rn");
	assert.equal(findRgReplaceFootgun("rg -nt rust -rn foo src/"), "-rn");
	assert.equal(findRgReplaceFootgun("rg --regexp=foo -rn src/"), "-rn");
});

test("fixRgReplaceFootgun preserves whitespace, quotes, pipes, and never produces bare '-'", () => {
	const fixed1 = fixRgReplaceFootgun('rg  -rn  "foo -rl bar"  src/ | sed -rn "s/x/y/p"');
	assert.deepEqual(fixed1, {
		command: 'rg  -n  "foo -rl bar"  src/ | sed -rn "s/x/y/p"',
		rewrites: [{ from: "-rn", to: "-n" }],
	});

	const fixed2 = fixRgReplaceFootgun("cd /tmp && rg -rin pat && rg -nr pat2");
	assert.deepEqual(fixed2, {
		command: "cd /tmp && rg -in pat && rg -n pat2",
		rewrites: [
			{ from: "-rin", to: "-in" },
			{ from: "-nr", to: "-n" },
		],
	});

	assert.equal(fixRgReplaceFootgun("rg -rr foo src/"), null);
	assert.equal(fixRgReplaceFootgun('rg "foo -rn bar" src/'), null);
});

test("extension handler blocks by default, honors bypass marker, and supports RG_AUTOFIX", () => {
	let handler: any;
	rgReplaceGuard({
		on(event: string, fn: any) {
			if (event === "tool_call") handler = fn;
		},
	} as any);

	const blocked = handler({ toolName: "bash", input: { command: "rg -rn foo" } }, {});
	assert.equal(blocked?.block, true);

	const bypassed = handler({ toolName: "bash", input: { command: "rg -rn foo # rg-replace-ok" } }, {});
	assert.equal(bypassed, undefined);

	const prevAutofix = process.env.RG_AUTOFIX;
	process.env.RG_AUTOFIX = "1";
	try {
		const event = { toolName: "bash", input: { command: 'rg -rn "foo -rl bar" src/' } };
		const notices: string[] = [];
		const res = handler(event, { ui: { notify: (m: string) => notices.push(m) } });
		assert.equal(res, undefined);
		assert.equal(event.input.command, 'rg -n "foo -rl bar" src/');
		assert.equal(notices.length, 1);
	} finally {
		if (prevAutofix === undefined) delete process.env.RG_AUTOFIX;
		else process.env.RG_AUTOFIX = prevAutofix;
	}
});
