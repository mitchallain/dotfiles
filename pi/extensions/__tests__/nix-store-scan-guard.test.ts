import assert from "node:assert/strict";
import test from "node:test";

import nixStoreScanGuard, {
	findWholeStoreScan,
	isWholeNixStorePath,
	isWholeRootPath,
} from "../nix-store-scan-guard.ts";

test("isWholeNixStorePath and isWholeRootPath classify paths accurately", () => {
	assert.equal(isWholeNixStorePath("/nix/store"), true);
	assert.equal(isWholeNixStorePath("/nix/store/"), true);
	assert.equal(isWholeNixStorePath("/nix/store/."), true);
	assert.equal(isWholeNixStorePath("/nix/store/*-pi"), true);
	assert.equal(isWholeNixStorePath("/nix/store/abc123-pi-1.5.0"), false);
	assert.equal(isWholeNixStorePath("/nix/store/abc-*"), false);

	assert.equal(isWholeRootPath("/"), true);
	assert.equal(isWholeRootPath("//"), true);
	assert.equal(isWholeRootPath("/."), true);
	assert.equal(isWholeRootPath("/*"), true);
	assert.equal(isWholeRootPath("/etc"), false);
	assert.equal(isWholeRootPath("/home/mallain"), false);
});

test("allows regex/pattern arguments and option values containing / or /nix/store", () => {
	assert.equal(findWholeStoreScan('rg "/" src/foo.ts'), null);
	assert.equal(findWholeStoreScan('rg "/*" src/'), null);
	assert.equal(findWholeStoreScan('rg "/nix/store" pi/'), null);
	assert.equal(findWholeStoreScan('rg "/nix/store"'), null);
	assert.equal(findWholeStoreScan('rg "foo /nix/store bar" src/'), null);
	assert.equal(findWholeStoreScan("rg -e '/nix/store' pi/"), null);
	assert.equal(findWholeStoreScan("rg --path-separator / foo src/"), null);
	assert.equal(findWholeStoreScan("grep -rn '/nix/store' scripts/"), null);
	assert.equal(findWholeStoreScan("ag '/' nvim/"), null);
	assert.equal(findWholeStoreScan("fd '/nix/store'"), null);
	assert.equal(findWholeStoreScan("find . -path '/nix/store/*' -prune -o -print"), null);
	assert.equal(findWholeStoreScan("find src \\( -name '/*' -o -name '*.ts' \\)"), null);
	assert.equal(findWholeStoreScan("command -v find /nix/store"), null);
	assert.equal(findWholeStoreScan("# find /nix/store\nrg foo src/"), null);
});

test("blocks actual whole-store and whole-root scans across tools and wrappers", () => {
	assert.deepEqual(findWholeStoreScan("find /nix/store -name 'pi*'"), {
		tool: "find",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("find -L / -maxdepth 2"), {
		tool: "find",
		path: "/",
		kind: "root",
	});
	assert.deepEqual(findWholeStoreScan("sudo -u root find /nix/store"), {
		tool: "find",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("doas -u root fd . /nix/store"), {
		tool: "fd",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("env -u FOO timeout -k 2s 10s rg foo /nix/store"), {
		tool: "rg",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("nice -n 10 ionice -c 3 rg -e foo /nix/store"), {
		tool: "rg",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("rg --files /nix/store"), {
		tool: "rg",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("fd --search-path /nix/store foo"), {
		tool: "fd",
		path: "/nix/store",
		kind: "store",
	});
	assert.deepEqual(findWholeStoreScan("fd -C / foo"), {
		tool: "fd",
		path: "/",
		kind: "root",
	});
	assert.deepEqual(findWholeStoreScan("grep -rn foo /nix/store/"), {
		tool: "grep",
		path: "/nix/store/",
		kind: "store",
	});
	assert.equal(findWholeStoreScan("grep foo /nix/store"), null);
	assert.equal(findWholeStoreScan("rg foo /nix/store/abc123-pi-1.5.0/lib"), null);
});

test("extension handler blocks whole-store scan and honors bypass marker", () => {
	let handler: any;
	nixStoreScanGuard({
		on(event: string, fn: any) {
			if (event === "tool_call") handler = fn;
		},
	} as any);

	const blocked = handler({ toolName: "bash", input: { command: "sudo -u root find /nix/store" } });
	assert.equal(blocked?.block, true);

	const allowed = handler({ toolName: "bash", input: { command: 'rg "/nix/store" pi/' } });
	assert.equal(allowed, undefined);

	const bypassed = handler({
		toolName: "bash",
		input: { command: "find /nix/store -maxdepth 1 # nix-store-scan-ok" },
	});
	assert.equal(bypassed, undefined);
});
