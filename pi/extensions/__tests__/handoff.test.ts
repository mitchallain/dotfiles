import assert from "node:assert/strict";
import { mkdtempSync, rmSync, utimesSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";

import handoffExtension from "../handoff.ts";

function makeHarness(opts: {
	cwd: string;
	onSend: (settle: (event?: { aborted?: boolean }) => Promise<void>) => void;
	stopReason?: string;
}) {
	let commandHandler: any;
	const settledListeners = new Set<(event: any) => Promise<void>>();
	const notices: Array<{ msg: string; level: string }> = [];
	const editorTexts: string[] = [];
	let newSessionCalls = 0;

	const settle = async (event: { aborted?: boolean } = {}) => {
		for (const fn of [...settledListeners]) {
			await fn(event);
		}
	};

	handoffExtension({
		registerCommand(name: string, spec: any) {
			if (name === "handoff") commandHandler = spec.handler;
		},
		on(event: string, fn: any) {
			if (event === "agent_settled") {
				settledListeners.add(fn);
				return () => settledListeners.delete(fn);
			}
			return () => {};
		},
		sendUserMessage() {
			queueMicrotask(() => opts.onSend(settle));
		},
	} as any);

	const ctx = {
		cwd: opts.cwd,
		hasUI: true,
		ui: {
			notify(msg: string, level: string) {
				notices.push({ msg, level });
			},
			setEditorText(text: string) {
				editorTexts.push(text);
			},
		},
		sessionManager: {
			getSessionFile: () => "/tmp/prev-session.jsonl",
			getBranch: () =>
				opts.stopReason
					? [{ type: "message", message: { role: "assistant", stopReason: opts.stopReason } }]
					: [],
		},
		async newSession({ withSession }: any) {
			newSessionCalls += 1;
			await withSession(ctx);
			return { cancelled: false };
		},
	};

	return {
		run: (args = "") => commandHandler(args, ctx),
		notices,
		editorTexts,
		getNewSessionCalls: () => newSessionCalls,
	};
}

test("/handoff succeeds when HANDOFF.md is freshly created or updated", async () => {
	const dir = mkdtempSync(join(tmpdir(), "pi-handoff-test-"));
	try {
		const h1 = makeHarness({
			cwd: dir,
			stopReason: "stop",
			onSend: async (settle) => {
				writeFileSync(join(dir, "HANDOFF.md"), "# Fresh handoff\n");
				await settle({ aborted: false });
			},
		});
		await h1.run("ship item 12");
		assert.equal(h1.getNewSessionCalls(), 1);
		assert.ok(h1.editorTexts[0]?.includes("Focus on: ship item 12"));

		// Updating an existing HANDOFF.md also succeeds.
		const h2 = makeHarness({
			cwd: dir,
			stopReason: "stop",
			onSend: async (settle) => {
				writeFileSync(join(dir, "HANDOFF.md"), "# Updated handoff\n");
				await settle({ aborted: false });
			},
		});
		await h2.run("");
		assert.equal(h2.getNewSessionCalls(), 1);
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});

test("/handoff refuses stale untouched HANDOFF.md, aborted runs, and error runs", async () => {
	const dir = mkdtempSync(join(tmpdir(), "pi-handoff-stale-"));
	try {
		const handoffFile = join(dir, "HANDOFF.md");
		writeFileSync(handoffFile, "# Old stale handoff\n");
		const past = new Date(Date.now() - 10_000);
		utimesSync(handoffFile, past, past);

		// Model finishes without touching pre-existing HANDOFF.md.
		const stale = makeHarness({
			cwd: dir,
			stopReason: "stop",
			onSend: async (settle) => {
				await settle({ aborted: false });
			},
		});
		await stale.run("");
		assert.equal(stale.getNewSessionCalls(), 0);
		assert.ok(stale.notices.some((n) => n.msg.includes("didn't update HANDOFF.md")));

		// Aborted run even if file was written.
		const aborted = makeHarness({
			cwd: dir,
			stopReason: "aborted",
			onSend: async (settle) => {
				writeFileSync(handoffFile, "# Partial aborted write\n");
				await settle({ aborted: true });
			},
		});
		await aborted.run("");
		assert.equal(aborted.getNewSessionCalls(), 0);
		assert.ok(aborted.notices.some((n) => n.msg.includes("cancelled")));

		// Assistant error run.
		const errored = makeHarness({
			cwd: dir,
			stopReason: "error",
			onSend: async (settle) => {
				await settle({ aborted: false });
			},
		});
		await errored.run("");
		assert.equal(errored.getNewSessionCalls(), 0);
		assert.ok(errored.notices.some((n) => n.level === "error"));
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});
