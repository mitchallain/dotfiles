import assert from "node:assert/strict";
import { mkdtempSync, rmSync, utimesSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";

import handoffExtension, {
	buildHandoffReadPrompt,
	buildHandoffWritePrompt,
	extractNextSessionPrompt,
} from "../handoff.ts";

function makeHarness(opts: {
	cwd: string;
	onSend?: (settle: (event?: { aborted?: boolean }) => Promise<void>) => void;
	stopReason?: string;
	branch?: any[];
	isIdle?: boolean;
	sendThrows?: Error;
	replacementSendThrows?: Error;
	newSessionCancelled?: boolean;
}) {
	let commandHandler: any;
	const settledListeners = new Set<(event: any) => Promise<void>>();
	const notices: Array<{ msg: string; level: string }> = [];
	const editorTexts: string[] = [];
	const sentUserMessages: string[] = [];
	const replacementSentUserMessages: string[] = [];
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
		sendUserMessage(msg: string) {
			if (opts.sendThrows) {
				throw opts.sendThrows;
			}
			sentUserMessages.push(msg);
			queueMicrotask(() => opts.onSend?.(settle));
		},
	} as any);

	const ctx = {
		cwd: opts.cwd,
		hasUI: true,
		isIdle: () => opts.isIdle ?? true,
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
				opts.branch ??
				(opts.stopReason
					? [{ type: "message", message: { role: "assistant", stopReason: opts.stopReason } }]
					: []),
		},
		async newSession({ withSession }: any) {
			newSessionCalls += 1;
			if (opts.newSessionCancelled) {
				return { cancelled: true };
			}
			const replacementCtx = {
				...ctx,
				async sendUserMessage(msg: string) {
					if (opts.replacementSendThrows) {
						throw opts.replacementSendThrows;
					}
					replacementSentUserMessages.push(msg);
				},
			};
			await withSession(replacementCtx);
			return { cancelled: false };
		},
	};

	return {
		run: (args = "") => commandHandler(args, ctx),
		notices,
		editorTexts,
		sentUserMessages,
		replacementSentUserMessages,
		getNewSessionCalls: () => newSessionCalls,
		getSettledListenerCount: () => settledListeners.size,
	};
}

test("/handoff passes <goal> and existing-file context to both outgoing and incoming prompts", async () => {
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
		assert.equal(h1.sentUserMessages.length, 1);
		assert.ok(h1.sentUserMessages[0]?.startsWith("Write HANDOFF.md"));
		assert.ok(h1.sentUserMessages[0]?.includes('The next session\'s goal will be: "ship item 12"'));
		assert.ok(h1.sentUserMessages[0]?.includes("without asking for confirmation"));
		assert.equal(
			h1.replacementSentUserMessages[0],
			"Read HANDOFF.md in the current directory for context from the previous session, then focus on: ship item 12",
		);
		assert.ok(!h1.replacementSentUserMessages[0]?.includes("Continue from where we left off."));
		assert.equal(h1.editorTexts.length, 0);

		// Updating an existing HANDOFF.md without a goal switches to Update + Continue wording.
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
		assert.equal(h2.sentUserMessages.length, 1);
		assert.ok(h2.sentUserMessages[0]?.startsWith("Update HANDOFF.md"));
		assert.equal(
			h2.replacementSentUserMessages[0],
			"Read HANDOFF.md in the current directory. It contains the full context from the previous session. Continue from where we left off.",
		);
		assert.equal(h2.editorTexts.length, 0);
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

test("/handoff guards busy, empty, send-failure, and cancelled-switch states cleanly", async () => {
	const dir = mkdtempSync(join(tmpdir(), "pi-handoff-guards-"));
	try {
		// Busy session (!isIdle)
		const busy = makeHarness({
			cwd: dir,
			stopReason: "stop",
			isIdle: false,
		});
		await busy.run("fix race");
		assert.equal(busy.sentUserMessages.length, 0);
		assert.ok(busy.notices.some((n) => n.msg.includes("Wait for the current response")));

		// Empty session (no messages/compaction/branch_summary)
		const empty = makeHarness({
			cwd: dir,
			branch: [{ type: "model_change" }],
		});
		await empty.run("");
		assert.equal(empty.sentUserMessages.length, 0);
		assert.ok(empty.notices.some((n) => n.msg.includes("No conversation to hand off")));

		// sendUserMessage throws synchronously -> unsubscribes agent_settled listener
		const sendErr = makeHarness({
			cwd: dir,
			stopReason: "stop",
			sendThrows: new Error("streaming active"),
		});
		await sendErr.run("");
		assert.equal(sendErr.getSettledListenerCount(), 0);
		assert.ok(sendErr.notices.some((n) => n.msg.includes("Handoff failed to start: streaming active")));

		// Cancelled session switch
		const cancelledSwitch = makeHarness({
			cwd: dir,
			stopReason: "stop",
			newSessionCancelled: true,
			onSend: async (settle) => {
				writeFileSync(join(dir, "HANDOFF.md"), "# Ready\n");
				await settle({ aborted: false });
			},
		});
		await cancelledSwitch.run("");
		assert.equal(cancelledSwitch.getNewSessionCalls(), 1);
		assert.ok(cancelledSwitch.notices.some((n) => n.msg.includes("New session cancelled")));

		// Replacement session sendUserMessage failure -> falls back to pre-filling editor
		const replacementErr = makeHarness({
			cwd: dir,
			stopReason: "stop",
			replacementSendThrows: new Error("model unavailable"),
			onSend: async (settle) => {
				writeFileSync(join(dir, "HANDOFF.md"), "# Fallback ready\n");
				await settle({ aborted: false });
			},
		});
		await replacementErr.run("keep going");
		assert.equal(replacementErr.getNewSessionCalls(), 1);
		assert.equal(replacementErr.replacementSentUserMessages.length, 0);
		assert.equal(
			replacementErr.editorTexts[0],
			"Read HANDOFF.md in the current directory for context from the previous session, then focus on: keep going",
		);
		assert.ok(
			replacementErr.notices.some(
				(n) =>
					n.level === "error" &&
					n.msg.includes("Handoff prompt failed to submit: model unavailable"),
			),
		);

		// Direct prompt builders
		assert.ok(buildHandoffWritePrompt({ goal: "", hasExisting: false }).startsWith("Write HANDOFF.md"));
		assert.ok(buildHandoffWritePrompt({ goal: "x", hasExisting: true }).startsWith("Update HANDOFF.md"));
		assert.ok(buildHandoffReadPrompt("x").endsWith("then focus on: x"));
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});

test("/handoff extracts model-authored ## Next Session Prompt from HANDOFF.md", async () => {
	assert.equal(
		extractNextSessionPrompt("# Handoff\n\n## Next Session Prompt\nRead HANDOFF.md and finish migrating auth.\n"),
		"Read HANDOFF.md and finish migrating auth.",
	);
	assert.equal(
		extractNextSessionPrompt(
			"## Next Session Prompt\n```text\nRead HANDOFF.md and verify the Nix build.\n```\n## Notes\nignore me",
		),
		"Read HANDOFF.md and verify the Nix build.",
	);
	assert.equal(
		extractNextSessionPrompt("## Next Session Prompt\n> Fix the flaky timer test next.\n"),
		"Read HANDOFF.md in the current directory. Fix the flaky timer test next.",
	);
	assert.equal(extractNextSessionPrompt("## Next Session Prompt\n\n## Other\ntext"), null);
	assert.equal(extractNextSessionPrompt("# No prompt section"), null);

	const dir = mkdtempSync(join(tmpdir(), "pi-handoff-authored-"));
	try {
		const h = makeHarness({
			cwd: dir,
			stopReason: "stop",
			onSend: async (settle) => {
				writeFileSync(
					join(dir, "HANDOFF.md"),
					"# Handoff\n\n## Status\nTests pass.\n\n## Next Session Prompt\nRead HANDOFF.md and implement the retry backoff metrics.\n",
				);
				await settle({ aborted: false });
			},
		});
		await h.run("");
		assert.equal(h.getNewSessionCalls(), 1);
		assert.equal(
			h.replacementSentUserMessages[0],
			"Read HANDOFF.md and implement the retry backoff metrics.",
		);
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});
