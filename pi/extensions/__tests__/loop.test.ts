import assert from "node:assert/strict";
import { mkdtempSync, rmSync, utimesSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";

import {
	CONTEXT_GRACE_TURNS,
	DEFAULT_MAX_LEGS,
	DEFAULT_MAX_TIME_MS,
	DEFAULT_RETRIES,
	evaluateLegChecks,
	evaluateTurnBudgets,
	formatLoopStatus,
	LOOP_ENTRY_TYPE,
	LOOP_SIGNAL_TOOL,
	type LoopState,
	OUTER_GRACE_TURNS,
	parseCostUsd,
	parseDurationMs,
	parseLoopArgs,
	parseTokenCount,
	parseWrapAt,
	resolveWrapAtTokens,
} from "../loop/core.ts";
import loopExtension from "../loop/index.ts";
import { MODE_SET_EVENT } from "../mode.ts";

function makeBaseState(overrides: Partial<LoopState> = {}): LoopState {
	return {
		id: "test-run",
		status: "running",
		config: {
			goal: "Work through @PLAN.md",
			maxLegs: 10,
			maxTimeMs: 90 * 60 * 1000,
			maxTokens: null,
			maxCost: null,
			wrapAt: { kind: "tokens", value: 160_000 },
			retries: 2,
			commit: true,
		},
		leg: 2,
		startedAtMs: 0,
		pausedDurationMs: 0,
		totalTokens: 245_000,
		totalCost: 1.82,
		baseSha: "aaaa1111bbbb2222",
		inGitRepo: true,
		handoffTracked: false,
		legStartSha: "aaaa1111bbbb2222",
		handoffPrevMtimeMs: null,
		handoffPrevContent: null,
		legRetries: 0,
		headsUpSent: false,
		wrapUpSent: false,
		wrapGraceTurns: 0,
		legWrapReason: null,
		pauseRequested: false,
		...overrides,
	};
}

test("parsers handle durations, token counts, wrap-at specs, and costs", () => {
	assert.equal(parseDurationMs("45s"), 45_000);
	assert.equal(parseDurationMs("90m"), 90 * 60 * 1000);
	assert.equal(parseDurationMs("1.5h"), 90 * 60 * 1000);
	assert.equal(parseDurationMs("2h30m"), 150 * 60 * 1000);
	assert.equal(parseDurationMs("none"), 0);
	assert.equal(parseDurationMs("invalid"), null);

	assert.equal(parseTokenCount("160k"), 160_000);
	assert.equal(parseTokenCount("1.5M"), 1_500_000);
	assert.equal(parseTokenCount("200_000"), 200_000);
	assert.equal(parseTokenCount("0"), null);

	assert.deepEqual(parseWrapAt("160k"), { kind: "tokens", value: 160_000 });
	assert.deepEqual(parseWrapAt("75%"), { kind: "percent", value: 75 });
	assert.equal(parseWrapAt("100%"), null);
	assert.equal(resolveWrapAtTokens({ kind: "percent", value: 75 }, 200_000), 150_000);

	assert.equal(parseCostUsd("$5"), 5);
	assert.equal(parseCostUsd("2.50"), 2.5);
	assert.equal(parseCostUsd("-1"), null);
});

test("parseLoopArgs handles subcommands, quoted goals, and flags in any position", () => {
	assert.deepEqual(parseLoopArgs(""), { kind: "help" });
	assert.deepEqual(parseLoopArgs("status"), { kind: "status" });
	assert.deepEqual(parseLoopArgs("pause"), { kind: "pause" });
	assert.deepEqual(parseLoopArgs("stop"), { kind: "stop" });
	assert.deepEqual(parseLoopArgs("resume focus on tests"), { kind: "resume", note: "focus on tests" });

	const parsed = parseLoopArgs(
		'"Work through @PLAN.md one phase per session" --max 6 --max-time=2h --max-tokens 1M --max-cost $5 --wrap-at 140k --retries 1 --no-commit',
	);
	assert.equal(parsed.kind, "start");
	if (parsed.kind === "start") {
		assert.equal(parsed.config.goal, "Work through @PLAN.md one phase per session");
		assert.equal(parsed.config.maxLegs, 6);
		assert.equal(parsed.config.maxTimeMs, 2 * 60 * 60 * 1000);
		assert.equal(parsed.config.maxTokens, 1_000_000);
		assert.equal(parsed.config.maxCost, 5);
		assert.deepEqual(parsed.config.wrapAt, { kind: "tokens", value: 140_000 });
		assert.equal(parsed.config.retries, 1);
		assert.equal(parsed.config.commit, false);
	}

	const defaults = parseLoopArgs("Refactor auth module");
	assert.equal(defaults.kind, "start");
	if (defaults.kind === "start") {
		assert.equal(defaults.config.maxLegs, DEFAULT_MAX_LEGS);
		assert.equal(defaults.config.maxTimeMs, DEFAULT_MAX_TIME_MS);
		assert.equal(defaults.config.retries, DEFAULT_RETRIES);
		assert.equal(defaults.config.commit, true);
	}

	const bad = parseLoopArgs("Fix bug --unknown-flag 123");
	assert.equal(bad.kind, "error");
});

test("formatLoopStatus includes token and cost budgets when provided", () => {
	const now = 14 * 60 * 1000;
	const base = makeBaseState();
	assert.equal(formatLoopStatus(base, now), "loop 2/10 · 14m/1h30m · 245k ($1.82)");

	const withBoth = makeBaseState({
		config: { ...base.config, maxTokens: 1_000_000, maxCost: 5 },
	});
	assert.equal(formatLoopStatus(withBoth, now), "loop 2/10 · 14m/1h30m · 245k/1.0M · $1.82/$5.00");

	const withTokensOnly = makeBaseState({
		config: { ...base.config, maxTokens: 500_000 },
	});
	assert.equal(formatLoopStatus(withTokensOnly, now), "loop 2/10 · 14m/1h30m · 245k/500k ($1.82)");

	const withCostOnly = makeBaseState({
		config: { ...base.config, maxCost: 5 },
	});
	assert.equal(formatLoopStatus(withCostOnly, now), "loop 2/10 · 14m/1h30m · 245k · $1.82/$5.00");

	const paused = makeBaseState({
		status: "paused",
		pausedAtMs: 10 * 60 * 1000,
	});
	// Elapsed freezes at pausedAtMs
	assert.equal(formatLoopStatus(paused, 50 * 60 * 1000), "loop paused 2/10 · 10m/1h30m · 245k ($1.82)");

	const wrapping = makeBaseState({ wrapUpSent: true });
	assert.equal(formatLoopStatus(wrapping, now), "loop 2/10 [wrap] · 14m/1h30m · 245k ($1.82)");
});

test("evaluateTurnBudgets fires one-shot heads-up at 75%, wrap-up at 100%, and aborts after grace window", () => {
	let s = makeBaseState({ totalTokens: 0, totalCost: 0 });

	// Below 75% (120k) -> silent
	let r = evaluateTurnBudgets(s, {
		contextTokens: 100_000,
		contextWindow: 200_000,
		nowMs: 60_000,
		turnTokens: 20_000,
		turnCost: 0.1,
		messageEntryId: "m1",
		isContinuing: true,
	});
	assert.equal(r.decision.action, "none");
	assert.equal(r.nextState.totalTokens, 20_000);
	s = r.nextState;

	// Duplicate messageEntryId is not double-counted
	r = evaluateTurnBudgets(s, {
		contextTokens: 100_000,
		contextWindow: 200_000,
		nowMs: 61_000,
		turnTokens: 20_000,
		turnCost: 0.1,
		messageEntryId: "m1",
		isContinuing: true,
	});
	assert.equal(r.nextState.totalTokens, 20_000);

	// 75% (120k) -> one-shot heads-up
	r = evaluateTurnBudgets(s, {
		contextTokens: 125_000,
		contextWindow: 200_000,
		nowMs: 120_000,
		turnTokens: 10_000,
		turnCost: 0.05,
		messageEntryId: "m2",
		isContinuing: true,
	});
	assert.equal(r.decision.action, "heads_up");
	s = r.nextState;

	// Second turn at 135k -> no repeat heads-up (cache friendly)
	r = evaluateTurnBudgets(s, {
		contextTokens: 135_000,
		contextWindow: 200_000,
		nowMs: 130_000,
		turnTokens: 10_000,
		turnCost: 0.05,
		messageEntryId: "m3",
		isContinuing: true,
	});
	assert.equal(r.decision.action, "none");
	s = r.nextState;

	// 100% (160k) -> wrap-up
	r = evaluateTurnBudgets(s, {
		contextTokens: 162_000,
		contextWindow: 200_000,
		nowMs: 140_000,
		turnTokens: 15_000,
		turnCost: 0.08,
		messageEntryId: "m4",
		isContinuing: true,
	});
	assert.equal(r.decision.action, "wrap_context");
	assert.equal(r.nextState.legWrapReason, "context");
	s = r.nextState;

	// Grace turns -> aborts at CONTEXT_GRACE_TURNS
	for (let i = 1; i <= CONTEXT_GRACE_TURNS; i++) {
		r = evaluateTurnBudgets(s, {
			contextTokens: 165_000 + i * 1000,
			contextWindow: 200_000,
			nowMs: 140_000 + i * 1000,
			turnTokens: 1_000,
			turnCost: 0.01,
			messageEntryId: `g${i}`,
			isContinuing: true,
		});
		s = r.nextState;
		if (i < CONTEXT_GRACE_TURNS) {
			assert.equal(r.decision.action, "none");
		} else {
			assert.equal(r.decision.action, "abort_grace");
		}
	}
});

test("evaluateTurnBudgets triggers graceful wrap-up on outer cost/token/time caps", () => {
	const base = makeBaseState({
		totalTokens: 0,
		totalCost: 0,
		config: {
			goal: "Task",
			maxLegs: 10,
			maxTimeMs: 60 * 60 * 1000,
			maxTokens: 300_000,
			maxCost: 2.0,
			wrapAt: { kind: "tokens", value: 160_000 },
			retries: 2,
			commit: true,
		},
	});

	let r = evaluateTurnBudgets(base, {
		contextTokens: 50_000,
		contextWindow: 200_000,
		nowMs: 10_000,
		turnTokens: 50_000,
		turnCost: 2.1,
		messageEntryId: "m1",
		isContinuing: true,
	});
	assert.equal(r.decision.action, "wrap_budget");
	assert.equal(r.nextState.legWrapReason, "budget");

	let s = r.nextState;
	for (let i = 1; i <= OUTER_GRACE_TURNS; i++) {
		r = evaluateTurnBudgets(s, {
			contextTokens: 55_000,
			contextWindow: 200_000,
			nowMs: 10_000 + i * 1000,
			turnTokens: 5_000,
			turnCost: 0.05,
			messageEntryId: `og${i}`,
			isContinuing: true,
		});
		s = r.nextState;
		assert.equal(r.decision.action, i < OUTER_GRACE_TURNS ? "none" : "abort_grace");
	}
});

test("evaluateLegChecks validates HANDOFF.md freshness, clean tree, new commit, and untracked HANDOFF protection", () => {
	const s = makeBaseState();

	const clean = evaluateLegChecks(s, "handoff", {
		handoffExists: true,
		handoffNonEmpty: true,
		handoffUpdated: true,
		trackedDirtyFiles: [],
		headSha: "cccc3333",
		committedFilesSinceLegStart: ["src/foo.ts"],
	});
	assert.equal(clean.ok, true);

	const bad = evaluateLegChecks(s, "handoff", {
		handoffExists: true,
		handoffNonEmpty: true,
		handoffUpdated: false,
		trackedDirtyFiles: ["src/a.ts"],
		headSha: s.legStartSha,
		committedFilesSinceLegStart: ["HANDOFF.md"],
	});
	assert.equal(bad.ok, false);
	assert.equal(bad.issues.length, 4);

	// On "done", a clean repo with no new commit in this leg is allowed (e.g. final leg found everything already done)
	const doneOk = evaluateLegChecks(s, "done", {
		handoffExists: true,
		handoffNonEmpty: true,
		handoffUpdated: false,
		trackedDirtyFiles: [],
		headSha: s.legStartSha,
		committedFilesSinceLegStart: [],
	});
	assert.equal(doneOk.ok, true);
});

function makeExtensionHarness(opts: {
	cwd: string;
	confirmResult?: boolean;
	git?: {
		inGitRepo?: boolean;
		headSha?: string;
		dirtyFiles?: string[];
		handoffTracked?: boolean;
		committedFiles?: string[];
	};
}) {
	const handlers = new Map<string, (...args: any[]) => any>();
	const modeEvents: Array<{ mode: string; source?: string }> = [];
	const entries: any[] = [];
	const sentUserMessages: Array<{ msg: string; opts?: any }> = [];
	const replacementSentMessages: string[] = [];
	const notices: Array<{ msg: string; level: string }> = [];
	const statuses = new Map<string, string | undefined>();
	let commandHandler: any;
	let signalTool: any;
	let activeTools = ["read", "bash", "edit", "write"];
	let lastStopReason: string | undefined = "stop";
	let abortCount = 0;
	let newSessionCalls = 0;
	let setupEntries: any[] = [];
	let gitState = {
		inGitRepo: opts.git?.inGitRepo ?? true,
		headSha: opts.git?.headSha ?? "1111aaaa",
		dirtyFiles: opts.git?.dirtyFiles ?? ([] as string[]),
		handoffTracked: opts.git?.handoffTracked ?? false,
		committedFiles: opts.git?.committedFiles ?? ([] as string[]),
	};

	const pi = {
		on(name: string, fn: (...args: any[]) => any) {
			handlers.set(name, fn);
		},
		events: {
			emit(name: string, data: any) {
				if (name === MODE_SET_EVENT) modeEvents.push(data);
			},
			on() {},
		},
		registerTool(spec: any) {
			if (spec.name === LOOP_SIGNAL_TOOL) signalTool = spec;
		},
		registerCommand(name: string, spec: any) {
			if (name === "loop") commandHandler = spec.handler;
		},
		getActiveTools: () => [...activeTools],
		setActiveTools(next: string[]) {
			activeTools = [...next];
		},
		appendEntry(customType: string, data: unknown) {
			entries.push({ type: "custom", customType, data });
		},
		sendUserMessage(msg: string, sendOpts?: any) {
			sentUserMessages.push({ msg, opts: sendOpts });
		},
		async exec(_cmd: string, args: string[]) {
			const joined = args.join(" ");
			if (joined.startsWith("rev-parse --is-inside-work-tree")) {
				return gitState.inGitRepo ? { code: 0, stdout: "true\n", stderr: "" } : { code: 128, stdout: "", stderr: "" };
			}
			if (joined === "rev-parse HEAD") {
				return { code: 0, stdout: `${gitState.headSha}\n`, stderr: "" };
			}
			if (joined.startsWith("status --porcelain")) {
				const out = gitState.dirtyFiles.map((f) => ` M ${f}`).join("\n");
				return { code: 0, stdout: out ? `${out}\n` : "", stderr: "" };
			}
			if (joined.startsWith("ls-files --error-unmatch HANDOFF.md")) {
				return { code: gitState.handoffTracked ? 0 : 1, stdout: "", stderr: "" };
			}
			if (joined.startsWith("diff --name-only")) {
				return { code: 0, stdout: gitState.committedFiles.join("\n"), stderr: "" };
			}
			return { code: 0, stdout: "", stderr: "" };
		},
	} as any;

	const ctx = {
		cwd: opts.cwd,
		hasUI: true,
		isIdle: () => true,
		model: { contextWindow: 200_000 },
		getContextUsage: () => ({ tokens: 40_000, contextWindow: 200_000, percent: 20 }),
		abort() {
			abortCount += 1;
		},
		ui: {
			theme: { fg: (_c: string, t: string) => t },
			notify(msg: string, level: string) {
				notices.push({ msg, level });
			},
			setStatus(key: string, value: string | undefined) {
				statuses.set(key, value);
			},
			async confirm() {
				return opts.confirmResult ?? true;
			},
			setEditorText() {},
		},
		sessionManager: {
			getSessionFile: () => "/tmp/session-1.jsonl",
			getBranch: () => [
				...entries,
				...(lastStopReason
					? [{ type: "message", message: { role: "assistant", stopReason: lastStopReason } }]
					: []),
			],
		},
		async newSession({ setup, withSession }: any) {
			newSessionCalls += 1;
			setupEntries = [];
			await setup?.({
				appendCustomEntry(customType: string, data: unknown) {
					setupEntries.push({ type: "custom", customType, data });
				},
			});
			const replacementCtx = {
				...ctx,
				async sendUserMessage(msg: string) {
					replacementSentMessages.push(msg);
				},
			};
			await withSession(replacementCtx);
			return { cancelled: false };
		},
	} as any;

	loopExtension(pi);

	return {
		ctx,
		gitState,
		entries,
		modeEvents,
		sentUserMessages,
		replacementSentMessages,
		notices,
		statuses,
		get activeTools() {
			return activeTools;
		},
		get abortCount() {
			return abortCount;
		},
		get newSessionCalls() {
			return newSessionCalls;
		},
		get setupEntries() {
			return setupEntries;
		},
		setStopReason(reason: string) {
			lastStopReason = reason;
		},
		runLoop: (args: string) => commandHandler(args, ctx),
		callSignalTool: (params: any) => signalTool.execute("tc-1", params),
		emitSessionStart: (branch?: any[]) => {
			if (branch) {
				entries.length = 0;
				entries.push(...branch);
			}
			return handlers.get("session_start")?.({}, ctx);
		},
		emitTurnEnd: (event: any) => handlers.get("turn_end")?.(event, ctx),
		emitSettled: (event: any = {}) => handlers.get("agent_settled")?.(event, ctx),
		emitShutdown: () => handlers.get("session_shutdown")?.({}, ctx),
	};
}

test("full relay flow: start -> retry missing handoff -> handoff to leg 2 -> leg 2 restore -> done", async () => {
	const dir = mkdtempSync(join(tmpdir(), "pi-loop-test-"));
	try {
		const h = makeExtensionHarness({ cwd: dir, git: { headSha: "aaaa0000" } });
		h.emitSessionStart();
		assert.ok(!h.activeTools.includes(LOOP_SIGNAL_TOOL));

		await h.runLoop('"Work through PLAN.md" --max 4 --max-cost 5');
		assert.equal(h.modeEvents.at(-1)?.mode, "loop");
		assert.ok(h.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.equal(h.sentUserMessages.length, 1);
		assert.match(h.sentUserMessages[0].msg, /\[Loop session 1\/4\]/);
		assert.match(h.statuses.get("loop") ?? "", /^loop 1\/4/);

		// Simulate turn_end with usage
		h.emitTurnEnd({
			messageEntryId: "m1",
			message: { role: "assistant", usage: { totalTokens: 50_000, cost: { total: 0.4 } } },
			toolResults: [],
			entries: [],
			outcome: "completed",
		});
		assert.match(h.statuses.get("loop") ?? "", /50k · \$0\.40\/\$5\.00/);

		// Model settles without updating HANDOFF.md or committing -> dispatches _settle -> retries in-session
		h.emitSettled({ aborted: false });
		assert.equal(h.sentUserMessages.at(-1)?.msg, "/loop _settle");
		assert.equal(h.sentUserMessages.at(-1)?.opts?.expandPromptTemplates, true);

		await h.runLoop("_settle");
		assert.equal(h.newSessionCalls, 0);
		assert.match(h.sentUserMessages.at(-1)?.msg ?? "", /\[Loop post-session check\]/);

		// Model now writes HANDOFF.md and commits
		const handoffPath = join(dir, "HANDOFF.md");
		writeFileSync(handoffPath, "# Handoff\nCompleted phase 1.\n");
		const future = new Date(Date.now() + 2000);
		utimesSync(handoffPath, future, future);
		h.gitState.headSha = "bbbb1111";
		h.gitState.committedFiles = ["src/phase1.ts"];

		h.emitSettled({ aborted: false });
		await h.runLoop("_settle");
		assert.equal(h.newSessionCalls, 1);
		assert.equal(h.setupEntries.length, 1);
		assert.equal(h.setupEntries[0].customType, LOOP_ENTRY_TYPE);
		assert.equal(h.setupEntries[0].data.leg, 2);
		assert.equal(h.replacementSentMessages.length, 1);
		assert.match(h.replacementSentMessages[0], /\[Loop session 2\/4\]/);

		// Simulate fresh session 2 restoring from setupEntries and signaling done
		const h2 = makeExtensionHarness({ cwd: dir, git: { headSha: "cccc2222" } });
		h2.emitSessionStart(h.setupEntries);
		assert.equal(h2.modeEvents.at(-1)?.mode, "loop");
		assert.ok(h2.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.match(h2.statuses.get("loop") ?? "", /^loop 2\/4/);

		const toolRes = await h2.callSignalTool({ status: "done", reason: "All phases complete" });
		assert.equal(toolRes.terminate, true);
		h2.emitSettled({ aborted: false });
		await h2.runLoop("_settle");

		assert.equal(h2.modeEvents.at(-1)?.mode, "normal");
		assert.ok(!h2.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.equal(h2.statuses.get("loop"), undefined);
		assert.match(h2.notices.at(-1)?.msg ?? "", /Loop completed/);

		h.emitShutdown();
		h2.emitShutdown();
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});

test("Esc abort pauses loop cleanly and /loop resume + /loop stop work", async () => {
	const dir = mkdtempSync(join(tmpdir(), "pi-loop-test-"));
	try {
		const h = makeExtensionHarness({ cwd: dir });
		h.emitSessionStart();
		await h.runLoop("Refactor module");

		// Simulate Esc abort
		h.setStopReason("aborted");
		h.emitSettled({ aborted: true });
		assert.equal(h.modeEvents.at(-1)?.mode, "normal");
		assert.ok(!h.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.match(h.statuses.get("loop") ?? "", /^loop paused 1\/10/);

		// Resume with extra note
		h.setStopReason("stop");
		await h.runLoop("resume skip flaky test");
		assert.equal(h.modeEvents.at(-1)?.mode, "loop");
		assert.ok(h.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.match(h.sentUserMessages.at(-1)?.msg ?? "", /skip flaky test/);

		// Stop cleans everything up
		await h.runLoop("stop");
		assert.equal(h.modeEvents.at(-1)?.mode, "normal");
		assert.ok(!h.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.equal(h.statuses.get("loop"), undefined);

		h.emitShutdown();
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});
