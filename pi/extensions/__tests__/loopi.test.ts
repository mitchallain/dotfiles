import assert from "node:assert/strict";
import { mkdtempSync, rmSync, utimesSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import test from "node:test";

import {
	buildLegPrompt,
	buildPreflightSummary,
	buildWrapUpMessage,
	DEFAULT_MAX_LEGS,
	DEFAULT_MAX_TIME_MS,
	DEFAULT_RETRIES,
	evaluateLegChecks,
	evaluateTurnBudgets,
	extractMessageUsage,
	formatLoopStatus,
	LOOP_ENTRY_TYPE,
	LOOP_SIGNAL_TOOL,
	type LoopState,
	OUTER_GRACE_FINAL_WARN_REMAINING,
	OUTER_GRACE_TURNS,
	parseCostUsd,
	parseDurationMs,
	parseLoopArgs,
	parseTokenCount,
	parseWrapAt,
	resolveWrapAtTokens,
} from "../loopi/core.ts";
import loopExtension from "../loopi/index.ts";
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
	assert.deepEqual(parseLoopArgs("stop"), { kind: "stop", now: false });
	assert.deepEqual(parseLoopArgs("stop --now"), { kind: "stop", now: true });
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
	assert.equal(formatLoopStatus(base, now), "loop 2/10 · 14m/1h30m · 245k new ($1.82)");

	const withBoth = makeBaseState({
		config: { ...base.config, maxTokens: 1_000_000, maxCost: 5 },
	});
	assert.equal(formatLoopStatus(withBoth, now), "loop 2/10 · 14m/1h30m · 245k/1.0M new · $1.82/$5.00");

	const withTokensOnly = makeBaseState({
		config: { ...base.config, maxTokens: 500_000 },
	});
	assert.equal(formatLoopStatus(withTokensOnly, now), "loop 2/10 · 14m/1h30m · 245k/500k new ($1.82)");

	const withCostOnly = makeBaseState({
		config: { ...base.config, maxCost: 5 },
	});
	assert.equal(formatLoopStatus(withCostOnly, now), "loop 2/10 · 14m/1h30m · 245k new · $1.82/$5.00");

	const paused = makeBaseState({
		status: "paused",
		pausedAtMs: 10 * 60 * 1000,
	});
	// Elapsed freezes at pausedAtMs
	assert.equal(formatLoopStatus(paused, 50 * 60 * 1000), "loop paused 2/10 · 10m/1h30m · 245k new ($1.82)");

	const wrapping = makeBaseState({ wrapUpSent: true });
	assert.equal(formatLoopStatus(wrapping, now), "loop 2/10 [wrap] · 14m/1h30m · 245k new ($1.82)");
	assert.match(formatLoopStatus(makeBaseState({ exitRequest: "stop", wrapUpSent: true }), now), /^loop 2\/10 \[stopping\]/);
});

test("formatLoopStatus hides zero cost unless --max-cost is set", () => {
	const now = 14 * 60 * 1000;
	const base = makeBaseState({ totalCost: 0 });
	assert.equal(formatLoopStatus(base, now), "loop 2/10 · 14m/1h30m · 245k new");

	const capped = makeBaseState({ totalCost: 0, config: { ...base.config, maxCost: 5 } });
	assert.equal(formatLoopStatus(capped, now), "loop 2/10 · 14m/1h30m · 245k new · $0.00/$5.00");
});

test("extractMessageUsage counts new tokens, not cache re-reads", () => {
	const usage = (u: object) => extractMessageUsage({ role: "assistant", usage: u });

	assert.deepEqual(
		usage({ input: 2, output: 512, cacheRead: 85_186, cacheWrite: 1_410, totalTokens: 87_110, cost: { total: 0.1 } }),
		{ tokens: 1_924, cost: 0.1 },
	);
	assert.equal(usage({ input: 0, output: 0, cacheRead: 5_000, cacheWrite: 0, totalTokens: 5_000 }).tokens, 0);
	// No breakdown -> fall back to the provider total
	assert.equal(usage({ totalTokens: 50_000 }).tokens, 50_000);
	assert.deepEqual(extractMessageUsage({ role: "user" }), { tokens: 0, cost: 0 });
});

test("buildPreflightSummary warns when --max-cost cannot trigger", () => {
	const { config } = makeBaseState();
	const facts = { inGitRepo: true, baseSha: "aaaa1111", dirtyTrackedCount: 0 };
	const capped = { ...config, maxCost: 5 };
	assert.match(buildPreflightSummary(capped, { ...facts, modelUnpriced: true }), /--max-cost will never trigger/);
	assert.doesNotMatch(buildPreflightSummary(capped, { ...facts, modelUnpriced: false }), /never trigger/);
	assert.doesNotMatch(buildPreflightSummary(config, { ...facts, modelUnpriced: true }), /never trigger/);
});

test("a HANDOFF.md that predates the loop is announced, treated as background, and preserved", () => {
	const { config } = makeBaseState();
	const facts = { inGitRepo: true, baseSha: "aaaa1111", dirtyTrackedCount: 0 };
	assert.match(
		buildPreflightSummary(config, { ...facts, handoffAgeMs: 3.5 * 86_400_000 }),
		/HANDOFF\.md: exists \(modified 3 days ago\)/,
	);
	assert.doesNotMatch(buildPreflightSummary(config, { ...facts, handoffAgeMs: null }), /HANDOFF/);

	const first = makeBaseState({ leg: 1 });
	const withPrior = buildLegPrompt(first, { hasHandoff: true, hasDesign: false });
	assert.match(withPrior, /goal above takes priority over any next steps/);
	assert.match(withPrior, /Keep HANDOFF\.md's existing organization/);
	const withoutPrior = buildLegPrompt(first, { hasHandoff: false, hasDesign: false });
	assert.doesNotMatch(withoutPrior, /already existed|existing organization/);
});

test("evaluateTurnBudgets sends one heads-up and repeats context wrap-up without a turn or token cutoff", () => {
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
	assert.doesNotMatch(r.decision.message, /turns remaining|abort|final warning/i);
	assert.equal(r.nextState.legWrapReason, "context");
	s = r.nextState;

	// Keep going past both former cutoffs (12 turns and 60k extra tokens).
	const turn = {
		contextWindow: 300_000,
		nowMs: 150_000,
		turnTokens: 5_000,
		turnCost: 0.01,
		isContinuing: true,
	};
	for (let i = 1; i <= 16; i++) {
		r = evaluateTurnBudgets(s, { ...turn, contextTokens: 162_000 + i * 5_000 });
		assert.equal(r.decision.action, "wrap_context");
		assert.match(r.decision.message, /update HANDOFF\.md/);
		s = r.nextState;
	}

	assert.equal(evaluateTurnBudgets(s, { ...turn, contextTokens: null }).decision.action, "wrap_context");
	r = evaluateTurnBudgets(s, { ...turn, contextTokens: 245_000, isContinuing: false });
	assert.equal(r.decision.action, "none");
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
	assert.match(r.decision.message, new RegExp(`${OUTER_GRACE_TURNS} tool turns remaining`));
	assert.equal(r.nextState.legWrapReason, "budget");

	let s = r.nextState;
	const warnTurn = OUTER_GRACE_TURNS - OUTER_GRACE_FINAL_WARN_REMAINING;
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
		if (i === warnTurn) {
			assert.equal(r.decision.action, "grace_warning");
			assert.equal(r.decision.remainingTurns, OUTER_GRACE_FINAL_WARN_REMAINING);
		} else {
			assert.equal(r.decision.action, i < OUTER_GRACE_TURNS ? "none" : "abort_grace");
		}
	}
});

test("wrap-up and leg prompts adapt HANDOFF.md commit guidance when HANDOFF.md is tracked", () => {
	const trackedWrap = buildWrapUpMessage({
		kind: "context",
		contextTokens: 161_000,
		wrapAtTokens: 160_000,
		commit: true,
		handoffTracked: true,
	});
	assert.match(trackedWrap, /HANDOFF\.md is tracked in git/);
	assert.doesNotMatch(trackedWrap, /never stage untracked HANDOFF\.md/);

	const untrackedWrap = buildWrapUpMessage({
		kind: "context",
		contextTokens: 161_000,
		wrapAtTokens: 160_000,
		commit: true,
		handoffTracked: false,
	});
	assert.match(untrackedWrap, /never stage untracked HANDOFF\.md/);

	const trackedPrompt = buildLegPrompt(makeBaseState({ handoffTracked: true }), {
		hasHandoff: true,
		hasDesign: false,
	});
	assert.match(trackedPrompt, /HANDOFF\.md is tracked in this repo/);
	assert.match(trackedPrompt, /do not run `git push` unless the overall goal explicitly asks for it/);
	assert.doesNotMatch(trackedPrompt, /never run `git push`/);

	const untrackedPrompt = buildLegPrompt(makeBaseState({ handoffTracked: false }), {
		hasHandoff: true,
		hasDesign: false,
	});
	assert.match(untrackedPrompt, /Do NOT stage or commit untracked HANDOFF\.md/);
	assert.match(untrackedPrompt, /do not run `git push` unless the overall goal explicitly asks for it/);
	assert.doesNotMatch(untrackedPrompt, /never run `git push`/);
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

	const unchanged = {
		handoffExists: true,
		handoffNonEmpty: true,
		handoffUpdated: true,
		trackedDirtyFiles: [],
		headSha: s.legStartSha,
		committedFilesSinceLegStart: [],
	};
	// Only a handoff needs a new commit (a final leg may find everything already done)
	assert.equal(evaluateLegChecks(s, "handoff", unchanged).ok, false);
	assert.equal(evaluateLegChecks(s, "done", unchanged).ok, true);
	assert.equal(evaluateLegChecks(s, "exit", unchanged).ok, true);

	// "done" needs a current HANDOFF.md only once an earlier leg has written one
	const stale = { ...unchanged, handoffUpdated: false };
	assert.equal(evaluateLegChecks(s, "done", stale).ok, false);
	assert.equal(evaluateLegChecks(makeBaseState({ leg: 1 }), "done", stale).ok, true);
	assert.equal(evaluateLegChecks(makeBaseState({ leg: 1 }), "exit", stale).ok, false);
});

function makeExtensionHarness(opts: {
	cwd: string;
	confirmResult?: boolean;
	model?: { provider: string; id: string; contextWindow?: number };
	thinkingLevel?: string;
	availableModels?: Array<{ provider: string; id: string; contextWindow?: number }>;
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
	const setModelCalls: Array<{ provider: string; id: string }> = [];
	const setThinkingCalls: string[] = [];
	let currentModel = opts.model ?? { provider: "openrouter", id: "google/gemini-4-neon", contextWindow: 200_000 };
	let currentThinkingLevel = opts.thinkingLevel ?? "high";
	let commandHandler: any;
	let signalTool: any;
	let activeTools = ["read", "bash", "edit", "write"];
	let lastStopReason: string | undefined = "stop";
	let abortCount = 0;
	let idle = true;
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
			if (name === "loopi") commandHandler = spec.handler;
		},
		getActiveTools: () => [...activeTools],
		setActiveTools(next: string[]) {
			activeTools = [...next];
		},
		getThinkingLevel: () => currentThinkingLevel,
		setThinkingLevel(level: string) {
			currentThinkingLevel = level;
			setThinkingCalls.push(level);
		},
		async setModel(model: { provider: string; id: string; contextWindow?: number }) {
			currentModel = model;
			setModelCalls.push({ provider: model.provider, id: model.id });
			return true;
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
		isIdle: () => idle,
		async waitForIdle() {
			idle = true;
		},
		get model() {
			return currentModel;
		},
		modelRegistry: {
			find(provider: string, id: string) {
				const pool = opts.availableModels ?? [currentModel];
				return pool.find((m) => m.provider === provider && m.id === id);
			},
		},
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
		setModelCalls,
		setThinkingCalls,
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
		setIdle(value: boolean) {
			idle = value;
		},
		setStopReason(reason: string) {
			lastStopReason = reason;
		},
		runLoop: (args: string) => commandHandler(args, ctx),
		callSignalTool: (params: any) => signalTool.execute("tc-1", params),
		emitSessionStart: (branch?: any[], event: any = {}) => {
			if (branch) {
				entries.length = 0;
				entries.push(...branch);
			}
			return handlers.get("session_start")?.(event, ctx);
		},
		emitCompact: () => handlers.get("session_compact")?.({ reason: "threshold" }, ctx),
		emitTurnEnd: (event: any) => handlers.get("turn_end")?.(event, ctx),
		emitSettled: (event: any = {}) => handlers.get("agent_settled")?.(event, ctx),
		emitShutdown: () => handlers.get("session_shutdown")?.({}, ctx),
	};
}

test("compaction re-arms context warnings without resetting loop budgets", async (t) => {
	const h = makeExtensionHarness({ cwd: tmpdir() });
	t.after(h.emitShutdown);
	await h.emitSessionStart();
	await h.runLoop("Task --max-cost 2");
	const turn = (tokens: number, cost = 0) => {
		h.ctx.getContextUsage = () => ({ tokens, contextWindow: 200_000 });
		const result = h.emitTurnEnd({
			message: { role: "assistant", usage: { cost: { total: cost } } },
			toolResults: [{}],
		});
		return result.entries.find((entry: any) => entry.customType === "pi-loop-awareness")?.content;
	};

	assert.match(turn(161_000, 1), /Loop wrap-up/);
	assert.match(turn(165_000), /Loop wrap-up/);
	assert.match(h.statuses.get("loop") ?? "", /\[wrap\]/);
	h.emitCompact();
	assert.doesNotMatch(h.statuses.get("loop") ?? "", /\[wrap\]/);
	assert.equal(h.entries.at(-1).data.legWrapReason, null);
	assert.equal(turn(40_000), undefined);
	assert.match(turn(125_000), /Loop context awareness/);
	assert.match(turn(162_000), /Loop wrap-up/);
	assert.equal(h.abortCount, 0);

	assert.match(turn(165_000, 1), /cost budget reached/);
	h.emitCompact();
	assert.match(h.statuses.get("loop") ?? "", /\[wrap\]/);
});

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
		assert.match(h.statuses.get("loop") ?? "", /50k new · \$0\.40\/\$5\.00/);

		// Model settles without updating HANDOFF.md or committing -> dispatches _settle -> retries in-session
		h.emitSettled({ aborted: false });
		assert.equal(h.sentUserMessages.at(-1)?.msg, "/loopi _settle");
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

		// Simulate fresh session 2 starting on a different default model and restoring leg 1's model + thinking level
		const opus = { provider: "claude-bridge", id: "claude-opus-5-5", contextWindow: 200_000 };
		const gemini = { provider: "openrouter", id: "google/gemini-4-neon", contextWindow: 1_000_000 };
		const h2 = makeExtensionHarness({
			cwd: dir,
			model: gemini,
			thinkingLevel: "medium",
			availableModels: [opus, gemini],
			git: { headSha: "cccc2222" },
		});
		// Override setupEntries model/thinking to verify restoration on reason === "new"
		h.setupEntries[0].data.model = { provider: opus.provider, id: opus.id };
		h.setupEntries[0].data.thinkingLevel = "max";
		await h2.emitSessionStart(h.setupEntries, { reason: "new" });
		assert.deepEqual(h2.setModelCalls, [{ provider: opus.provider, id: opus.id }]);
		assert.deepEqual(h2.setThinkingCalls, ["max"]);
		assert.equal(h2.modeEvents.at(-1)?.mode, "loop");
		assert.ok(h2.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.match(h2.statuses.get("loop") ?? "", /^loop 2\/4/);

		// On reload (not "new"), session_start should NOT override the user's current model
		const h3 = makeExtensionHarness({
			cwd: dir,
			model: gemini,
			thinkingLevel: "medium",
			availableModels: [opus, gemini],
			git: { headSha: "cccc2222" },
		});
		await h3.emitSessionStart(h.setupEntries, { reason: "reload" });
		assert.deepEqual(h3.setModelCalls, []);
		assert.deepEqual(h3.setThinkingCalls, []);
		h3.emitShutdown();

		// "done" with leg 1's stale HANDOFF.md -> fix-up first, and "done" is remembered through it
		const toolRes = await h2.callSignalTool({ status: "done", reason: "All phases complete" });
		assert.equal(toolRes.terminate, true);
		h2.emitSettled({ aborted: false });
		await h2.runLoop("_settle");
		assert.match(h2.sentUserMessages.at(-1)?.msg ?? "", /HANDOFF\.md was not updated/);
		writeFileSync(handoffPath, "# Handoff\nAll phases done.\n");
		h2.emitSettled({ aborted: false });
		await h2.runLoop("_settle");
		assert.equal(h2.newSessionCalls, 0);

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

test("Esc abort pauses loop cleanly and /loopi resume + /loopi stop work", async () => {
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

		// Forced stop ends it with no wrap-up
		await h.runLoop("stop --now");
		assert.match(h.notices.at(-1)?.msg ?? "", /without wrap-up[\s\S]*HANDOFF\.md: none/);
		assert.equal(h.modeEvents.at(-1)?.mode, "normal");
		assert.ok(!h.activeTools.includes(LOOP_SIGNAL_TOOL));
		assert.equal(h.statuses.get("loop"), undefined);

		h.emitShutdown();
	} finally {
		rmSync(dir, { recursive: true, force: true });
	}
});

async function withLoop(
	args: string,
	fn: (h: ReturnType<typeof makeExtensionHarness>, writeHandoff: (text: string) => void) => Promise<void>,
): Promise<void> {
	const dir = mkdtempSync(join(tmpdir(), "pi-loop-test-"));
	const h = makeExtensionHarness({ cwd: dir });
	try {
		await h.emitSessionStart();
		await h.runLoop(args);
		await fn(h, (text) => writeFileSync(join(dir, "HANDOFF.md"), text));
	} finally {
		h.emitShutdown();
		rmSync(dir, { recursive: true, force: true });
	}
}

const lastState = (h: ReturnType<typeof makeExtensionHarness>) => h.entries.at(-1).data as LoopState;
const settle = async (h: ReturnType<typeof makeExtensionHarness>) => {
	h.setIdle(true);
	h.emitSettled({ aborted: false });
	await h.runLoop("_settle");
};
const toolTurn = (h: ReturnType<typeof makeExtensionHarness>): string | undefined =>
	h
		.emitTurnEnd({ message: { role: "assistant" }, toolResults: [{}] })
		.entries.find((e: any) => e.customType === "pi-loop-awareness")?.content;

for (const action of ["pause", "stop"] as const) {
	test(`/loopi ${action} wraps up through compaction and never starts another session`, async () => {
		await withLoop("Refactor module", async (h, writeHandoff) => {
			h.setIdle(false);
			await h.runLoop(action);
			assert.equal(h.abortCount, 0);
			assert.equal(lastState(h).status, "running");

			const directive = new RegExp(`asked to ${action} this loop`);
			assert.match(toolTurn(h) ?? "", directive);
			h.emitCompact();
			assert.match(toolTurn(h) ?? "", directive);

			// Unmet checks are sent back to the model instead of exiting
			await settle(h);
			assert.match(h.sentUserMessages.at(-1)?.msg ?? "", new RegExp(`about to ${action}`));
			assert.equal(lastState(h).legRetries, 1);

			writeHandoff("current");
			await settle(h);
			assert.equal(lastState(h).status, action === "pause" ? "paused" : "stopped");
			assert.equal(h.newSessionCalls, 0);
			assert.equal(h.modeEvents.at(-1)?.mode, "normal");
			assert.ok(!h.activeTools.includes(LOOP_SIGNAL_TOOL));
			assert.match(h.notices.at(-1)?.msg ?? "", /no uncommitted tracked changes · HANDOFF\.md: updated/);
		});
	});
}

test("a cleanly paused loop stops at once, and resuming it requires a fresh HANDOFF.md", async () => {
	for (const resume of [false, true]) {
		await withLoop("Refactor module", async (h, writeHandoff) => {
			writeHandoff("before pause");
			await h.runLoop("pause");
			assert.equal(lastState(h).wrappedUp, true);

			// The user's own edits while paused must not be sent to the model to commit
			if (!resume) h.gitState.dirtyFiles = ["mine.ts"];
			if (resume) await h.runLoop("resume");
			const sent = h.sentUserMessages.length;
			await h.runLoop("stop");
			if (resume) {
				assert.equal(lastState(h).status, "running");
				assert.match(h.sentUserMessages.at(-1)?.msg ?? "", /HANDOFF\.md was not updated/);
			} else {
				assert.equal(lastState(h).status, "stopped");
				assert.equal(h.sentUserMessages.length, sent);
				assert.match(h.notices.at(-1)?.msg ?? "", /1 uncommitted tracked/);
			}
		});
	}
});

test("stopping an interrupted loop asks for a wrap-up even with --retries 0, then pauses if it fails", async () => {
	await withLoop("Refactor module --retries 0", async (h) => {
		h.setStopReason("aborted");
		h.emitSettled({ aborted: true });
		assert.equal(lastState(h).wrappedUp, false);
		h.setStopReason("stop");

		await h.runLoop("stop");
		assert.match(h.sentUserMessages.at(-1)?.msg ?? "", /about to stop/);
		await settle(h);
		assert.equal(lastState(h).status, "paused");
		assert.match(h.notices.at(-1)?.msg ?? "", /stop --now to end as is/);
	});
});

test("a model pause signal goes through the same checks and keeps its reason", async () => {
	await withLoop("Refactor module", async (h, writeHandoff) => {
		await h.callSignalTool({ status: "pause", reason: "Need API decision" });
		await settle(h);
		assert.match(h.sentUserMessages.at(-1)?.msg ?? "", /about to pause/);
		writeHandoff("waiting on decision");
		await settle(h);
		assert.equal(lastState(h).status, "paused");
		assert.match(h.notices.at(-1)?.msg ?? "", /Need API decision/);
	});
});

test("exit commands issued during the settle checks still win", async () => {
	for (const args of ["stop", "stop --now"]) {
		await withLoop("Refactor module", async (h, writeHandoff) => {
			writeHandoff("current");
			h.gitState.headSha = "bbbb1111";
			h.emitSettled({ aborted: false });
			const settling = h.runLoop("_settle");
			await h.runLoop(args);
			await settling;
			assert.equal(h.newSessionCalls, 0);
			assert.equal(lastState(h).status, "stopped");
		});
	}
});

test("/loopi stop --now aborts a running loop but not the user's own chat while paused", async () => {
	await withLoop("Refactor module", async (h, writeHandoff) => {
		h.setIdle(false);
		await h.runLoop("stop --now");
		assert.equal(h.abortCount, 1);
		assert.equal(lastState(h).status, "stopped");

		h.setIdle(true);
		writeHandoff("current");
		await h.runLoop("Another task");
		writeHandoff("current, updated");
		await h.runLoop("pause");
		h.setIdle(false);
		await h.runLoop("stop --now");
		assert.equal(h.abortCount, 1);
		assert.equal(lastState(h).status, "stopped");
	});
});

test("a loop refuses to start on uncommitted tracked changes unless --no-commit", async () => {
	const h = makeExtensionHarness({ cwd: tmpdir(), git: { dirtyFiles: ["mine.ts"] } });
	await h.emitSessionStart();
	await h.runLoop("Refactor module");
	assert.equal(h.entries.length, 0);
	assert.equal(h.sentUserMessages.length, 0);
	assert.match(h.notices.at(-1)?.msg ?? "", /not started: uncommitted changes in mine\.ts/);

	await h.runLoop("Refactor module --no-commit");
	assert.equal(h.sentUserMessages.length, 1);
	h.emitShutdown();
});
