/**
 * Pure core logic for the context-aware session relay loop extension.
 *
 * Kept free of runtime `@earendil-works/pi-*` imports (`import type` only) so it
 * can be unit-tested directly under `node --test`.
 */

import type { SessionEntry } from "@earendil-works/pi-coding-agent";

export const LOOP_ENTRY_TYPE = "pi-loop-state";
export const LOOP_SIGNAL_TOOL = "loop_signal";

export const DEFAULT_MAX_LEGS = 10;
export const DEFAULT_MAX_TIME_MS = 90 * 60 * 1000;
export const DEFAULT_WRAP_AT: WrapAtSpec = { kind: "tokens", value: 160_000 };
export const DEFAULT_RETRIES = 2;

export const HEADS_UP_RATIO = 0.75;
export const OUTER_GRACE_TURNS = 6;
export const OUTER_GRACE_FINAL_WARN_REMAINING = 2;

export type WrapAtSpec =
	| { kind: "tokens"; value: number }
	| { kind: "percent"; value: number };

export interface LoopConfig {
	goal: string;
	maxLegs: number;
	maxTimeMs: number | null;
	maxTokens: number | null;
	maxCost: number | null;
	wrapAt: WrapAtSpec;
	retries: number;
	commit: boolean;
}

export type LoopStatus = "running" | "paused" | "completed" | "stopped";

/** Graceful exit requested by the user or by the model's pause signal: wrap up, pass the checks, then exit. */
export type ExitRequest = "pause" | "stop";

export interface LoopSignal {
	status: "done" | "pause";
	reason?: string;
}

export interface LoopModelRef {
	provider: string;
	id: string;
}

export interface LoopState {
	id: string;
	status: LoopStatus;
	config: LoopConfig;
	leg: number;
	startedAtMs: number;
	/** When the clock stopped: set while paused and after the loop ends. */
	pausedAtMs?: number;
	pausedDurationMs: number;
	totalTokens: number;
	totalCost: number;
	baseSha: string | null;
	inGitRepo: boolean;
	handoffTracked: boolean;
	legStartSha: string | null;
	handoffPrevMtimeMs: number | null;
	handoffPrevContent: string | null;
	legRetries: number;
	headsUpSent: boolean;
	wrapUpSent: boolean;
	wrapGraceTurns: number;
	legWrapReason: "context" | "budget" | null;
	budgetHitReason?: string;
	exitRequest?: ExitRequest;
	/** Model-supplied reason for the exit, when it came from `loop_signal`. */
	exitReason?: string;
	/** The model has been told about `exitRequest`, so a failed check now costs a retry. */
	exitNotified?: boolean;
	/** Paused after passing the exit checks (as opposed to interrupted mid-work). */
	wrappedUp?: boolean;
	pauseReason?: string;
	lastCountedMessageEntryId?: string;
	model?: LoopModelRef;
	thinkingLevel?: string;
}

export type ParsedLoopCommand =
	| { kind: "help" }
	| { kind: "status" }
	| { kind: "pause" }
	| { kind: "stop"; now: boolean }
	| { kind: "resume"; note: string }
	| { kind: "settle" }
	| { kind: "start"; config: LoopConfig }
	| { kind: "error"; message: string };

export function tokenizeArgs(input: string): string[] {
	const tokens: string[] = [];
	let current = "";
	let quote: "'" | '"' | null = null;
	let escaped = false;
	let hasToken = false;

	for (let i = 0; i < input.length; i++) {
		const ch = input[i];
		if (escaped) {
			current += ch;
			escaped = false;
			hasToken = true;
			continue;
		}
		if (ch === "\\" && quote !== "'") {
			escaped = true;
			hasToken = true;
			continue;
		}
		if (quote) {
			if (ch === quote) {
				quote = null;
			} else {
				current += ch;
			}
			continue;
		}
		if (ch === "'" || ch === '"') {
			quote = ch;
			hasToken = true;
			continue;
		}
		if (/\s/.test(ch)) {
			if (hasToken) {
				tokens.push(current);
				current = "";
				hasToken = false;
			}
			continue;
		}
		current += ch;
		hasToken = true;
	}

	if (escaped) {
		current += "\\";
		hasToken = true;
	}
	if (hasToken) {
		tokens.push(current);
	}
	return tokens;
}

export function parseDurationMs(raw: string): number | null {
	const trimmed = raw.trim().toLowerCase();
	if (!trimmed) return null;
	if (trimmed === "0" || trimmed === "none" || trimmed === "off") return 0;

	const partRegex = /(\d+(?:\.\d+)?)(ms|s|m|h)/g;
	let totalMs = 0;
	let consumed = 0;
	let match: RegExpExecArray | null;
	while ((match = partRegex.exec(trimmed)) !== null) {
		if (match.index !== consumed) return null;
		consumed = partRegex.lastIndex;
		const num = Number(match[1]);
		if (!Number.isFinite(num) || num < 0) return null;
		const unit = match[2];
		if (unit === "ms") totalMs += num;
		else if (unit === "s") totalMs += num * 1000;
		else if (unit === "m") totalMs += num * 60 * 1000;
		else if (unit === "h") totalMs += num * 60 * 60 * 1000;
	}
	if (consumed !== trimmed.length || totalMs <= 0) return null;
	return Math.round(totalMs);
}

export function parseTokenCount(raw: string): number | null {
	const cleaned = raw.trim().replace(/[,_]/g, "");
	const match = /^(\d+(?:\.\d+)?)([kKmM])?$/.exec(cleaned);
	if (!match) return null;
	const value = Number(match[1]);
	if (!Number.isFinite(value) || value <= 0) return null;
	const suffix = match[2]?.toLowerCase();
	const mult = suffix === "m" ? 1_000_000 : suffix === "k" ? 1_000 : 1;
	return Math.round(value * mult);
}

export function parseWrapAt(raw: string): WrapAtSpec | null {
	const trimmed = raw.trim();
	if (trimmed.endsWith("%")) {
		const pct = Number(trimmed.slice(0, -1));
		if (!Number.isFinite(pct) || pct <= 0 || pct >= 100) return null;
		return { kind: "percent", value: pct };
	}
	const tokens = parseTokenCount(trimmed);
	if (tokens === null) return null;
	return { kind: "tokens", value: tokens };
}

export function parseCostUsd(raw: string): number | null {
	const cleaned = raw.trim().replace(/^\$/, "");
	if (!/^\d+(?:\.\d+)?$/.test(cleaned)) return null;
	const value = Number(cleaned);
	if (!Number.isFinite(value) || value <= 0) return null;
	return value;
}

export function parseLoopArgs(raw: string): ParsedLoopCommand {
	const trimmed = raw.trim();
	if (!trimmed) return { kind: "help" };

	const tokens = tokenizeArgs(trimmed);
	if (tokens.length === 0) return { kind: "help" };

	const first = tokens[0].toLowerCase();
	if (first === "help" || first === "--help" || first === "-h") return { kind: "help" };
	if (first === "status" && tokens.length === 1) return { kind: "status" };
	if (first === "pause" && tokens.length === 1) return { kind: "pause" };
	if (first === "stop" && tokens.length === 1) return { kind: "stop", now: false };
	if (first === "stop" && tokens.length === 2 && tokens[1] === "--now") return { kind: "stop", now: true };
	if (first === "_settle" && tokens.length === 1) return { kind: "settle" };
	if (first === "resume") {
		return { kind: "resume", note: tokens.slice(1).join(" ").trim() };
	}

	let maxLegs = DEFAULT_MAX_LEGS;
	let maxTimeMs: number | null = DEFAULT_MAX_TIME_MS;
	let maxTokens: number | null = null;
	let maxCost: number | null = null;
	let wrapAt: WrapAtSpec = DEFAULT_WRAP_AT;
	let retries = DEFAULT_RETRIES;
	let commit = true;
	const goalParts: string[] = [];

	let afterDoubleDash = false;
	for (let i = 0; i < tokens.length; i++) {
		const token = tokens[i];
		if (afterDoubleDash) {
			goalParts.push(token);
			continue;
		}
		if (token === "--") {
			afterDoubleDash = true;
			continue;
		}
		if (!token.startsWith("--")) {
			goalParts.push(token);
			continue;
		}

		const eqIdx = token.indexOf("=");
		const flag = eqIdx >= 0 ? token.slice(0, eqIdx) : token;
		const inlineVal = eqIdx >= 0 ? token.slice(eqIdx + 1) : undefined;

		const takeValue = (): string | null => {
			if (inlineVal !== undefined) return inlineVal;
			if (i + 1 >= tokens.length) return null;
			i += 1;
			return tokens[i];
		};

		switch (flag) {
			case "--no-commit":
				commit = false;
				break;
			case "--commit":
				commit = true;
				break;
			case "--max":
			case "--max-legs": {
				const v = takeValue();
				if (v === null || !/^\d+$/.test(v) || Number(v) < 1) {
					return { kind: "error", message: `Invalid ${flag} value "${v ?? ""}" (expected positive integer)` };
				}
				maxLegs = Number(v);
				break;
			}
			case "--max-time": {
				const v = takeValue();
				const parsed = v === null ? null : parseDurationMs(v);
				if (parsed === null) {
					return {
						kind: "error",
						message: `Invalid --max-time value "${v ?? ""}" (use e.g. 90m, 1.5h, 2h30m, or none)`,
					};
				}
				maxTimeMs = parsed === 0 ? null : parsed;
				break;
			}
			case "--max-tokens": {
				const v = takeValue();
				const parsed = v === null ? null : parseTokenCount(v);
				if (parsed === null) {
					return {
						kind: "error",
						message: `Invalid --max-tokens value "${v ?? ""}" (use e.g. 500k, 1.5M)`,
					};
				}
				maxTokens = parsed;
				break;
			}
			case "--max-cost": {
				const v = takeValue();
				const parsed = v === null ? null : parseCostUsd(v);
				if (parsed === null) {
					return {
						kind: "error",
						message: `Invalid --max-cost value "${v ?? ""}" (use e.g. 5 or $2.50)`,
					};
				}
				maxCost = parsed;
				break;
			}
			case "--wrap-at": {
				const v = takeValue();
				const parsed = v === null ? null : parseWrapAt(v);
				if (parsed === null) {
					return {
						kind: "error",
						message: `Invalid --wrap-at value "${v ?? ""}" (use e.g. 160k or 75%)`,
					};
				}
				wrapAt = parsed;
				break;
			}
			case "--retries": {
				const v = takeValue();
				if (v === null || !/^\d+$/.test(v)) {
					return { kind: "error", message: `Invalid --retries value "${v ?? ""}" (expected integer >= 0)` };
				}
				retries = Number(v);
				break;
			}
			default:
				return { kind: "error", message: `Unknown flag: ${flag}` };
		}
	}

	const goal = goalParts.join(" ").trim();
	if (!goal) {
		return { kind: "error", message: "Missing loop goal. Usage: /loopi <goal> [flags]" };
	}

	return {
		kind: "start",
		config: {
			goal,
			maxLegs,
			maxTimeMs,
			maxTokens,
			maxCost,
			wrapAt,
			retries,
			commit,
		},
	};
}

export function formatTokens(count: number): string {
	const safe = Math.max(0, Math.round(count));
	if (safe < 1_000) return safe.toString();
	if (safe < 10_000) return `${(safe / 1_000).toFixed(1)}k`;
	if (safe < 1_000_000) return `${Math.round(safe / 1_000)}k`;
	if (safe < 10_000_000) return `${(safe / 1_000_000).toFixed(1)}M`;
	return `${Math.round(safe / 1_000_000)}M`;
}

export function formatCost(usd: number): string {
	return `$${Math.max(0, usd).toFixed(2)}`;
}

/** ` ($1.82)`, or empty when nothing was billed (e.g. providers that report no pricing). */
export function formatCostSuffix(usd: number): string {
	return usd > 0 ? ` (${formatCost(usd)})` : "";
}

export function formatDuration(ms: number): string {
	const totalSec = Math.max(0, Math.floor(ms / 1000));
	if (totalSec < 60) return `${totalSec}s`;
	const totalMin = Math.floor(totalSec / 60);
	if (totalMin < 60) return `${totalMin}m`;
	const hours = Math.floor(totalMin / 60);
	const mins = totalMin % 60;
	return mins === 0 ? `${hours}h` : `${hours}h${String(mins).padStart(2, "0")}m`;
}

export function formatWrapAt(spec: WrapAtSpec): string {
	return spec.kind === "percent" ? `${spec.value}%` : formatTokens(spec.value);
}

export function getElapsedMs(state: LoopState, nowMs: number): number {
	const end = state.status !== "running" && state.pausedAtMs != null ? state.pausedAtMs : nowMs;
	return Math.max(0, end - state.startedAtMs - state.pausedDurationMs);
}

export function formatLoopStatus(state: LoopState, nowMs: number): string {
	const legPart = `${state.leg}/${state.config.maxLegs}`;
	let prefix: string;
	if (state.status === "paused") {
		prefix = `loop paused ${legPart}`;
	} else if (state.exitRequest) {
		prefix = `loop ${legPart} [${state.exitRequest === "pause" ? "pausing" : "stopping"}]`;
	} else if (state.wrapUpSent || state.legWrapReason) {
		prefix = `loop ${legPart} [wrap]`;
	} else {
		prefix = `loop ${legPart}`;
	}

	const elapsed = getElapsedMs(state, nowMs);
	const timeSeg =
		state.config.maxTimeMs != null
			? `${formatDuration(elapsed)}/${formatDuration(state.config.maxTimeMs)}`
			: formatDuration(elapsed);

	const tokensSeg =
		state.config.maxTokens != null
			? `${formatTokens(state.totalTokens)}/${formatTokens(state.config.maxTokens)} new`
			: `${formatTokens(state.totalTokens)} new`;

	const spendSeg =
		state.config.maxCost != null
			? `${tokensSeg} · ${formatCost(state.totalCost)}/${formatCost(state.config.maxCost)}`
			: `${tokensSeg}${formatCostSuffix(state.totalCost)}`;

	return `${prefix} · ${timeSeg} · ${spendSeg}`;
}

export function resolveWrapAtTokens(spec: WrapAtSpec, contextWindow: number): number {
	if (spec.kind === "tokens") return spec.value;
	if (!Number.isFinite(contextWindow) || contextWindow <= 0) return DEFAULT_WRAP_AT.value;
	return Math.round((contextWindow * spec.value) / 100);
}

export interface AssistantUsageDelta {
	tokens: number;
	cost: number;
}

/**
 * Per-turn spend. `tokens` counts new tokens only (input + output + cache writes): every tool turn
 * re-reads the whole conversation from cache, so summing `totalTokens` across turns would count the
 * same context once per request. Falls back to `totalTokens` when there is no breakdown.
 */
export function extractMessageUsage(message: unknown): AssistantUsageDelta {
	const msg = message as {
		role?: unknown;
		usage?: {
			totalTokens?: unknown;
			input?: unknown;
			output?: unknown;
			cacheRead?: unknown;
			cacheWrite?: unknown;
			cost?: { total?: unknown };
		};
	} | null;
	if (!msg || msg.role !== "assistant" || !msg.usage) {
		return { tokens: 0, cost: 0 };
	}
	const u = msg.usage;
	const num = (v: unknown) => (typeof v === "number" && Number.isFinite(v) && v > 0 ? v : 0);
	const fresh = num(u.input) + num(u.output) + num(u.cacheWrite);
	const hasBreakdown = fresh > 0 || num(u.cacheRead) > 0;
	const tokens = hasBreakdown ? fresh : num(u.totalTokens);
	const cost = num(u.cost?.total);
	return { tokens, cost };
}

export type TurnBudgetAction =
	| { action: "none" }
	| { action: "heads_up"; message: string }
	| { action: "wrap_context"; message: string }
	| { action: "wrap_budget"; message: string; reason: string }
	| { action: "wrap_exit"; message: string }
	| { action: "grace_warning"; message: string; remainingTurns: number }
	| { action: "abort_grace"; reason: string };

export interface TurnBudgetInput {
	contextTokens: number | null;
	contextWindow: number;
	nowMs: number;
	turnTokens: number;
	turnCost: number;
	messageEntryId?: string;
	isContinuing: boolean;
}

export function evaluateTurnBudgets(
	state: LoopState,
	input: TurnBudgetInput,
): { nextState: LoopState; decision: TurnBudgetAction } {
	const next: LoopState = { ...state };
	const shouldCount =
		input.messageEntryId == null || input.messageEntryId !== state.lastCountedMessageEntryId;

	if (shouldCount) {
		next.totalTokens += Math.max(0, input.turnTokens);
		next.totalCost += Math.max(0, input.turnCost);
		if (input.messageEntryId != null) {
			next.lastCountedMessageEntryId = input.messageEntryId;
		}
	}

	const canCommit = next.config.commit && next.inGitRepo;

	// 1. Check outer hard loop budgets (time / total tokens / total cost)
	const elapsed = getElapsedMs(next, input.nowMs);
	let outerReason: string | null = null;
	if (next.config.maxTimeMs != null && elapsed >= next.config.maxTimeMs) {
		outerReason = `time budget reached (${formatDuration(elapsed)} / ${formatDuration(next.config.maxTimeMs)})`;
	} else if (next.config.maxTokens != null && next.totalTokens >= next.config.maxTokens) {
		outerReason = `token budget reached (${formatTokens(next.totalTokens)} / ${formatTokens(next.config.maxTokens)})`;
	} else if (next.config.maxCost != null && next.totalCost >= next.config.maxCost) {
		outerReason = `cost budget reached (${formatCost(next.totalCost)} / ${formatCost(next.config.maxCost)})`;
	}

	if (next.legWrapReason === "budget") {
		next.wrapGraceTurns += 1;
		if (input.isContinuing && next.wrapGraceTurns >= OUTER_GRACE_TURNS) {
			return {
				nextState: next,
				decision: {
					action: "abort_grace",
					reason: `Exceeded wrap-up grace window after ${next.budgetHitReason ?? "outer budget limit"}`,
				},
			};
		}
		const remaining = OUTER_GRACE_TURNS - next.wrapGraceTurns;
		if (input.isContinuing && remaining === OUTER_GRACE_FINAL_WARN_REMAINING) {
			return {
				nextState: next,
				decision: {
					action: "grace_warning",
					remainingTurns: remaining,
					message: buildGraceWarningMessage(remaining, canCommit),
				},
			};
		}
		return { nextState: next, decision: { action: "none" } };
	}

	if (outerReason !== null) {
		next.wrapUpSent = true;
		next.headsUpSent = true;
		next.legWrapReason = "budget";
		next.budgetHitReason = outerReason;
		next.wrapGraceTurns = 0;
		if (input.isContinuing) {
			return {
				nextState: next,
				decision: {
					action: "wrap_budget",
					reason: outerReason,
					message: buildWrapUpMessage({
						kind: "budget",
						reason: outerReason,
						commit: canCommit,
						handoffTracked: next.handoffTracked,
					}),
				},
			};
		}
		return { nextState: next, decision: { action: "none" } };
	}

	// 2. Requested pause/stop: repeat until the model settles, so the request survives compaction.
	if (next.exitRequest) {
		if (!input.isContinuing) return { nextState: next, decision: { action: "none" } };
		next.exitNotified = true;
		return {
			nextState: next,
			decision: {
				action: "wrap_exit",
				message: buildWrapUpMessage({
					kind: "exit",
					action: next.exitRequest,
					commit: canCommit,
					handoffTracked: next.handoffTracked,
				}),
			},
		};
	}

	// 3. Check per-leg context awareness (--wrap-at)
	const wrapAtTokens = resolveWrapAtTokens(next.config.wrapAt, input.contextWindow);

	// Once triggered, keep reminding on continuing turns until session_compact resets the flags.
	const reachedTarget = wrapAtTokens > 0 && input.contextTokens != null && input.contextTokens >= wrapAtTokens;
	if (next.legWrapReason === "context" || reachedTarget) {
		next.wrapUpSent = true;
		next.headsUpSent = true;
		next.legWrapReason = "context";
		if (!input.isContinuing) return { nextState: next, decision: { action: "none" } };
		return {
			nextState: next,
			decision: {
				action: "wrap_context",
				message: buildWrapUpMessage({
					kind: "context",
					contextTokens: input.contextTokens,
					wrapAtTokens,
					commit: canCommit,
					handoffTracked: next.handoffTracked,
				}),
			},
		};
	}

	if (input.contextTokens != null && wrapAtTokens > 0) {
		const headsUpThreshold = Math.floor(wrapAtTokens * HEADS_UP_RATIO);
		if (!next.headsUpSent && input.contextTokens >= headsUpThreshold) {
			next.headsUpSent = true;
			if (input.isContinuing) {
				return {
					nextState: next,
					decision: {
						action: "heads_up",
						message: buildHeadsUpMessage(input.contextTokens, wrapAtTokens, canCommit),
					},
				};
			}
		}
	}

	return { nextState: next, decision: { action: "none" } };
}

export function buildHeadsUpMessage(contextTokens: number, wrapAtTokens: number, commit: boolean): string {
	const commitClause = commit ? ", commit cleanly," : "";
	return `[Loop context awareness] Context is at ${formatTokens(contextTokens)} / ${formatTokens(wrapAtTokens)} target (~${Math.round((contextTokens / wrapAtTokens) * 100)}%). Avoid starting a large new subtask—if you reach a natural stopping point, verify your work, update HANDOFF.md${commitClause} and stop so the next fresh session can pick up cleanly.`;
}

export function buildWrapUpMessage(
	opts:
		| {
				kind: "context";
				contextTokens: number | null;
				wrapAtTokens: number;
				commit: boolean;
				handoffTracked?: boolean;
		  }
		| {
				kind: "budget";
				reason: string;
				commit: boolean;
				handoffTracked?: boolean;
		  }
		| {
				kind: "exit";
				action: ExitRequest;
				commit: boolean;
				handoffTracked?: boolean;
		  },
): string {
	let header: string;
	if (opts.kind === "context") {
		const usage = opts.contextTokens == null ? "" : ` (currently ${formatTokens(opts.contextTokens)})`;
		header = `[Loop wrap-up] Context reached the ${formatTokens(opts.wrapAtTokens)} target${usage}. Wrap up now before auto-compaction.`;
	} else if (opts.kind === "exit") {
		header = `[Loop wrap-up] The user asked to ${opts.action} this loop. Bring your current work to a clean state now; no further session will start.`;
	} else {
		header = `[Loop wrap-up] Loop ${opts.reason} — this is the final wrap-up for this run. You have ${OUTER_GRACE_TURNS} tool turns remaining before hard-abort—batch commands where possible.`;
	}
	const commitLine = opts.commit
		? opts.handoffTracked
			? "Create a clean local git commit for your completed work (HANDOFF.md is tracked in git, so include its update; never stage untracked plan files)."
			: "Create a clean local git commit for your completed work (never stage untracked HANDOFF.md or untracked plan files)."
		: "Leave the working tree in a clean, understandable state.";
	return `${header} Do not start any new subtasks. Finish your current atomic change cleanly, run relevant verification, update HANDOFF.md (what is done, commits, any failing checks, and what remains) and any plan checkboxes on disk. ${commitLine} Then stop.`;
}

export function buildGraceWarningMessage(remainingTurns: number, commit: boolean): string {
	const turnLabel = remainingTurns === 1 ? "turn" : "turns";
	const commitClause = commit ? ", commit cleanly," : "";
	return `[Loop wrap-up — final warning] Only ${remainingTurns} tool ${turnLabel} remaining before this session is hard-aborted and the loop pauses. Immediately finish updating HANDOFF.md${commitClause} and stop.`;
}

export function buildLegPrompt(state: LoopState, opts: { hasHandoff: boolean; hasDesign: boolean }): string {
	const lines: string[] = [];
	const canCommit = state.config.commit && state.inGitRepo;

	lines.push(`[Loop session ${state.leg}/${state.config.maxLegs}]`);
	lines.push(`Overall goal: ${state.config.goal}`);
	if (state.baseSha) {
		lines.push(`Loop starting git SHA (include in HANDOFF.md for rollback reference): ${state.baseSha}`);
	}
	lines.push("");

	if (state.leg === 1) {
		if (opts.hasHandoff) {
			lines.push(
				"HANDOFF.md already existed before this loop. Read it first for background, but the overall goal above takes priority over any next steps it lists.",
			);
		}
		lines.push(
			"Take on one reasonable, well-scoped unit of work toward the overall goal (for example, one phase if working from a plan) that fits comfortably within a single session.",
		);
	} else {
		lines.push(
			"Read HANDOFF.md first—it contains the full context, commit log, and next steps from the previous session. Take on the next reasonable unit of work toward the overall goal.",
		);
	}

	if (opts.hasDesign) {
		lines.push("Before wrapping up, check your work for alignment against DESIGN.md.");
	}

	lines.push("");
	lines.push("Before ending this session:");
	lines.push("1. Run relevant verification/tests described in the plan or repo conventions.");
	lines.push(
		`2. Update any plan/checklist files on disk and write/update HANDOFF.md so a fresh agent could continue without this conversation: what is done, commits${state.baseSha ? " (and the starting SHA above)" : ""}, key decisions/gotchas, and what is next. Use whatever format fits.`,
	);
	if (opts.hasHandoff) {
		lines.push(
			"   Keep HANDOFF.md's existing organization, still-relevant context, and unrelated content; correct whatever your work made stale, including finished work still listed as next.",
		);
	}
	if (canCommit) {
		lines.push(
			state.handoffTracked
				? "3. Create at least one clean local git commit for your completed work (HANDOFF.md is tracked in this repo, so commit its update too; do NOT stage untracked plan files, and do not run `git push` unless the overall goal explicitly asks for it)."
				: "3. Create at least one clean local git commit for your completed work. Do NOT stage or commit untracked HANDOFF.md or untracked plan files, and do not run `git push` unless the overall goal explicitly asks for it.",
		);
	}
	lines.push(
		`${canCommit ? "4" : "3"}. Signaling: call \`${LOOP_SIGNAL_TOOL}({ status: "done" })\` only when the entire overall goal is complete, or \`${LOOP_SIGNAL_TOOL}({ status: "pause", reason })\` if you hit a [pause]/[review] gate or need a human decision. Otherwise simply stop after wrapping up and a fresh session will automatically continue.`,
	);

	return lines.join("\n");
}

export function buildRetryFeedbackPrompt(issues: readonly string[], exitRequest?: ExitRequest): string {
	const bullets = issues.map((issue) => `- ${issue}`).join("\n");
	const lead = exitRequest
		? `This loop is about to ${exitRequest}. Do not start new work. First resolve:`
		: "Before ending this session, please resolve:";
	return `[Loop post-session check] ${lead}\n${bullets}\n\nFix these directly and stop when ready.`;
}

function formatAge(ms: number): string {
	const days = Math.floor(ms / 86_400_000);
	if (days < 1) return formatDuration(ms);
	return days === 1 ? "1 day" : `${days} days`;
}

/** Final facts for exit notifications. Only reports what the harness itself can observe. */
export function formatExitSummary(
	state: LoopState,
	nowMs: number,
	facts: Pick<LegCheckFacts, "handoffExists" | "handoffUpdated" | "trackedDirtyFiles">,
): string {
	const dirty = facts.trackedDirtyFiles.length;
	const workspace: string[] = [];
	if (state.inGitRepo) {
		workspace.push(`Git: ${dirty === 0 ? "no uncommitted tracked changes" : `${dirty} uncommitted tracked file(s)`}`);
	}
	const handoff = !facts.handoffExists ? "none" : facts.handoffUpdated ? "updated this session" : "not updated this session";
	workspace.push(`HANDOFF.md: ${handoff}`);
	return [
		`${state.leg}/${state.config.maxLegs} sessions · ${formatDuration(getElapsedMs(state, nowMs))} · ${formatTokens(state.totalTokens)} new tokens${formatCostSuffix(state.totalCost)}`,
		workspace.join(" · "),
	].join("\n");
}

export function buildResumePrompt(state: LoopState, note: string): string {
	const base = `[Loop resumed — session ${state.leg}/${state.config.maxLegs}] Continue working on the current session's unit of work toward: ${state.config.goal}`;
	return note ? `${base}\n\nAdditional guidance: ${note}` : base;
}

export function buildPreflightSummary(
	config: LoopConfig,
	opts: {
		inGitRepo: boolean;
		baseSha: string | null;
		dirtyTrackedCount: number;
		modelUnpriced?: boolean;
		/** Age of a non-empty HANDOFF.md that predates the loop. */
		handoffAgeMs?: number | null;
	},
): string {
	const lines: string[] = [
		`Goal: ${config.goal}`,
		`Caps: max ${config.maxLegs} sessions · time ${config.maxTimeMs != null ? formatDuration(config.maxTimeMs) : "unlimited"} · wrap-at ${formatWrapAt(config.wrapAt)}`,
	];
	const spendCaps: string[] = [];
	if (config.maxTokens != null) spendCaps.push(`new tokens ${formatTokens(config.maxTokens)}`);
	if (config.maxCost != null) spendCaps.push(`cost ${formatCost(config.maxCost)}`);
	if (spendCaps.length > 0) {
		lines.push(`Spend caps: ${spendCaps.join(" · ")}`);
	}
	if (config.maxCost != null && opts.modelUnpriced) {
		lines.push("Warning: current model has no pricing, so --max-cost will never trigger (use --max-tokens).");
	}
	if (!opts.inGitRepo) {
		lines.push("Git: not a git repo (commit checks disabled)");
	} else {
		const sha = opts.baseSha ? opts.baseSha.slice(0, 8) : "unborn";
		const commitNote = config.commit ? "commit required per session" : "commits disabled (--no-commit)";
		lines.push(`Git: base ${sha} · ${commitNote}`);
		if (opts.dirtyTrackedCount > 0) {
			lines.push(`Warning: ${opts.dirtyTrackedCount} tracked file(s) currently have uncommitted changes.`);
		}
	}
	if (opts.handoffAgeMs != null) {
		lines.push(`HANDOFF.md: exists (modified ${formatAge(opts.handoffAgeMs)} ago), will be read and updated`);
	}
	return lines.join("\n");
}

export interface LegCheckFacts {
	handoffExists: boolean;
	handoffNonEmpty: boolean;
	handoffUpdated: boolean;
	trackedDirtyFiles: readonly string[];
	headSha: string | null;
	committedFilesSinceLegStart: readonly string[];
}

export function evaluateLegChecks(
	state: LoopState,
	mode: "handoff" | "done" | "exit",
	facts: LegCheckFacts,
): { ok: boolean; issues: string[] } {
	const issues: string[] = [];

	// A loop finished in its first session has no baton to keep current; later ones do.
	if (mode !== "done" || state.leg > 1) {
		if (!facts.handoffExists || !facts.handoffNonEmpty) {
			issues.push("HANDOFF.md is missing or empty — write HANDOFF.md with context and next steps.");
		} else if (!facts.handoffUpdated) {
			issues.push("HANDOFF.md was not updated during this session — update it with completed work and next steps.");
		}
	}

	if (state.config.commit && state.inGitRepo) {
		if (facts.trackedDirtyFiles.length > 0) {
			const preview = facts.trackedDirtyFiles.slice(0, 5).join(", ");
			const extra = facts.trackedDirtyFiles.length > 5 ? ` (+${facts.trackedDirtyFiles.length - 5} more)` : "";
			issues.push(`Tracked working tree has uncommitted changes (${preview}${extra}) — commit them cleanly.`);
		}
		if (!state.handoffTracked && facts.committedFilesSinceLegStart.includes("HANDOFF.md")) {
			issues.push(
				"HANDOFF.md was untracked before the loop started but was committed — remove it from git history/index while keeping HANDOFF.md on disk.",
			);
		}
		if (mode === "handoff" && state.legStartSha && facts.headSha === state.legStartSha) {
			issues.push(
				`No new git commit was created during this session — commit your completed work, or call ${LOOP_SIGNAL_TOOL}({ status: "done" }) if the overall goal is already complete.`,
			);
		}
	}

	return { ok: issues.length === 0, issues };
}

export function restoreLoopStateFromBranch(branch: readonly SessionEntry[]): LoopState | null {
	for (let i = branch.length - 1; i >= 0; i--) {
		const entry = branch[i];
		if (entry.type === "custom" && entry.customType === LOOP_ENTRY_TYPE && entry.data) {
			const data = entry.data as Partial<LoopState>;
			if (typeof data.id === "string" && typeof data.status === "string" && data.config) {
				return data as LoopState;
			}
		}
	}
	return null;
}

export function buildLoopHelpText(): string {
	return [
		"Usage:",
		"  /loopi <goal> [flags]",
		"  /loopi status",
		"  /loopi pause          Wrap up cleanly, then pause (Esc interrupts immediately)",
		"  /loopi resume [note]  Continue a paused loop",
		"  /loopi stop           Wrap up cleanly, then end the loop",
		"  /loopi stop --now     Abort and end the loop without wrapping up",
		"",
		"Flags:",
		`  --max <N>          Max sessions/legs (default: ${DEFAULT_MAX_LEGS})`,
		"  --max-time <dur>   Max wall-clock budget, e.g. 90m, 2h, none (default: 90m)",
		"  --max-tokens <N>   Max new tokens (excl. cache reads) across loop, e.g. 500k, 1.5M",
		"  --max-cost <USD>   Max cumulative cost across loop, e.g. 5, $2.50",
		"  --wrap-at <N|%>    Per-session wrap-up threshold (default: 160k)",
		`  --retries <N>      In-session retries on post-leg check miss (default: ${DEFAULT_RETRIES})`,
		"  --no-commit        Skip git commit requirement per session",
	].join("\n");
}
