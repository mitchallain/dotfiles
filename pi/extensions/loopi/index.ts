/**
 * Context-aware session relay loop extension (`/loopi`).
 *
 * Automates clean, disk-backed session wrap-up and fresh-session handoffs via
 * `ctx.newSession({ setup, withSession })`, with two-stage context awareness
 * (`--wrap-at`) and outer safety caps (`--max`, `--max-time`, `--max-tokens`, `--max-cost`).
 *
 * Usage:
 *   /loopi <goal> [--max 10] [--max-time 90m] [--max-tokens N] [--max-cost USD] [--wrap-at 160k] [--retries 2] [--no-commit]
 *   /loopi status | pause | resume [note] | stop
 */

import { randomUUID } from "node:crypto";
import { existsSync, readFileSync, statSync } from "node:fs";
import { join } from "node:path";

import type { ExtensionAPI, ExtensionCommandContext, ExtensionContext } from "@earendil-works/pi-coding-agent";
import type { AutocompleteItem } from "@earendil-works/pi-tui";

import { MODE_SET_EVENT } from "../mode.ts";
import {
	buildLegPrompt,
	buildLoopHelpText,
	buildPreflightSummary,
	buildResumePrompt,
	buildRetryFeedbackPrompt,
	evaluateLegChecks,
	evaluateTurnBudgets,
	extractMessageUsage,
	formatCostSuffix,
	formatDuration,
	formatLoopStatus,
	formatTokens,
	formatWrapAt,
	getElapsedMs,
	LOOP_ENTRY_TYPE,
	LOOP_SIGNAL_TOOL,
	type LoopModelRef,
	type LoopSignal,
	type LoopState,
	parseLoopArgs,
	restoreLoopStateFromBranch,
} from "./core.ts";

/** Command name. Must not collide with other extensions (pi-scheduler owns `/loop`); the extension sends itself `/<LOOP_COMMAND> _settle`. */
const LOOP_COMMAND = "loopi";

const STATUS_TICK_MS = 15_000;

interface HandoffSnapshot {
	exists: boolean;
	nonEmpty: boolean;
	mtimeMs: number | null;
	content: string | null;
}

interface GitSnapshot {
	inGitRepo: boolean;
	headSha: string | null;
	trackedDirtyFiles: string[];
	handoffTracked: boolean;
}

function snapshotHandoff(cwd: string): HandoffSnapshot {
	const handoffPath = join(cwd, "HANDOFF.md");
	try {
		const st = statSync(handoffPath);
		if (!st.isFile()) {
			return { exists: false, nonEmpty: false, mtimeMs: null, content: null };
		}
		const content = readFileSync(handoffPath, "utf8");
		return {
			exists: true,
			nonEmpty: content.trim().length > 0,
			mtimeMs: st.mtimeMs,
			content,
		};
	} catch {
		return { exists: false, nonEmpty: false, mtimeMs: null, content: null };
	}
}

function parsePorcelainPaths(stdout: string): string[] {
	return stdout
		.split(/\r?\n/)
		.map((line) => line.trimEnd())
		.filter((line) => line.length >= 4)
		.map((line) => line.slice(3).trim());
}

const LOOP_SIGNAL_SCHEMA = {
	type: "object",
	properties: {
		status: {
			type: "string",
			enum: ["done", "pause"],
			description:
				"Use 'done' only when the entire overall loop goal is complete; use 'pause' when a [pause]/[review] gate or human decision is needed.",
		},
		reason: {
			type: "string",
			description: "Brief summary of completion or reason for pausing.",
		},
	},
	required: ["status"],
	additionalProperties: false,
};

export default function loopExtension(pi: ExtensionAPI): void {
	let state: LoopState | null = null;
	let currentCtx: ExtensionContext | undefined;
	let lastSignal: LoopSignal | null = null;
	let abortedByGraceReason: string | null = null;
	let awaitingSettleCommand = false;
	let statusTimer: ReturnType<typeof setInterval> | null = null;

	function clearTimer(): void {
		if (statusTimer !== null) {
			clearInterval(statusTimer);
			statusTimer = null;
		}
	}

	function ensureTimer(): void {
		if (statusTimer !== null) return;
		statusTimer = setInterval(() => {
			if (state?.status === "running" && currentCtx) {
				updateStatus(currentCtx);
			} else {
				clearTimer();
			}
		}, STATUS_TICK_MS);
		statusTimer.unref?.();
	}

	function updateStatus(ctx: ExtensionContext | undefined): void {
		if (!ctx?.hasUI) return;
		if (!state || (state.status !== "running" && state.status !== "paused")) {
			ctx.ui.setStatus("loop", undefined);
			return;
		}
		const raw = formatLoopStatus(state, Date.now());
		const color = state.status === "paused" || state.wrapUpSent || state.legWrapReason ? "warning" : "accent";
		const styled = ctx.ui.theme?.fg ? ctx.ui.theme.fg(color, raw) : raw;
		ctx.ui.setStatus("loop", styled);
	}

	function setMode(mode: "normal" | "loop"): void {
		pi.events.emit(MODE_SET_EVENT, { mode, source: "loop" });
	}

	function setSignalToolActive(active: boolean): void {
		if (typeof pi.getActiveTools !== "function" || typeof pi.setActiveTools !== "function") return;
		const current = pi.getActiveTools();
		if (active) {
			if (!current.includes(LOOP_SIGNAL_TOOL)) {
				pi.setActiveTools([...current, LOOP_SIGNAL_TOOL]);
			}
		} else if (current.includes(LOOP_SIGNAL_TOOL)) {
			pi.setActiveTools(current.filter((name) => name !== LOOP_SIGNAL_TOOL));
		}
	}

	function persistState(): void {
		if (!state) return;
		pi.appendEntry(LOOP_ENTRY_TYPE, state);
	}

	function activateRuntime(ctx: ExtensionContext): void {
		setMode("loop");
		setSignalToolActive(true);
		updateStatus(ctx);
		ensureTimer();
	}

	function deactivateRuntime(ctx: ExtensionContext): void {
		clearTimer();
		setMode("normal");
		setSignalToolActive(false);
		updateStatus(ctx);
	}

	function pauseLoop(ctx: ExtensionContext, reason: string, notifyLevel: "info" | "warning" = "warning"): void {
		if (!state) return;
		state = {
			...state,
			status: "paused",
			pausedAtMs: Date.now(),
			pauseRequested: false,
			pauseReason: reason,
		};
		persistState();
		deactivateRuntime(ctx);
		ctx.ui.notify(`Loop paused (session ${state.leg}/${state.config.maxLegs}): ${reason}`, notifyLevel);
	}

	async function inspectGit(cwd: string): Promise<GitSnapshot> {
		if (typeof pi.exec !== "function") {
			return { inGitRepo: false, headSha: null, trackedDirtyFiles: [], handoffTracked: false };
		}
		const inside = await pi.exec("git", ["rev-parse", "--is-inside-work-tree"], { cwd });
		if (inside.code !== 0 || inside.stdout.trim() !== "true") {
			return { inGitRepo: false, headSha: null, trackedDirtyFiles: [], handoffTracked: false };
		}
		const [headRes, statusRes, handoffTrackedRes] = await Promise.all([
			pi.exec("git", ["rev-parse", "HEAD"], { cwd }),
			pi.exec("git", ["status", "--porcelain", "--untracked-files=no"], { cwd }),
			pi.exec("git", ["ls-files", "--error-unmatch", "HANDOFF.md"], { cwd }),
		]);
		return {
			inGitRepo: true,
			headSha: headRes.code === 0 ? headRes.stdout.trim() : null,
			trackedDirtyFiles: statusRes.code === 0 ? parsePorcelainPaths(statusRes.stdout) : [],
			handoffTracked: handoffTrackedRes.code === 0,
		};
	}

	async function getCommittedFilesSince(cwd: string, fromSha: string | null, headSha: string | null): Promise<string[]> {
		if (!fromSha || !headSha || fromSha === headSha || typeof pi.exec !== "function") {
			return [];
		}
		const diff = await pi.exec("git", ["diff", "--name-only", `${fromSha}..HEAD`], { cwd });
		if (diff.code !== 0) return [];
		return diff.stdout
			.split(/\r?\n/)
			.map((l) => l.trim())
			.filter(Boolean);
	}

	function getLastAssistantStopReason(ctx: ExtensionContext): string | undefined {
		const branch = ctx.sessionManager.getBranch?.() ?? [];
		for (let i = branch.length - 1; i >= 0; i--) {
			const entry = branch[i];
			if (entry.type === "message" && entry.message.role === "assistant") {
				return (entry.message as { stopReason?: string }).stopReason;
			}
		}
		return undefined;
	}

	// Register loop-only completion/pause tool (inactive outside loops -> 0 token overhead).
	pi.registerTool({
		name: LOOP_SIGNAL_TOOL,
		label: "Loop Signal",
		description:
			"Signal the loop harness that the overall goal is complete ('done') or that human review/input is needed ('pause').",
		promptSnippet: "Signal loop completion ('done') or request a human pause gate ('pause')",
		promptGuidelines: [
			`Call ${LOOP_SIGNAL_TOOL} with status "done" only when the entire overall loop goal is finished, or status "pause" with a reason when hitting a review/pause gate or blocker.`,
			`Do not call ${LOOP_SIGNAL_TOOL} for a normal mid-goal handoff—just update HANDOFF.md, commit cleanly, and stop.`,
		],
		defaultActive: false,
		parameters: LOOP_SIGNAL_SCHEMA as any,
		async execute(_toolCallId, rawParams) {
			const params = (rawParams ?? {}) as { status?: unknown; reason?: unknown };
			const status = params.status === "done" || params.status === "pause" ? params.status : null;
			if (!status) {
				return {
					content: [{ type: "text", text: 'Invalid status: expected "done" or "pause".' }],
					details: {},
					isError: true,
				};
			}
			const reason = typeof params.reason === "string" && params.reason.trim() ? params.reason.trim() : undefined;
			lastSignal = { status, reason };
			const text =
				status === "done"
					? `Loop completion signaled${reason ? `: ${reason}` : "."}`
					: `Loop pause signaled${reason ? `: ${reason}` : "."}`;
			return {
				content: [{ type: "text", text }],
				details: { status, reason },
				terminate: true,
			};
		},
	});

	function captureModel(ctx: ExtensionContext): LoopModelRef | undefined {
		const m = ctx.model as { provider?: unknown; id?: unknown } | undefined;
		if (typeof m?.provider === "string" && typeof m?.id === "string" && m.provider && m.id) {
			return { provider: m.provider, id: m.id };
		}
		return undefined;
	}

	/** True when the model declares all-zero prices (e.g. subscription bridges), so turn costs stay $0. */
	function isModelUnpriced(ctx: ExtensionContext): boolean {
		const cost = ctx.model?.cost;
		return cost != null && !(cost.input > 0 || cost.output > 0 || cost.cacheRead > 0 || cost.cacheWrite > 0);
	}

	function captureThinkingLevel(): string | undefined {
		if (typeof pi.getThinkingLevel !== "function") return undefined;
		const level = pi.getThinkingLevel();
		return typeof level === "string" && level ? level : undefined;
	}

	async function restoreModelAndThinking(ctx: ExtensionContext, loopState: LoopState): Promise<void> {
		if (loopState.model && typeof pi.setModel === "function") {
			const current = captureModel(ctx);
			const alreadyMatches =
				current?.provider === loopState.model.provider && current?.id === loopState.model.id;
			if (!alreadyMatches) {
				const target = ctx.modelRegistry?.find?.(loopState.model.provider, loopState.model.id);
				if (target) {
					const ok = await pi.setModel(target);
					if (!ok && ctx.hasUI) {
						ctx.ui.notify(
							`Loop handoff: failed to restore model ${loopState.model.provider}/${loopState.model.id} (missing credentials?); continuing with current model.`,
							"warning",
						);
					}
				} else if (ctx.hasUI) {
					ctx.ui.notify(
						`Loop handoff: model ${loopState.model.provider}/${loopState.model.id} not found; continuing with current model.`,
						"warning",
					);
				}
			}
		}

		if (loopState.thinkingLevel && typeof pi.setThinkingLevel === "function") {
			const currentLevel = captureThinkingLevel();
			if (currentLevel !== loopState.thinkingLevel) {
				pi.setThinkingLevel(loopState.thinkingLevel as any);
			}
		}
	}

	pi.on("session_start", async (event, ctx) => {
		currentCtx = ctx;
		lastSignal = null;
		abortedByGraceReason = null;
		awaitingSettleCommand = false;
		clearTimer();

		state = restoreLoopStateFromBranch(ctx.sessionManager.getBranch?.() ?? []);
		if (state?.status === "running") {
			const reason = (event as { reason?: string } | undefined)?.reason;
			if (reason === "new") {
				await restoreModelAndThinking(ctx, state);
			}
			activateRuntime(ctx);
		} else if (state?.status === "paused") {
			deactivateRuntime(ctx);
		} else {
			setSignalToolActive(false);
			updateStatus(ctx);
		}
	});

	pi.on("session_shutdown", () => {
		clearTimer();
		currentCtx = undefined;
	});

	pi.on("turn_end", (event, ctx) => {
		currentCtx = ctx;
		if (!state || state.status !== "running") return;

		const delta = extractMessageUsage(event.message);
		const contextUsage = ctx.getContextUsage?.();
		const contextTokens = contextUsage?.tokens ?? null;
		const contextWindow = contextUsage?.contextWindow ?? ctx.model?.contextWindow ?? 0;
		const outcome = (event as { outcome?: string }).outcome;
		const isContinuing =
			outcome !== "aborted" &&
			outcome !== "error" &&
			(Boolean(event.toolResults && event.toolResults.length > 0) || Boolean(event.continue));

		const { nextState, decision } = evaluateTurnBudgets(state, {
			contextTokens,
			contextWindow,
			nowMs: Date.now(),
			turnTokens: delta.tokens,
			turnCost: delta.cost,
			messageEntryId: (event as { messageEntryId?: string }).messageEntryId,
			isContinuing,
		});

		state = nextState;
		updateStatus(ctx);

		const priorEntries = Array.isArray(event.entries) ? event.entries : [];
		const nextEntries: any[] = [
			...priorEntries,
			{ type: "custom", customType: LOOP_ENTRY_TYPE, data: state },
		];

		if (decision.action === "abort_grace") {
			abortedByGraceReason = decision.reason;
			ctx.abort?.();
			return { entries: nextEntries };
		}

		if (
			decision.action === "heads_up" ||
			decision.action === "wrap_context" ||
			decision.action === "wrap_budget" ||
			decision.action === "grace_warning"
		) {
			nextEntries.push({
				type: "custom_message",
				customType: "pi-loop-awareness",
				content: decision.message,
				display: true,
			});
			return { entries: nextEntries };
		}

		return { entries: nextEntries };
	});

	pi.on("agent_settled", (event, ctx) => {
		currentCtx = ctx;
		if (!state || state.status !== "running" || awaitingSettleCommand) return;

		if (abortedByGraceReason !== null) {
			const reason = abortedByGraceReason;
			abortedByGraceReason = null;
			pauseLoop(ctx, reason, "warning");
			return;
		}

		const lastStopReason = getLastAssistantStopReason(ctx);
		if (event?.aborted || lastStopReason === "aborted") {
			pauseLoop(ctx, "Aborted by user (Esc). Run /loopi resume or /loopi stop.", "info");
			return;
		}

		if (lastStopReason === "error") {
			pauseLoop(ctx, "Model returned an error. Run /loopi resume when ready.", "warning");
			return;
		}

		if (state.pauseRequested) {
			pauseLoop(ctx, "Paused by user (/loopi pause).", "info");
			return;
		}

		awaitingSettleCommand = true;
		// The command is `/loopi`, not `/loop`: pi-scheduler also registers `/loop`, and pi then
		// suffixes both (`/loop:1`, `/loop:2`), so a self-sent `/loop _settle` matched no command,
		// reached the model as text, and stalled the relay.
		pi.sendUserMessage(`/${LOOP_COMMAND} _settle`, { expandPromptTemplates: true });
	});

	async function handleSettle(ctx: ExtensionCommandContext): Promise<void> {
		awaitingSettleCommand = false;
		if (!state || state.status !== "running") return;

		const signal = lastSignal;
		lastSignal = null;

		if (signal?.status === "pause") {
			pauseLoop(ctx, signal.reason ?? "Paused by model signal.", "info");
			return;
		}

		const snap = snapshotHandoff(ctx.cwd);
		const git = await inspectGit(ctx.cwd);
		const committedFiles = git.inGitRepo
			? await getCommittedFilesSince(ctx.cwd, state.legStartSha, git.headSha)
			: [];
		const handoffUpdated =
			snap.exists &&
			snap.nonEmpty &&
			(state.handoffPrevMtimeMs === null ||
				(snap.mtimeMs !== null && snap.mtimeMs > state.handoffPrevMtimeMs) ||
				snap.content !== state.handoffPrevContent);

		const isDone = signal?.status === "done";
		const isBudgetEnd = state.legWrapReason === "budget" || state.leg >= state.config.maxLegs;
		const checkMode = isDone ? "done" : isBudgetEnd ? "budget_end" : "handoff";

		const check = evaluateLegChecks(state, checkMode, {
			handoffExists: snap.exists,
			handoffNonEmpty: snap.nonEmpty,
			handoffUpdated,
			trackedDirtyFiles: git.trackedDirtyFiles,
			headSha: git.headSha,
			committedFilesSinceLegStart: committedFiles,
		});

		if (!check.ok) {
			if (state.legRetries < state.config.retries) {
				state = { ...state, legRetries: state.legRetries + 1 };
				persistState();
				updateStatus(ctx);
				pi.sendUserMessage(buildRetryFeedbackPrompt(check.issues));
				return;
			}
			pauseLoop(ctx, `Post-session check failed: ${check.issues.join(" | ")}`, "warning");
			return;
		}

		const summaryTail = `${state.leg} session(s) · ${formatDuration(getElapsedMs(state, Date.now()))} · ${formatTokens(state.totalTokens)} new tokens${formatCostSuffix(state.totalCost)}`;

		if (checkMode === "done") {
			state = { ...state, status: "completed", pauseRequested: false, pauseReason: undefined };
			persistState();
			deactivateRuntime(ctx);
			const reasonSuffix = signal?.reason ? ` — ${signal.reason}` : "";
			ctx.ui.notify(`Loop completed (${summaryTail})${reasonSuffix}. HANDOFF.md preserved on disk.`, "info");
			return;
		}

		if (checkMode === "budget_end") {
			const endReason = state.budgetHitReason ?? `reached max sessions (${state.leg}/${state.config.maxLegs})`;
			state = { ...state, status: "stopped", pauseRequested: false, pauseReason: undefined };
			persistState();
			deactivateRuntime(ctx);
			ctx.ui.notify(`Loop finished: ${endReason} (${summaryTail}). HANDOFF.md preserved on disk.`, "info");
			return;
		}

		// Hand off to the next fresh 0-token session.
		const nextState: LoopState = {
			...state,
			leg: state.leg + 1,
			handoffTracked: git.handoffTracked,
			legStartSha: git.headSha,
			handoffPrevMtimeMs: snap.mtimeMs,
			handoffPrevContent: snap.content,
			legRetries: 0,
			headsUpSent: false,
			wrapUpSent: false,
			wrapGraceTurns: 0,
			legWrapReason: null,
			budgetHitReason: undefined,
			pauseRequested: false,
			pauseReason: undefined,
			lastCountedMessageEntryId: undefined,
			model: captureModel(ctx) ?? state.model,
			thinkingLevel: captureThinkingLevel() ?? state.thinkingLevel,
		};

		const kickoff = buildLegPrompt(nextState, {
			hasHandoff: true,
			hasDesign: existsSync(join(ctx.cwd, "DESIGN.md")),
		});
		const parentSession = ctx.sessionManager.getSessionFile?.();

		clearTimer();
		const newSessionResult = await ctx.newSession({
			parentSession,
			setup: async (sm) => {
				(sm as { appendCustomEntry?: (type: string, data: unknown) => void }).appendCustomEntry?.(
					LOOP_ENTRY_TYPE,
					nextState,
				);
			},
			withSession: async (replacementCtx) => {
				try {
					await replacementCtx.sendUserMessage(kickoff);
				} catch (err) {
					replacementCtx.ui.setEditorText(kickoff);
					const detail = err instanceof Error ? `: ${err.message}` : "";
					replacementCtx.ui.notify(
						`Loop handoff prompt failed to submit${detail} — press Enter to retry`,
						"error",
					);
				}
			},
		});

		if (newSessionResult?.cancelled) {
			pauseLoop(ctx, "New session creation was cancelled.", "warning");
		}
	}

	pi.registerCommand(LOOP_COMMAND, {
		description: "Run a context-aware multi-session relay loop (/loopi <goal> [flags] | status | pause | resume | stop)",
		getArgumentCompletions(prefix: string): AutocompleteItem[] | null {
			const trimmed = prefix.trimStart();
			const subcommands: AutocompleteItem[] = [
				{ value: "status", label: "status — show active loop progress and budgets" },
				{ value: "pause", label: "pause — pause loop after current session" },
				{ value: "resume", label: "resume [note] — resume a paused loop" },
				{ value: "stop", label: "stop — terminate the active loop" },
			];
			const flags: AutocompleteItem[] = [
				{ value: "--max ", label: "--max <N> — max sessions (default 10)" },
				{ value: "--max-time ", label: "--max-time <dur> — wall-clock budget (default 90m)" },
				{ value: "--max-tokens ", label: "--max-tokens <N> — cumulative new-token budget (excl. cache reads)" },
				{ value: "--max-cost ", label: "--max-cost <USD> — cumulative cost budget" },
				{ value: "--wrap-at ", label: "--wrap-at <N|%> — context wrap-up threshold (default 160k)" },
				{ value: "--retries ", label: "--retries <N> — post-session check retries (default 2)" },
				{ value: "--no-commit", label: "--no-commit — skip per-session git commit check" },
			];
			if (!trimmed.includes(" ")) {
				const matches = [...subcommands, ...flags].filter((item) => item.value.startsWith(trimmed));
				return matches.length > 0 ? matches : null;
			}
			const lastToken = trimmed.split(/\s+/).at(-1) ?? "";
			if (lastToken.startsWith("--")) {
				const matches = flags.filter((item) => item.value.startsWith(lastToken));
				return matches.length > 0 ? matches : null;
			}
			return null;
		},
		handler: async (args, ctx) => {
			currentCtx = ctx;
			const parsed = parseLoopArgs(args);

			if (parsed.kind === "settle") {
				await handleSettle(ctx);
				return;
			}

			if (parsed.kind === "help") {
				ctx.ui.notify(buildLoopHelpText(), "info");
				return;
			}

			if (parsed.kind === "error") {
				ctx.ui.notify(parsed.message, "error");
				return;
			}

			if (parsed.kind === "status") {
				if (!state) {
					ctx.ui.notify("No loop in this session.", "info");
					return;
				}
				const lines = [
					formatLoopStatus(state, Date.now()),
					`Status: ${state.status}${state.pauseReason ? ` (${state.pauseReason})` : ""}`,
					`Goal: ${state.config.goal}`,
					`Wrap-at: ${formatWrapAt(state.config.wrapAt)} · Retries: ${state.legRetries}/${state.config.retries} · Commit: ${state.config.commit && state.inGitRepo ? "on" : "off"}`,
				];
				if (state.baseSha) {
					lines.push(`Base SHA: ${state.baseSha}`);
				}
				ctx.ui.notify(lines.join("\n"), "info");
				return;
			}

			if (parsed.kind === "pause") {
				if (!state || state.status !== "running") {
					ctx.ui.notify("No running loop to pause.", "warning");
					return;
				}
				if (ctx.isIdle && !ctx.isIdle()) {
					state = { ...state, pauseRequested: true };
					persistState();
					ctx.ui.notify(
						"Loop will pause after the current session settles (press Esc to pause immediately).",
						"info",
					);
				} else {
					pauseLoop(ctx, "Paused by user (/loopi pause).", "info");
				}
				return;
			}

			if (parsed.kind === "stop") {
				if (!state || (state.status !== "running" && state.status !== "paused")) {
					ctx.ui.notify("No active loop to stop.", "warning");
					return;
				}
				const wasBusy = ctx.isIdle && !ctx.isIdle();
				state = { ...state, status: "stopped", pauseRequested: false, pauseReason: undefined };
				awaitingSettleCommand = false;
				abortedByGraceReason = null;
				lastSignal = null;
				persistState();
				deactivateRuntime(ctx);
				if (wasBusy) {
					ctx.abort?.();
				}
				ctx.ui.notify("Loop stopped. HANDOFF.md preserved on disk.", "info");
				return;
			}

			if (parsed.kind === "resume") {
				if (!state || state.status !== "paused") {
					ctx.ui.notify("No paused loop to resume.", "warning");
					return;
				}
				if (ctx.isIdle && !ctx.isIdle()) {
					ctx.ui.notify("Wait for the current response to finish before running /loopi resume.", "warning");
					return;
				}
				const now = Date.now();
				const extraPaused = state.pausedAtMs != null ? Math.max(0, now - state.pausedAtMs) : 0;
				state = {
					...state,
					status: "running",
					pausedAtMs: undefined,
					pausedDurationMs: state.pausedDurationMs + extraPaused,
					pauseRequested: false,
					pauseReason: undefined,
					legRetries: 0,
					wrapGraceTurns: 0,
				};
				lastSignal = null;
				abortedByGraceReason = null;
				awaitingSettleCommand = false;
				persistState();
				activateRuntime(ctx);
				pi.sendUserMessage(buildResumePrompt(state, parsed.note));
				return;
			}

			// parsed.kind === "start"
			if (!ctx.hasUI) {
				ctx.ui.notify("/loopi requires interactive mode.", "error");
				return;
			}
			if (ctx.isIdle && !ctx.isIdle()) {
				ctx.ui.notify("Wait for the current response to finish before starting /loopi.", "warning");
				return;
			}
			if (state && (state.status === "running" || state.status === "paused")) {
				ctx.ui.notify(
					`A loop is already ${state.status} in this session. Use /loopi resume or /loopi stop first.`,
					"warning",
				);
				return;
			}

			const git = await inspectGit(ctx.cwd);
			const summary = buildPreflightSummary(parsed.config, {
				inGitRepo: git.inGitRepo,
				baseSha: git.headSha,
				dirtyTrackedCount: git.trackedDirtyFiles.length,
				modelUnpriced: isModelUnpriced(ctx),
			});

			const confirmed = await ctx.ui.confirm("Start loop?", summary);
			if (!confirmed) {
				ctx.ui.notify("Loop cancelled.", "info");
				return;
			}

			const handoffSnap = snapshotHandoff(ctx.cwd);
			state = {
				id: randomUUID().slice(0, 8),
				status: "running",
				config: parsed.config,
				leg: 1,
				startedAtMs: Date.now(),
				pausedDurationMs: 0,
				totalTokens: 0,
				totalCost: 0,
				baseSha: git.headSha,
				inGitRepo: git.inGitRepo,
				handoffTracked: git.handoffTracked,
				legStartSha: git.headSha,
				handoffPrevMtimeMs: handoffSnap.mtimeMs,
				handoffPrevContent: handoffSnap.content,
				legRetries: 0,
				headsUpSent: false,
				wrapUpSent: false,
				wrapGraceTurns: 0,
				legWrapReason: null,
				pauseRequested: false,
				model: captureModel(ctx),
				thinkingLevel: captureThinkingLevel(),
			};
			lastSignal = null;
			abortedByGraceReason = null;
			awaitingSettleCommand = false;

			persistState();
			activateRuntime(ctx);

			const kickoff = buildLegPrompt(state, {
				hasHandoff: handoffSnap.exists && handoffSnap.nonEmpty,
				hasDesign: existsSync(join(ctx.cwd, "DESIGN.md")),
			});
			pi.sendUserMessage(kickoff);
		},
	});
}
