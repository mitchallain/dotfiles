/**
 * Automatic recovery after transient or truncated assistant stops.
 *
 * Hooks `agent_settled` and inspects the final assistant message on the branch:
 * - `stopReason === "length"` -> immediate `continue`
 * - `Response incomplete without a provider reason` -> `continue` after 2.5s
 * - Exhausted 429 / 503 / transient socket, connection, or timeout errors ->
 *   60s fallback `continue` with a cancellable countdown widget (typing or Esc cancels)
 *
 * Guardrails:
 * - Max 3 consecutive auto-continues per real user turn
 * - Never triggers on aborted runs, safety/invalid_prompt blocks, auth failures,
 *   or non-transient 4xx errors
 * - Skips when `/loopi` owns the active session so loop settle/pause logic stays deterministic
 */

import type { ExtensionAPI, ExtensionContext, SessionEntry } from "@earendil-works/pi-coding-agent";

export const MAX_AUTO_CONTINUES = 3;
export const INCOMPLETE_DELAY_MS = 2500;
export const TRANSIENT_DELAY_MS = 60_000;
export const COUNTDOWN_TICK_MS = 1000;
export const AUTO_CONTINUE_WIDGET_KEY = "auto-continue";
export const AUTO_CONTINUE_PROMPT = "continue";

const LOOP_ENTRY_TYPE = "pi-loop-state";

export type AutoContinueKind = "length" | "incomplete" | "transient";

export interface AutoContinueDecision {
	kind: AutoContinueKind;
	delayMs: number;
	reason: string;
}

export interface AssistantMessageLike {
	role?: string;
	stopReason?: string;
	errorMessage?: string;
}

export interface BranchAssistant {
	entryId?: string;
	message: AssistantMessageLike;
}

const NON_TRANSIENT_ABORT_RE = /\b(?:aborted|cancelled|canceled)\b/i;
const NON_TRANSIENT_SAFETY_RE =
	/invalid_prompt|blocked due to safety|content[_ ]?filter|safety[_ ]?filter|policy violation/i;
const NON_TRANSIENT_AUTH_RE =
	/api key|auth(?:entication|orization)? failed|unauthorized|forbidden|(?:api error\s*\(|status(?:\s*code)?[:\s]+|\bcode["']?\s*[:=]\s*["']?)(?:401|403)\b/i;
const NON_TRANSIENT_4XX_RE =
	/validationexception|invalid_request|bad request|context[_ ]?length|exceeds the model limit|maximum.*tokens|(?:api error\s*\(|status(?:\s*code)?[:\s]+|http[/\d.\s]+|\bcode["']?\s*[:=]\s*["']?)4(?:0[0-79]|1\d|2[0-8])\b/i;

const INCOMPLETE_RE = /response incomplete without a provider reason/i;
const RATE_LIMIT_RE =
	/\b429\b|resource_exhausted|rate[_ ]?limit|too many requests|quota exhausted|overloaded|\b529\b/i;
const SERVER_UNAVAILABLE_RE =
	/(?:api error\s*\(|status(?:\s*code)?[:\s]+|\b)(?:502|503|504)\b|service[ _-]?unavailable|bad gateway|gateway timeout|upstream connect error|internal error encountered/i;
const TIMEOUT_RE = /request timed out|operation timed out|\betimedout\b/i;
const SOCKET_CONNECTION_RE =
	/socket connection was closed|connection error|connection reset|\beconnreset\b|\beconnrefused\b|\benotfound\b|\beai_again\b|\bepipe\b|broken pipe|error reading stream|fetch failed|network error/i;

export function classifyAutoContinue(
	message: AssistantMessageLike | null | undefined,
	eventAborted = false,
): AutoContinueDecision | null {
	if (eventAborted || !message || message.role !== "assistant") return null;

	if (message.stopReason === "aborted") return null;
	if (message.stopReason === "length") {
		return {
			kind: "length",
			delayMs: 0,
			reason: "Response hit max output tokens",
		};
	}
	if (message.stopReason !== "error") return null;

	const err = (message.errorMessage ?? "").trim();
	if (!err) return null;

	// Never auto-continue on user aborts, safety/policy blocks, auth issues, or non-transient 4xx.
	if (
		NON_TRANSIENT_ABORT_RE.test(err) ||
		NON_TRANSIENT_SAFETY_RE.test(err) ||
		NON_TRANSIENT_AUTH_RE.test(err) ||
		NON_TRANSIENT_4XX_RE.test(err)
	) {
		return null;
	}

	if (INCOMPLETE_RE.test(err)) {
		return {
			kind: "incomplete",
			delayMs: INCOMPLETE_DELAY_MS,
			reason: "Incomplete response from provider",
		};
	}

	if (RATE_LIMIT_RE.test(err)) {
		return {
			kind: "transient",
			delayMs: TRANSIENT_DELAY_MS,
			reason: "Rate limited (429)",
		};
	}

	if (SERVER_UNAVAILABLE_RE.test(err)) {
		return {
			kind: "transient",
			delayMs: TRANSIENT_DELAY_MS,
			reason: "Provider temporarily unavailable",
		};
	}

	if (TIMEOUT_RE.test(err)) {
		return {
			kind: "transient",
			delayMs: TRANSIENT_DELAY_MS,
			reason: "Request timed out",
		};
	}

	if (SOCKET_CONNECTION_RE.test(err)) {
		return {
			kind: "transient",
			delayMs: TRANSIENT_DELAY_MS,
			reason: "Connection / socket error",
		};
	}

	return null;
}

export function findLastBranchAssistant(branch: readonly SessionEntry[]): BranchAssistant | null {
	for (let i = branch.length - 1; i >= 0; i--) {
		const entry = branch[i];
		if (entry.type !== "message") continue;
		const message = entry.message as AssistantMessageLike | undefined;
		if (message?.role === "assistant") {
			return { entryId: (entry as { id?: string }).id, message };
		}
		return null;
	}
	return null;
}

export function isLoopRunningInBranch(branch: readonly SessionEntry[]): boolean {
	for (let i = branch.length - 1; i >= 0; i--) {
		const entry = branch[i];
		if (entry.type === "custom" && entry.customType === LOOP_ENTRY_TYPE) {
			const data = entry.data as { status?: unknown } | undefined;
			return data?.status === "running";
		}
	}
	return false;
}

export function isIgnoredTerminalInput(data: string): boolean {
	if (!data) return true;
	// Ignore terminal focus reporting (\x1b[I / \x1b[O), mouse events, and cursor/DA replies.
	return (
		/^(?:\x1b\[[IO])+$/.test(data) ||
		/^(?:\x1b\[<\d+;\d+;\d+[Mm])+$/.test(data) ||
		/^(?:\x1b\[M[\s\S]{3})+$/.test(data) ||
		/^(?:\x1b\[[?>=]?[\d;]*[Rc])+$/.test(data)
	);
}

export function isEscapeInput(data: string): boolean {
	return data === "\x1b" || data === "\x1b[27u" || data === "\x1b[27;1u";
}

export function formatCountdownWidget(
	attempt: number,
	maxAttempts: number,
	remainingMs: number,
	reason: string,
): string {
	const seconds = Math.max(1, Math.ceil(remainingMs / 1000));
	return `Auto-continue (${attempt}/${maxAttempts}) in ${seconds}s — ${reason} · type or press Esc to cancel`;
}

export default function autoContinueExtension(pi: ExtensionAPI): void {
	let consecutiveCount = 0;
	let lastHandledEntryId: string | undefined;
	let loopRunningAtStart = false;

	let pendingTimeout: ReturnType<typeof setTimeout> | null = null;
	let pendingInterval: ReturnType<typeof setInterval> | null = null;
	let unsubscribeInput: (() => void) | null = null;
	let activeCtx: ExtensionContext | undefined;

	function clearPending(ctx?: ExtensionContext): void {
		if (pendingTimeout !== null) {
			clearTimeout(pendingTimeout);
			pendingTimeout = null;
		}
		if (pendingInterval !== null) {
			clearInterval(pendingInterval);
			pendingInterval = null;
		}
		if (unsubscribeInput) {
			unsubscribeInput();
			unsubscribeInput = null;
		}
		const target = ctx ?? activeCtx;
		if (target?.hasUI) {
			target.ui.setWidget(AUTO_CONTINUE_WIDGET_KEY, undefined);
		}
	}

	function renderCountdown(
		ctx: ExtensionContext,
		attempt: number,
		remainingMs: number,
		reason: string,
	): void {
		if (!ctx.hasUI) return;
		const raw = formatCountdownWidget(attempt, MAX_AUTO_CONTINUES, remainingMs, reason);
		const styled = ctx.ui.theme?.fg ? ctx.ui.theme.fg("warning", raw) : raw;
		ctx.ui.setWidget(AUTO_CONTINUE_WIDGET_KEY, [styled]);
	}

	function resetAll(ctx?: ExtensionContext): void {
		clearPending(ctx);
		consecutiveCount = 0;
		lastHandledEntryId = undefined;
		loopRunningAtStart = false;
	}

	pi.on("session_start", (_event, ctx) => {
		activeCtx = ctx;
		resetAll(ctx);
	});

	pi.on("session_before_switch", (_event, ctx) => {
		clearPending(ctx);
	});

	pi.on("session_before_fork", (_event, ctx) => {
		clearPending(ctx);
	});

	pi.on("session_shutdown", () => {
		resetAll();
		activeCtx = undefined;
	});

	pi.on("input", (event, ctx) => {
		activeCtx = ctx;
		if (event.source !== "extension") {
			clearPending(ctx);
			consecutiveCount = 0;
		}
	});

	pi.on("agent_start", (_event, ctx) => {
		activeCtx = ctx;
		clearPending(ctx);
		loopRunningAtStart = isLoopRunningInBranch(ctx.sessionManager.getBranch?.() ?? []);
	});

	pi.on("agent_settled", (event, ctx) => {
		activeCtx = ctx;
		clearPending(ctx);

		const branch = ctx.sessionManager.getBranch?.() ?? [];
		const loopOwned = loopRunningAtStart || isLoopRunningInBranch(branch);
		loopRunningAtStart = false;
		if (loopOwned) return;

		if (ctx.hasPendingMessages?.()) return;

		const last = findLastBranchAssistant(branch);
		if (!last) return;
		if (last.entryId && last.entryId === lastHandledEntryId) return;

		const decision = classifyAutoContinue(last.message, Boolean(event?.aborted));
		if (!decision) {
			if (!event?.aborted && (last.message.stopReason === "stop" || last.message.stopReason === "toolUse")) {
				consecutiveCount = 0;
			}
			return;
		}

		if (consecutiveCount >= MAX_AUTO_CONTINUES) {
			if (ctx.hasUI) {
				ctx.ui.notify(
					`Auto-continue limit reached (${MAX_AUTO_CONTINUES}/${MAX_AUTO_CONTINUES}) — ${decision.reason}. Send "${AUTO_CONTINUE_PROMPT}" manually when ready.`,
					"warning",
				);
			}
			return;
		}

		lastHandledEntryId = last.entryId;
		const nextAttempt = consecutiveCount + 1;

		if (decision.delayMs <= 0) {
			consecutiveCount = nextAttempt;
			if (ctx.hasUI) {
				ctx.ui.notify(
					`Auto-continuing (${nextAttempt}/${MAX_AUTO_CONTINUES}): ${decision.reason}`,
					"info",
				);
			}
			pi.sendUserMessage(AUTO_CONTINUE_PROMPT);
			return;
		}

		const deadlineMs = Date.now() + decision.delayMs;
		renderCountdown(ctx, nextAttempt, decision.delayMs, decision.reason);

		if (ctx.mode === "tui" && typeof ctx.ui.onTerminalInput === "function") {
			unsubscribeInput = ctx.ui.onTerminalInput((data: string) => {
				if (isIgnoredTerminalInput(data)) return undefined;
				clearPending(ctx);
				if (ctx.hasUI) {
					ctx.ui.notify("Auto-continue cancelled.", "info");
				}
				return isEscapeInput(data) ? { consume: true } : undefined;
			});
		}

		if (ctx.hasUI && decision.delayMs > COUNTDOWN_TICK_MS) {
			pendingInterval = setInterval(() => {
				const remainingMs = deadlineMs - Date.now();
				if (remainingMs <= 0) return;
				renderCountdown(ctx, nextAttempt, remainingMs, decision.reason);
			}, COUNTDOWN_TICK_MS);
			pendingInterval.unref?.();
		}

		pendingTimeout = setTimeout(() => {
			clearPending(ctx);
			if ((ctx.isIdle && !ctx.isIdle()) || ctx.hasPendingMessages?.()) {
				return;
			}
			consecutiveCount = nextAttempt;
			pi.sendUserMessage(AUTO_CONTINUE_PROMPT);
		}, decision.delayMs);
		pendingTimeout.unref?.();
	});
}
