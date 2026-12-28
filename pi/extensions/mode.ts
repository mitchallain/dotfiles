/**
 * Lightweight work-mode extension (`normal` | `loop`).
 *
 * Replaces static APPEND_SYSTEM.md instructions with mode-aware prompt sections
 * injected via `before_agent_start` (`event.systemPromptOptions.sections.mode`).
 *
 * - `normal` (default): asks for confirmation before editing, committing, or pushing.
 * - `loop`: authorizes edits and local commits without confirmation (does not push by default unless the loop goal/prompt asks for it).
 *
 * Controlled via `/mode [normal|loop]` or programmatically via `pi.events`:
 *   pi.events.emit("mode:set", { mode: "loop", source: "loop" })
 */

import type { ExtensionAPI, ExtensionContext, SessionEntry } from "@earendil-works/pi-coding-agent";
import type { AutocompleteItem } from "@earendil-works/pi-tui";

export type WorkMode = "normal" | "loop";
export type ModeSource = "manual" | "loop";

export interface ModeSetEvent {
	mode: WorkMode;
	source?: ModeSource;
}

export const MODE_ENTRY_TYPE = "pi-mode";
export const MODE_SET_EVENT = "mode:set";
export const DEFAULT_MODE: WorkMode = "normal";

export const NORMAL_MODE_PROMPT =
	"When discussing source code, please wait until explicitly asked to make changes or prompt the user to confirm before editing code, committing, or pushing to a remote git server.";

export const LOOP_MODE_PROMPT =
	"Autonomous loop mode is active. You are authorized to edit files, run verification commands, and create local git commits without asking for confirmation. By default, do not run `git push` or destructive remote operations unless explicitly instructed by the loop goal/prompt or confirmed by the user.";

export function parseModeArg(raw: string): WorkMode | null {
	const normalized = raw.trim().toLowerCase();
	if (normalized === "normal" || normalized === "loop") {
		return normalized;
	}
	return null;
}

export function getModePrompt(mode: WorkMode): string {
	return mode === "loop" ? LOOP_MODE_PROMPT : NORMAL_MODE_PROMPT;
}

export function restoreModeFromBranch(branch: readonly SessionEntry[]): WorkMode {
	for (let i = branch.length - 1; i >= 0; i--) {
		const entry = branch[i];
		if (entry.type === "custom" && entry.customType === MODE_ENTRY_TYPE) {
			const data = entry.data as { mode?: unknown } | undefined;
			if (data?.mode === "normal" || data?.mode === "loop") {
				return data.mode;
			}
		}
	}
	return DEFAULT_MODE;
}

export default function modeExtension(pi: ExtensionAPI): void {
	let currentMode: WorkMode = DEFAULT_MODE;
	let currentSource: ModeSource = "manual";
	let explicitlySetInSession = false;
	let currentCtx: ExtensionContext | undefined;

	function updateStatus(ctx: ExtensionContext | undefined): void {
		if (!ctx?.hasUI) return;
		// When loop extension owns loop mode, its own statusline item already indicates it.
		if (currentMode === "loop" && currentSource !== "loop") {
			const text = ctx.ui.theme?.fg ? ctx.ui.theme.fg("warning", "mode: loop") : "mode: loop";
			ctx.ui.setStatus("mode", text);
		} else {
			ctx.ui.setStatus("mode", undefined);
		}
	}

	function applyMode(mode: WorkMode, source: ModeSource, persist: boolean, ctx?: ExtensionContext): void {
		currentMode = mode;
		currentSource = source;
		explicitlySetInSession = true;
		if (persist) {
			pi.appendEntry(MODE_ENTRY_TYPE, { mode, source });
		}
		updateStatus(ctx ?? currentCtx);
	}

	pi.events.on(MODE_SET_EVENT, (payload: unknown) => {
		const event = payload as Partial<ModeSetEvent> | undefined;
		if (event?.mode !== "normal" && event?.mode !== "loop") return;
		applyMode(event.mode, event.source ?? "loop", false);
	});

	pi.on("session_start", (_event, ctx) => {
		currentCtx = ctx;
		if (!explicitlySetInSession) {
			currentMode = restoreModeFromBranch(ctx.sessionManager.getBranch?.() ?? []);
			currentSource = "manual";
		}
		updateStatus(ctx);
	});

	pi.on("session_shutdown", () => {
		currentCtx = undefined;
		explicitlySetInSession = false;
	});

	pi.on("before_agent_start", (event) => {
		if (!event.systemPromptOptions) return;
		event.systemPromptOptions.sections ??= {};
		event.systemPromptOptions.sections.mode = getModePrompt(currentMode);
	});

	pi.registerCommand("mode", {
		description: "Show or set work mode (normal | loop)",
		getArgumentCompletions(prefix: string): AutocompleteItem[] | null {
			const options: AutocompleteItem[] = [
				{ value: "normal", label: "normal — ask before editing/committing" },
				{ value: "loop", label: "loop — allow edits and local commits" },
			];
			const trimmed = prefix.trim().toLowerCase();
			const matches = options.filter((o) => o.value.startsWith(trimmed));
			return matches.length > 0 ? matches : null;
		},
		handler: async (args, ctx) => {
			currentCtx = ctx;
			const trimmed = args.trim();
			if (!trimmed) {
				ctx.ui.notify(`Current mode: ${currentMode}`, "info");
				return;
			}
			const next = parseModeArg(trimmed);
			if (!next) {
				ctx.ui.notify(`Unknown mode "${trimmed}". Expected: normal | loop`, "warning");
				return;
			}
			applyMode(next, "manual", true, ctx);
			ctx.ui.notify(`Mode set to ${next}`, "info");
		},
	});
}
