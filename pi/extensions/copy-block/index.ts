/**
 * Copy-block extension
 *
 * Quickly copy Markdown blockquotes (`> ...`, with the left margin stripped)
 * and fenced code blocks (```` ``` ```` / `~~~`) from assistant replies.
 *
 * - Shortcut: `alt+c`
 * - Command:  `/copy-block [quotes|code|latest|all]`
 *
 * Always opens a floating overlay across all replies on the current branch
 * (newest-first, `Tab` to narrow to the last turn) with home-row single-key
 * labels (`f d l s a h g u r i e o w p` — reserving `j`/`k` for scrolling and omitting `q`).
 */

import { spawnSync } from "node:child_process";
import type { ExtensionAPI, ExtensionContext, Theme } from "@earendil-works/pi-coding-agent";
import {
	type AutocompleteItem,
	matchesKey,
	truncateToWidth,
	type TUI,
	visibleWidth,
} from "@earendil-works/pi-tui";
import {
	type CollectedSessionBlocks,
	collectSessionBlocks,
	filterBlocks,
	formatBlockLabel,
	hintKeyForIndex,
	indexForHintKey,
	type KindFilter,
	parseCopyBlockArgs,
	previewLines,
	type ScopeMode,
	type SessionBlock,
	singleLinePreview,
} from "./extract.ts";

interface ClipboardResult {
	ok: boolean;
	tool?: string;
	error?: string;
}

function copyToClipboard(text: string): ClipboardResult {
	const candidates: Array<{ cmd: string; args: string[] }> = [];

	if (process.env.WAYLAND_DISPLAY) {
		candidates.push({ cmd: "wl-copy", args: [] });
	}
	if (process.env.DISPLAY || process.platform === "linux") {
		candidates.push({ cmd: "xclip", args: ["-in", "-selection", "clipboard"] });
		candidates.push({ cmd: "xsel", args: ["--clipboard", "--input"] });
	}
	if (process.platform === "darwin") {
		candidates.push({ cmd: "pbcopy", args: [] });
	}
	// Last-resort Wayland check even if WAYLAND_DISPLAY wasn't exported
	if (!process.env.WAYLAND_DISPLAY && process.platform === "linux") {
		candidates.push({ cmd: "wl-copy", args: [] });
	}

	let lastErr = "no clipboard tool found (tried wl-copy, xclip, xsel, pbcopy)";
	for (const { cmd, args } of candidates) {
		const res = spawnSync(cmd, args, {
			input: text,
			encoding: "utf8",
			// Ignore stdout/stderr so background clipboard daemons (wl-copy, xclip)
			// don't inherit open pipe FDs and block spawnSync until timeout.
			stdio: ["pipe", "ignore", "ignore"],
			timeout: 3000,
		});

		if (!res.error && res.status === 0) {
			return { ok: true, tool: cmd };
		}
		if (res.error) {
			const code = (res.error as NodeJS.ErrnoException).code;
			if (code !== "ENOENT") {
				lastErr = `${cmd}: ${res.error.message}`;
			}
		} else if (res.status !== null) {
			lastErr = `${cmd} exited with status ${res.status}`;
		}
	}

	return { ok: false, error: lastErr };
}

function formatMessageAge(messageIndex: number): string {
	if (messageIndex === 0) return "latest";
	if (messageIndex === 1) return "prev";
	return `${messageIndex} ago`;
}

class BlockPickerOverlay {
	private tui: TUI;
	private theme: Theme;
	private collected: CollectedSessionBlocks;
	private scope: ScopeMode;
	private filter: KindFilter;
	private selected = 0;
	private scrollOffset = 0;
	private readonly maxVisible = 7;
	private done: (block: SessionBlock | undefined) => void;

	constructor(
		tui: TUI,
		theme: Theme,
		collected: CollectedSessionBlocks,
		initialScope: ScopeMode,
		initialFilter: KindFilter,
		done: (block: SessionBlock | undefined) => void,
	) {
		this.tui = tui;
		this.theme = theme;
		this.collected = collected;
		this.scope = initialScope;
		this.filter = initialFilter;
		this.done = done;
	}

	private currentBlocks(): SessionBlock[] {
		const base = this.scope === "latest" ? this.collected.latest : this.collected.all;
		return filterBlocks(base, this.filter);
	}

	private canToggleScope(): boolean {
		return (
			this.scope === "latest" ||
			(this.collected.latest.length > 0 &&
				this.collected.all.length > this.collected.latest.length)
		);
	}

	private clampSelection(count: number): void {
		if (count <= 0) {
			this.selected = 0;
			this.scrollOffset = 0;
			return;
		}
		this.selected = Math.max(0, Math.min(this.selected, count - 1));
		if (this.selected < this.scrollOffset) {
			this.scrollOffset = this.selected;
		} else if (this.selected >= this.scrollOffset + this.maxVisible) {
			this.scrollOffset = this.selected - this.maxVisible + 1;
		}
		const maxScroll = Math.max(0, count - this.maxVisible);
		this.scrollOffset = Math.max(0, Math.min(this.scrollOffset, maxScroll));
	}

	invalidate(): void {
		// Stateless render — nothing cached.
	}

	dispose(): void {}

	handleInput(data: string): void {
		if (matchesKey(data, "escape") || matchesKey(data, "ctrl+c")) {
			this.done(undefined);
			return;
		}

		const blocks = this.currentBlocks();

		if (matchesKey(data, "return")) {
			if (blocks.length > 0) {
				this.done(blocks[this.selected]);
			} else {
				this.done(undefined);
			}
			return;
		}

		if (matchesKey(data, "up") || data === "k") {
			if (blocks.length > 0) {
				this.selected = (this.selected - 1 + blocks.length) % blocks.length;
				this.clampSelection(blocks.length);
				this.tui.requestRender();
			}
			return;
		}

		if (matchesKey(data, "down") || data === "j") {
			if (blocks.length > 0) {
				this.selected = (this.selected + 1) % blocks.length;
				this.clampSelection(blocks.length);
				this.tui.requestRender();
			}
			return;
		}

		if (matchesKey(data, "tab")) {
			if (this.canToggleScope()) {
				this.scope = this.scope === "latest" ? "all" : "latest";
				this.selected = 0;
				this.scrollOffset = 0;
				this.tui.requestRender();
			}
			return;
		}

		if (data === "1" || data === "2" || data === "3") {
			const next: KindFilter = data === "1" ? "all" : data === "2" ? "quote" : "code";
			if (next !== this.filter) {
				this.filter = next;
				if (
					this.scope === "latest" &&
					filterBlocks(this.collected.latest, next).length === 0 &&
					filterBlocks(this.collected.all, next).length > 0
				) {
					this.scope = "all";
				}
				this.selected = 0;
				this.scrollOffset = 0;
				this.tui.requestRender();
			}
			return;
		}

		// Home-row hint key selects directly from the visible window.
		const visibleIdx = indexForHintKey(data);
		if (visibleIdx >= 0 && visibleIdx < this.maxVisible) {
			const targetIdx = this.scrollOffset + visibleIdx;
			if (targetIdx < blocks.length) {
				this.done(blocks[targetIdx]);
				return;
			}
		}
	}

	render(width: number): string[] {
		const th = this.theme;
		const boxWidth = Math.max(24, Math.min(width, 92));
		const innerWidth = boxWidth - 2;
		const lines: string[] = [];

		const padRow = (content: string): string => {
			const fitted = truncateToWidth(content, innerWidth, "…");
			const vis = visibleWidth(fitted);
			const pad = " ".repeat(Math.max(0, innerWidth - vis));
			return th.fg("border", "│") + fitted + pad + th.fg("border", "│");
		};

		const blocks = this.currentBlocks();
		this.clampSelection(blocks.length);

		const scopeLabel = this.scope === "latest" ? "last turn" : "all replies";
		const filterLabel =
			this.filter === "all" ? "all" : this.filter === "quote" ? "quotes" : "code";

		// Header
		lines.push(th.fg("border", `╭${"─".repeat(innerWidth)}╮`));
		lines.push(
			padRow(
				` ${th.fg("accent", th.bold("Copy Block"))}  ${th.fg("dim", `${scopeLabel} · ${filterLabel} (${blocks.length})`)}`,
			),
		);
		lines.push(th.fg("border", `├${"─".repeat(innerWidth)}┤`));

		if (blocks.length === 0) {
			lines.push(padRow(""));
			lines.push(
				padRow(`  ${th.fg("dim", `No ${filterLabel} blocks in ${scopeLabel}.`)}`),
			);
			if (this.scope === "latest" && this.collected.all.length > 0) {
				lines.push(padRow(`  ${th.fg("dim", "Press Tab to view earlier replies.")}`));
			}
			lines.push(padRow(""));
		} else {
			const visible = blocks.slice(this.scrollOffset, this.scrollOffset + this.maxVisible);

			for (let vIdx = 0; vIdx < visible.length; vIdx++) {
				const absIdx = this.scrollOffset + vIdx;
				const block = visible[vIdx]!;
				const isSelected = absIdx === this.selected;
				const hint = hintKeyForIndex(vIdx);

				const badge = hint
					? isSelected
						? th.bg("selectedBg", th.fg("accent", th.bold(` ${hint} `)))
						: th.fg("accent", th.bold(`[${hint}]`))
					: "   ";

				const kindTag =
					block.kind === "quote"
						? th.fg("success", formatBlockLabel(block))
						: th.fg("warning", formatBlockLabel(block));

				const lineWord = block.lineCount === 1 ? "1 line" : `${block.lineCount} lines`;
				const ageSuffix =
					this.scope === "all" ? ` · ${formatMessageAge(block.messageIndex)}` : "";
				const meta = th.fg("dim", `${lineWord}${ageSuffix}`);

				const pointer = isSelected ? th.fg("accent", "▸") : " ";
				lines.push(padRow(` ${pointer} ${badge} ${kindTag} ${meta}`));

				const preview = previewLines(block.text, 2);
				for (const pline of preview) {
					const prefix = block.kind === "quote" ? "│ " : "  ";
					const styled = isSelected
						? th.fg("text", pline)
						: th.fg("dim", pline);
					lines.push(padRow(`       ${th.fg("dim", prefix)}${styled}`));
				}

				if (vIdx < visible.length - 1) {
					lines.push(padRow(""));
				}
			}

			if (blocks.length > this.maxVisible) {
				const from = this.scrollOffset + 1;
				const to = Math.min(blocks.length, this.scrollOffset + this.maxVisible);
				lines.push(padRow(`  ${th.fg("dim", `showing ${from}–${to} of ${blocks.length} (j/k or ↑/↓ to scroll)`)}`));
			}
		}

		// Footer hints
		lines.push(th.fg("border", `├${"─".repeat(innerWidth)}┤`));
		const tabHint = this.canToggleScope() ? "Tab scope · " : "";
		lines.push(
			padRow(
				` ${th.fg("dim", `key copy · j/k Enter · ${tabHint}1 all 2 quotes 3 code · Esc cancel`)}`,
			),
		);
		lines.push(th.fg("border", `╰${"─".repeat(innerWidth)}╯`));

		return lines;
	}
}

async function runCopyBlock(
	ctx: ExtensionContext,
	opts: { scope: ScopeMode; filter: KindFilter },
): Promise<void> {
	const entries = ctx.sessionManager.getBranch();
	const collected = collectSessionBlocks(entries);

	if (collected.all.length === 0) {
		ctx.ui.notify("No quote or code blocks found in session", "warning");
		return;
	}

	const latestFiltered = filterBlocks(collected.latest, opts.filter);
	const allFiltered = filterBlocks(collected.all, opts.filter);

	let chosen: SessionBlock | undefined;

	if (!ctx.hasUI) {
		// Non-interactive fallback: copy the most recent matching block.
		chosen = latestFiltered[0] ?? allFiltered[0];
	} else {
		const initialScope: ScopeMode =
			opts.scope === "latest" && latestFiltered.length > 0 ? "latest" : "all";

		chosen = await ctx.ui.custom<SessionBlock | undefined>(
			(tui, theme, _kb, done) =>
				new BlockPickerOverlay(tui, theme, collected, initialScope, opts.filter, done),
			{ overlay: true },
		);
	}

	if (!chosen) return;

	const res = copyToClipboard(chosen.text);
	if (!res.ok) {
		ctx.ui.notify(`Copy failed: ${res.error}`, "error");
		return;
	}

	const label = formatBlockLabel(chosen);
	const lineWord = chosen.lineCount === 1 ? "1 line" : `${chosen.lineCount} lines`;
	const preview = singleLinePreview(chosen.text, 56);
	ctx.ui.notify(`Copied ${label} (${lineWord}): ${preview}`, "info");
}

const COMMAND_COMPLETIONS: AutocompleteItem[] = [
	{ value: "quotes", label: "quotes — blockquotes only" },
	{ value: "code", label: "code — fenced code blocks only" },
	{ value: "latest", label: "latest — last turn only" },
	{ value: "all", label: "all — all replies (default)" },
];

export default function (pi: ExtensionAPI) {
	pi.registerCommand("copy-block", {
		description: "Copy a blockquote (without │) or code block from assistant replies",
		getArgumentCompletions: (prefix: string): AutocompleteItem[] | null => {
			const p = prefix.trim().toLowerCase();
			const matches = COMMAND_COMPLETIONS.filter((item) => item.value.startsWith(p));
			return matches.length > 0 ? matches : null;
		},
		handler: async (args, ctx) => {
			await runCopyBlock(ctx, parseCopyBlockArgs(args));
		},
	});

	pi.registerShortcut("alt+c", {
		description: "Copy blockquote or code block (home-row hint picker)",
		handler: async (ctx) => {
			await runCopyBlock(ctx, { scope: "all", filter: "all" });
		},
	});
}
