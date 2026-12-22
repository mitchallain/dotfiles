/**
 * Handoff extension
 *
 * /handoff              — model writes/updates HANDOFF.md → new session → submits prompt to read it
 * /handoff <goal>       — same, extracting deep context for <goal> and steering the new session toward it
 */

import type { ExtensionAPI } from "@earendil-works/pi-coding-agent";
import { readFileSync, statSync } from "node:fs";
import { join } from "node:path";

export function buildHandoffWritePrompt(opts: {
	goal: string;
	hasExisting: boolean;
}): string {
	const action = opts.hasExisting
		? "Update HANDOFF.md in the current directory (read the existing file first if you haven't in this session so you preserve still-relevant context from prior sessions)."
		: "Write HANDOFF.md in the current directory for this session.";

	const focusClause = opts.goal
		? `The next session's goal will be: "${opts.goal}". Keep the full record of completed work, key decisions/gotchas, and current repo/git state, and extract especially thorough context for that goal (exact files/symbols, findings, constraints, commands, and dead ends to avoid), framing Next Steps around it.`
		: "Be thorough — cover completed work, key decisions/gotchas, current repo/git state, and clear next steps so a fresh session can pick right up.";

	return `${action} ${focusClause} End HANDOFF.md with a \`## Next Session Prompt\` section containing a concise 1-3 sentence opening prompt (mentioning HANDOFF.md) to launch the next session directly. Write the file directly without asking for confirmation.`;
}

export function extractNextSessionPrompt(handoffContent: string): string | null {
	const headingMatch = /^#{2,3}\s+Next Session Prompt\s*$/im.exec(handoffContent);
	if (!headingMatch) return null;

	const afterHeading = handoffContent.slice(headingMatch.index + headingMatch[0].length);
	const nextHeadingIdx = afterHeading.search(/^#{1,3}\s+/m);
	let section = (nextHeadingIdx >= 0 ? afterHeading.slice(0, nextHeadingIdx) : afterHeading).trim();
	if (!section) return null;

	// Unwrap a single fenced code block if the model wrapped the prompt in backticks/tildes.
	const fenceMatch = /^(`{3,}|~{3,})[^\n]*\n([\s\S]*?)\n\1\s*$/.exec(section);
	if (fenceMatch) {
		section = fenceMatch[2].trim();
	}

	// Strip blockquote prefixes if the model formatted the prompt as a quote.
	const lines = section.split(/\r?\n/);
	if (lines.length > 0 && lines.every((line) => /^\s*>/.test(line) || line.trim() === "")) {
		section = lines.map((line) => line.replace(/^\s*>\s?/, "")).join("\n").trim();
	}

	if (!section) return null;
	if (!/\bHANDOFF\.md\b/i.test(section)) {
		return `Read HANDOFF.md in the current directory. ${section}`;
	}
	return section;
}

export function buildHandoffReadPrompt(goal: string, handoffContent?: string): string {
	const extracted = handoffContent ? extractNextSessionPrompt(handoffContent) : null;
	if (extracted) return extracted;
	return goal
		? `Read HANDOFF.md in the current directory for context from the previous session, then focus on: ${goal}`
		: "Read HANDOFF.md in the current directory. It contains the full context from the previous session. Continue from where we left off.";
}

export default function (pi: ExtensionAPI) {
	pi.registerCommand("handoff", {
		description: "Write HANDOFF.md, new session, read it",
		handler: async (args, ctx) => {
			if (!ctx.hasUI) {
				ctx.ui.notify("handoff requires interactive mode", "error");
				return;
			}

			if (ctx.isIdle && !ctx.isIdle()) {
				ctx.ui.notify(
					"Wait for the current response to finish before running /handoff",
					"warning",
				);
				return;
			}

			const initialBranch = ctx.sessionManager.getBranch?.() ?? [];
			const hasConversation = initialBranch.some(
				(entry) =>
					entry.type === "message" ||
					entry.type === "compaction" ||
					entry.type === "branch_summary",
			);
			if (!hasConversation) {
				ctx.ui.notify("No conversation to hand off", "warning");
				return;
			}

			const goal = args.trim();
			const handoffPath = join(ctx.cwd, "HANDOFF.md");

			let prevMtimeMs: number | null = null;
			let prevContent: string | null = null;
			try {
				const st = statSync(handoffPath);
				if (st.isFile()) {
					prevMtimeMs = st.mtimeMs;
					prevContent = readFileSync(handoffPath, "utf8");
				}
			} catch {
				// No pre-existing HANDOFF.md.
			}

			// Step 1: Subscribe before sending so synchronous settles cannot race.
			let unsubSettled = () => {};
			const settledPromise = new Promise<{ aborted: boolean }>((resolve) => {
				unsubSettled = pi.on("agent_settled", async (event) => {
					unsubSettled();
					resolve({ aborted: Boolean(event?.aborted) });
				});
			});

			try {
				pi.sendUserMessage(
					buildHandoffWritePrompt({
						goal,
						hasExisting: prevContent !== null,
					}),
				);
			} catch (err) {
				unsubSettled();
				const detail = err instanceof Error ? `: ${err.message}` : "";
				ctx.ui.notify(`Handoff failed to start${detail}`, "error");
				return;
			}

			// Step 2: Wait for the model to finish
			const settled = await settledPromise;

			let lastStopReason: string | undefined;
			const branch = ctx.sessionManager.getBranch?.() ?? [];
			for (let i = branch.length - 1; i >= 0; i--) {
				const entry = branch[i];
				if (entry.type === "message" && entry.message.role === "assistant") {
					lastStopReason = entry.message.stopReason;
					break;
				}
			}

			if (settled.aborted || lastStopReason === "aborted") {
				ctx.ui.notify("Handoff cancelled", "info");
				return;
			}
			if (lastStopReason === "error") {
				ctx.ui.notify("Handoff failed — model returned an error", "error");
				return;
			}

			// Step 3: Verify HANDOFF.md exists, is non-empty, and was freshly written/updated
			let stat = null;
			let currentContent = "";
			try {
				const st = statSync(handoffPath);
				if (st.isFile()) {
					stat = st;
					currentContent = readFileSync(handoffPath, "utf8");
				}
			} catch {
				stat = null;
			}

			if (!stat || currentContent.trim().length === 0) {
				ctx.ui.notify(
					"Model didn't write HANDOFF.md — try again",
					"warning",
				);
				return;
			}

			if (prevMtimeMs !== null && stat.mtimeMs <= prevMtimeMs && currentContent === prevContent) {
				ctx.ui.notify(
					"Model didn't update HANDOFF.md — try again",
					"warning",
				);
				return;
			}

			// Step 4: New session — submit the read prompt directly via the
			// replacement session context (outer `pi` is stale after replacement).
			const currentSessionFile = ctx.sessionManager.getSessionFile();
			const readPrompt = buildHandoffReadPrompt(goal, currentContent);

			const newSessionResult = await ctx.newSession({
				parentSession: currentSessionFile,
				withSession: async (replacementCtx) => {
					try {
						await replacementCtx.sendUserMessage(readPrompt);
					} catch (err) {
						replacementCtx.ui.setEditorText(readPrompt);
						const detail = err instanceof Error ? `: ${err.message}` : "";
						replacementCtx.ui.notify(
							`Handoff prompt failed to submit${detail} — press Enter to retry`,
							"error",
						);
					}
				},
			});

			if (newSessionResult?.cancelled) {
				ctx.ui.notify("New session cancelled", "info");
			}
		},
	});
}
