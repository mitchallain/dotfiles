/**
 * Handoff extension
 *
 * /handoff              — model writes HANDOFF.md → new session → editor pre-filled to read it
 * /handoff <goal>       — same, with a focus for the new session
 */

import type { ExtensionAPI } from "@earendil-works/pi-coding-agent";
import { readFileSync, statSync } from "node:fs";
import { join } from "node:path";

export default function (pi: ExtensionAPI) {
	pi.registerCommand("handoff", {
		description: "Write HANDOFF.md, new session, read it",
		handler: async (args, ctx) => {
			if (!ctx.hasUI) {
				ctx.ui.notify("handoff requires interactive mode", "error");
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
			const settledPromise = new Promise<{ aborted: boolean }>((resolve) => {
				const unsub = pi.on("agent_settled", async (event) => {
					unsub();
					resolve({ aborted: Boolean(event?.aborted) });
				});
			});

			pi.sendUserMessage(
				"Write a HANDOFF.md for this session. Be thorough — it will be used to begin a fresh session.",
			);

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

			// Step 4: New session — pre-fill editor (pi is stale after replacement,
			// so we can't sendUserMessage — just set editor text for one Enter)
			const currentSessionFile = ctx.sessionManager.getSessionFile();
			const readPrompt = `Read HANDOFF.md in the current directory. It contains the full context from the previous session. Continue from where we left off.${goal ? ` Focus on: ${goal}` : ""}`;

			await ctx.newSession({
				parentSession: currentSessionFile,
				withSession: async (replacementCtx) => {
					replacementCtx.ui.setEditorText(readPrompt);
					replacementCtx.ui.notify(
						"HANDOFF.md ready — press Enter to continue",
						"info",
					);
				},
			});
		},
	});
}
