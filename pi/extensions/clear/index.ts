import type { ExtensionAPI } from "@earendil-works/pi-coding-agent";

export default function (pi: ExtensionAPI) {
	for (const name of ["clear", "c"]) {
		pi.registerCommand(name, {
			description: "Clear the conversation and start a fresh session",
			handler: async (_args, ctx) => {
				await ctx.waitForIdle();
				const result = await ctx.newSession({
					withSession: async (newCtx) => {
						newCtx.ui.notify("Context cleared. Fresh session started.", "info");
					},
				});
				if (result.cancelled) {
					ctx.ui.notify("New session cancelled", "info");
				}
			},
		});
	}
}
