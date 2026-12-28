import assert from "node:assert/strict";
import test from "node:test";

import modeExtension, {
	LOOP_MODE_PROMPT,
	MODE_ENTRY_TYPE,
	MODE_SET_EVENT,
	NORMAL_MODE_PROMPT,
	parseModeArg,
	restoreModeFromBranch,
} from "../mode.ts";

function makeModeHarness(initialBranch: any[] = []) {
	const handlers = new Map<string, (...args: any[]) => any>();
	const eventListeners = new Map<string, Set<(data: unknown) => void>>();
	let commandHandler: any;
	const entries: Array<{ customType: string; data: unknown }> = [];
	const statuses = new Map<string, string | undefined>();
	const notices: Array<{ msg: string; level: string }> = [];

	const pi = {
		on(event: string, fn: (...args: any[]) => any) {
			handlers.set(event, fn);
		},
		events: {
			on(name: string, fn: (data: unknown) => void) {
				let set = eventListeners.get(name);
				if (!set) {
					set = new Set();
					eventListeners.set(name, set);
				}
				set.add(fn);
			},
			emit(name: string, data: unknown) {
				for (const fn of eventListeners.get(name) ?? []) {
					fn(data);
				}
			},
		},
		appendEntry(customType: string, data: unknown) {
			entries.push({ customType, data });
		},
		registerCommand(name: string, spec: any) {
			if (name === "mode") commandHandler = spec.handler;
		},
	} as any;

	const ctx = {
		hasUI: true,
		sessionManager: {
			getBranch: () => initialBranch,
		},
		ui: {
			theme: { fg: (_color: string, text: string) => text },
			notify(msg: string, level: string) {
				notices.push({ msg, level });
			},
			setStatus(key: string, text: string | undefined) {
				statuses.set(key, text);
			},
		},
	} as any;

	modeExtension(pi);

	return {
		ctx,
		pi,
		entries,
		statuses,
		notices,
		startSession: () => handlers.get("session_start")?.({}, ctx),
		shutdownSession: () => handlers.get("session_shutdown")?.({}, ctx),
		beforeAgentStart: () => {
			const event = { systemPromptOptions: { sections: {} as Record<string, string> } };
			handlers.get("before_agent_start")?.(event, ctx);
			return event.systemPromptOptions.sections.mode;
		},
		runMode: (args: string) => commandHandler(args, ctx),
		emitModeSet: (mode: string, source?: string) => pi.events.emit(MODE_SET_EVENT, { mode, source }),
	};
}

test("parseModeArg accepts normal and loop case-insensitively", () => {
	assert.equal(parseModeArg("normal"), "normal");
	assert.equal(parseModeArg(" LOOP "), "loop");
	assert.equal(parseModeArg("invalid"), null);
});

test("defaults to normal mode prompt and switches cleanly via /mode", async () => {
	const h = makeModeHarness();
	h.startSession();
	assert.equal(h.beforeAgentStart(), NORMAL_MODE_PROMPT);
	assert.equal(h.statuses.get("mode"), undefined);

	await h.runMode("loop");
	assert.equal(h.beforeAgentStart(), LOOP_MODE_PROMPT);
	assert.equal(h.statuses.get("mode"), "mode: loop");
	assert.equal(h.entries.length, 1);
	assert.equal(h.entries[0].customType, MODE_ENTRY_TYPE);

	await h.runMode("normal");
	assert.equal(h.beforeAgentStart(), NORMAL_MODE_PROMPT);
	assert.equal(h.statuses.get("mode"), undefined);
});

test("mode:set from loop extension omits redundant footer status and survives load-order races", () => {
	const h = makeModeHarness();
	// Simulate loop extension emitting mode:set BEFORE mode.ts receives session_start
	h.emitModeSet("loop", "loop");
	h.startSession();

	assert.equal(h.beforeAgentStart(), LOOP_MODE_PROMPT);
	assert.equal(h.statuses.get("mode"), undefined);

	h.emitModeSet("normal", "loop");
	assert.equal(h.beforeAgentStart(), NORMAL_MODE_PROMPT);
});

test("LOOP_MODE_PROMPT defaults to no git push while deferring to the loop goal/prompt", () => {
	assert.match(LOOP_MODE_PROMPT, /By default, do not run `git push`/);
	assert.match(LOOP_MODE_PROMPT, /unless explicitly instructed by the loop goal\/prompt/);
});

test("restores persisted mode from session branch on session_start", () => {
	const branch = [{ type: "custom", customType: MODE_ENTRY_TYPE, data: { mode: "loop" } }];
	assert.equal(restoreModeFromBranch(branch as any), "loop");

	const h = makeModeHarness(branch);
	h.startSession();
	assert.equal(h.beforeAgentStart(), LOOP_MODE_PROMPT);
	assert.equal(h.statuses.get("mode"), "mode: loop");
});
