import assert from "node:assert/strict";
import test from "node:test";

import autoContinueExtension, {
	AUTO_CONTINUE_PROMPT,
	AUTO_CONTINUE_WIDGET_KEY,
	classifyAutoContinue,
	findLastBranchAssistant,
	formatCountdownWidget,
	INCOMPLETE_DELAY_MS,
	isEscapeInput,
	isIgnoredTerminalInput,
	isLoopRunningInBranch,
	MAX_AUTO_CONTINUES,
	TRANSIENT_DELAY_MS,
} from "../auto-continue.ts";

function makeHarness(initialBranch: any[] = []) {
	const handlers = new Map<string, (...args: any[]) => any>();
	const sentMessages: string[] = [];
	const notices: Array<{ msg: string; level: string }> = [];
	const widgets = new Map<string, string[] | undefined>();
	const widgetHistory: Array<string[] | undefined> = [];
	const terminalListeners = new Set<(data: string) => unknown>();
	let branch = initialBranch;
	let idle = true;
	let pendingMessages = false;

	const pi = {
		on(event: string, fn: (...args: any[]) => any) {
			handlers.set(event, fn);
		},
		sendUserMessage(content: string) {
			sentMessages.push(content);
		},
	} as any;

	const ctx = {
		mode: "tui",
		hasUI: true,
		isIdle: () => idle,
		hasPendingMessages: () => pendingMessages,
		sessionManager: {
			getBranch: () => branch,
		},
		ui: {
			theme: { fg: (_color: string, text: string) => text },
			notify(msg: string, level: string) {
				notices.push({ msg, level });
			},
			setWidget(key: string, lines: string[] | undefined) {
				widgets.set(key, lines);
				if (key === AUTO_CONTINUE_WIDGET_KEY) {
					widgetHistory.push(lines);
				}
			},
			onTerminalInput(fn: (data: string) => unknown) {
				terminalListeners.add(fn);
				return () => {
					terminalListeners.delete(fn);
				};
			},
		},
	} as any;

	autoContinueExtension(pi);

	return {
		ctx,
		pi,
		sentMessages,
		notices,
		widgets,
		widgetHistory,
		terminalListeners,
		setBranch(next: any[]) {
			branch = next;
		},
		setIdle(v: boolean) {
			idle = v;
		},
		setPendingMessages(v: boolean) {
			pendingMessages = v;
		},
		startSession: () => handlers.get("session_start")?.({}, ctx),
		shutdownSession: () => handlers.get("session_shutdown")?.({}, ctx),
		agentStart: () => handlers.get("agent_start")?.({}, ctx),
		agentSettled: (event: any = {}) => handlers.get("agent_settled")?.(event, ctx),
		input: (event: any) => handlers.get("input")?.(event, ctx),
		emitTerminalInput(data: string) {
			let result: unknown;
			for (const fn of [...terminalListeners]) {
				result = fn(data);
			}
			return result;
		},
	};
}

function assistantEntry(id: string, stopReason: string, errorMessage?: string) {
	return {
		type: "message",
		id,
		message: {
			role: "assistant",
			stopReason,
			...(errorMessage !== undefined ? { errorMessage } : {}),
		},
	};
}

test("classifyAutoContinue handles length, incomplete, and transient errors", () => {
	assert.deepEqual(classifyAutoContinue({ role: "assistant", stopReason: "length" }), {
		kind: "length",
		delayMs: 0,
		reason: "Response hit max output tokens",
	});

	assert.deepEqual(
		classifyAutoContinue({
			role: "assistant",
			stopReason: "error",
			errorMessage: "Response incomplete without a provider reason",
		}),
		{
			kind: "incomplete",
			delayMs: INCOMPLETE_DELAY_MS,
			reason: "Incomplete response from provider",
		},
	);

	const transientSamples = [
		'gateway API error (429): {"type":"RESOURCE_EXHAUSTED","code":"429","message":"Resource exhausted."}',
		'gateway API error (429): {"type":"RESOURCE_EXHAUSTED","code":"429","message":"TPM quota exhausted."}',
		"gateway API error (503): 503 upstream connect error or disconnect/reset before headers",
		'{"type":"error","error":{"type":"api_error","message":"stream serviceUnavailableException: Bedrock is unable to process your request."}}',
		"Internal error encountered.",
		"Request timed out.",
		"Request timed out.: The operation timed out. (23)",
		"Connection error.",
		"Connection error.: getaddrinfo ENOTFOUND api.example.com",
		"Connection error.: ECONNREFUSED: Unable to connect.",
		"The socket connection was closed unexpectedly.",
		"ECONNRESET: The socket connection was closed unexpectedly.",
		"Error reading stream: read tcp 10.0.0.2:53938->198.51.100.10:443: read: connection reset by peer",
	];

	for (const errorMessage of transientSamples) {
		const res = classifyAutoContinue({ role: "assistant", stopReason: "error", errorMessage });
		assert.equal(res?.kind, "transient", `expected transient for: ${errorMessage}`);
		assert.equal(res?.delayMs, TRANSIENT_DELAY_MS);
	}
});

test("classifyAutoContinue rejects aborts, safety/auth/4xx, unknown errors, and normal stops", () => {
	assert.equal(classifyAutoContinue({ role: "assistant", stopReason: "length" }, true), null);
	assert.equal(classifyAutoContinue({ role: "assistant", stopReason: "aborted" }), null);
	assert.equal(classifyAutoContinue({ role: "assistant", stopReason: "stop" }), null);
	assert.equal(classifyAutoContinue({ role: "assistant", stopReason: "toolUse" }), null);
	assert.equal(classifyAutoContinue({ role: "user", stopReason: "error", errorMessage: "429" }), null);

	const blockedSamples = [
		"The operation was aborted.",
		"Request cancelled by client",
		"invalid_prompt: The prompt is blocked due to safety",
		'API key auth failed for provider gateway: Failed to resolve API key for provider "gateway"',
		'gateway API error (400): {"type":"ValidationException","message":"The maximum tokens you requested exceeds the model limit of 65536."}',
		"gateway API error (401): Unauthorized",
		"gateway API error (403): Forbidden",
		"gateway API error (404): Model not found",
		"An unknown error occurred",
		"",
	];

	for (const errorMessage of blockedSamples) {
		const res = classifyAutoContinue({ role: "assistant", stopReason: "error", errorMessage });
		assert.equal(res, null, `expected null for: ${errorMessage}`);
	}
});

test("terminal input helpers ignore focus/mouse sequences and distinguish Escape", () => {
	assert.equal(isIgnoredTerminalInput(""), true);
	assert.equal(isIgnoredTerminalInput("\x1b[I"), true);
	assert.equal(isIgnoredTerminalInput("\x1b[O"), true);
	assert.equal(isIgnoredTerminalInput("\x1b[I\x1b[O"), true);
	assert.equal(isIgnoredTerminalInput("\x1b[<0;12;34M"), true);
	assert.equal(isIgnoredTerminalInput("\x1b[<64;10;5m"), true);

	assert.equal(isIgnoredTerminalInput("\x1b"), false);
	assert.equal(isIgnoredTerminalInput("a"), false);
	assert.equal(isIgnoredTerminalInput("/"), false);

	assert.equal(isEscapeInput("\x1b"), true);
	assert.equal(isEscapeInput("\x1b[27u"), true);
	assert.equal(isEscapeInput("a"), false);
});

test("branch helpers detect last assistant message and active loop state", () => {
	const withTrailingUser = [
		assistantEntry("a1", "error", "Connection error."),
		{ type: "message", id: "u1", message: { role: "user", content: "hello" } },
	] as any;
	assert.equal(findLastBranchAssistant(withTrailingUser), null);

	const withTrailingCustom = [
		assistantEntry("a2", "length"),
		{ type: "custom", customType: "other", data: {} },
	] as any;
	assert.equal(findLastBranchAssistant(withTrailingCustom)?.entryId, "a2");

	assert.equal(
		isLoopRunningInBranch([
			{ type: "custom", customType: "pi-loop-state", data: { status: "running" } },
		] as any),
		true,
	);
	assert.equal(
		isLoopRunningInBranch([
			{ type: "custom", customType: "pi-loop-state", data: { status: "running" } },
			{ type: "custom", customType: "pi-loop-state", data: { status: "paused" } },
		] as any),
		false,
	);
});

test("formatCountdownWidget rounds remaining seconds up", () => {
	assert.equal(
		formatCountdownWidget(1, 3, 59_100, "Rate limited (429)"),
		"Auto-continue (1/3) in 60s — Rate limited (429) · type or press Esc to cancel",
	);
	assert.equal(
		formatCountdownWidget(2, 3, 2500, "Incomplete response from provider"),
		"Auto-continue (2/3) in 3s — Incomplete response from provider · type or press Esc to cancel",
	);
});

test("immediately sends continue on stopReason === length", () => {
	const h = makeHarness([assistantEntry("m1", "length")]);
	h.startSession();
	h.agentSettled();

	assert.deepEqual(h.sentMessages, [AUTO_CONTINUE_PROMPT]);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);
	assert.equal(h.notices.length, 1);
	assert.match(h.notices[0].msg, /Auto-continuing \(1\/3\)/);
});

test("delays 2.5s on incomplete response with widget and clears widget before sending", (t) => {
	t.mock.timers.enable({ apis: ["setTimeout", "setInterval", "Date"] });
	const h = makeHarness([
		assistantEntry("m1", "error", "Response incomplete without a provider reason"),
	]);
	h.startSession();
	h.agentSettled();

	assert.deepEqual(h.sentMessages, []);
	assert.ok(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY)?.[0].includes("in 3s"));

	t.mock.timers.tick(1000);
	assert.deepEqual(h.sentMessages, []);
	assert.ok(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY)?.[0].includes("in 2s"));

	t.mock.timers.tick(INCOMPLETE_DELAY_MS - 1000);
	assert.deepEqual(h.sentMessages, [AUTO_CONTINUE_PROMPT]);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);
	assert.equal(h.terminalListeners.size, 0);
});

test("runs 60s countdown for transient 429 and ignores terminal focus events", (t) => {
	t.mock.timers.enable({ apis: ["setTimeout", "setInterval", "Date"] });
	const h = makeHarness([
		assistantEntry("m1", "error", 'gateway API error (429): {"type":"RESOURCE_EXHAUSTED"}'),
	]);
	h.startSession();
	h.agentSettled();

	assert.ok(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY)?.[0].includes("in 60s"));

	// Switching tmux panes emits focus out/in; must NOT cancel countdown.
	assert.equal(h.emitTerminalInput("\x1b[O"), undefined);
	assert.equal(h.emitTerminalInput("\x1b[I"), undefined);
	assert.equal(h.terminalListeners.size, 1);

	t.mock.timers.tick(30_000);
	assert.deepEqual(h.sentMessages, []);
	assert.ok(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY)?.[0].includes("in 30s"));

	t.mock.timers.tick(30_000);
	assert.deepEqual(h.sentMessages, [AUTO_CONTINUE_PROMPT]);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);
});

test("Esc cancels countdown and consumes key; typing cancels without consuming key", (t) => {
	t.mock.timers.enable({ apis: ["setTimeout", "setInterval", "Date"] });
	const h = makeHarness([assistantEntry("m1", "error", "Connection error.")]);
	h.startSession();
	h.agentSettled();

	// Esc consumes the keypress and cancels.
	const escResult = h.emitTerminalInput("\x1b");
	assert.deepEqual(escResult, { consume: true });
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);
	assert.equal(h.terminalListeners.size, 0);

	t.mock.timers.tick(TRANSIENT_DELAY_MS + 1000);
	assert.deepEqual(h.sentMessages, []);

	// Next error: typing a regular character cancels without consuming it.
	h.setBranch([assistantEntry("m2", "error", "Connection error.")]);
	h.agentSettled();
	const charResult = h.emitTerminalInput("h");
	assert.equal(charResult, undefined);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);

	t.mock.timers.tick(TRANSIENT_DELAY_MS + 1000);
	assert.deepEqual(h.sentMessages, []);
});

test("enforces max 3 consecutive auto-continues and resets on real user input or normal stop", () => {
	const h = makeHarness();
	h.startSession();

	for (let i = 1; i <= MAX_AUTO_CONTINUES; i++) {
		h.setBranch([assistantEntry(`len-${i}`, "length")]);
		h.agentSettled();
	}
	assert.equal(h.sentMessages.length, MAX_AUTO_CONTINUES);

	// 4th consecutive failure must stop and warn.
	h.setBranch([assistantEntry("len-4", "length")]);
	h.agentSettled();
	assert.equal(h.sentMessages.length, MAX_AUTO_CONTINUES);
	assert.match(h.notices.at(-1)?.msg ?? "", /limit reached \(3\/3\)/);

	// Extension-sourced input does NOT reset the counter.
	h.input({ source: "extension", text: "continue" });
	h.setBranch([assistantEntry("len-5", "length")]);
	h.agentSettled();
	assert.equal(h.sentMessages.length, MAX_AUTO_CONTINUES);

	// Real interactive user input resets the counter.
	h.input({ source: "interactive", text: "try again" });
	h.setBranch([assistantEntry("len-6", "length")]);
	h.agentSettled();
	assert.equal(h.sentMessages.length, MAX_AUTO_CONTINUES + 1);

	// Normal assistant stop also resets the counter.
	h.setBranch([assistantEntry("ok-1", "stop")]);
	h.agentSettled();
	for (let i = 1; i <= MAX_AUTO_CONTINUES; i++) {
		h.setBranch([assistantEntry(`len-after-${i}`, "length")]);
		h.agentSettled();
	}
	assert.equal(h.sentMessages.length, MAX_AUTO_CONTINUES * 2 + 1);
});

test("skips auto-continue while /loopi owns the session", () => {
	const h = makeHarness([
		{ type: "custom", customType: "pi-loop-state", data: { status: "running" } },
		assistantEntry("m1", "error", "Response incomplete without a provider reason"),
	]);
	h.startSession();
	h.agentStart();
	// Even if loop already transitioned to paused in the same agent_settled tick:
	h.setBranch([
		{ type: "custom", customType: "pi-loop-state", data: { status: "running" } },
		assistantEntry("m1", "error", "Response incomplete without a provider reason"),
		{ type: "custom", customType: "pi-loop-state", data: { status: "paused" } },
	]);
	h.agentSettled();

	assert.deepEqual(h.sentMessages, []);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);
});

test("cleans up timers, widget, and terminal listener on session_shutdown", (t) => {
	t.mock.timers.enable({ apis: ["setTimeout", "setInterval", "Date"] });
	const h = makeHarness([assistantEntry("m1", "error", "Request timed out.")]);
	h.startSession();
	h.agentSettled();

	assert.equal(h.terminalListeners.size, 1);
	assert.ok(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY));

	h.shutdownSession();
	assert.equal(h.terminalListeners.size, 0);
	assert.equal(h.widgets.get(AUTO_CONTINUE_WIDGET_KEY), undefined);

	t.mock.timers.tick(TRANSIENT_DELAY_MS + 1000);
	assert.deepEqual(h.sentMessages, []);
});
