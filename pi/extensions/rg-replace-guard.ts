/**
 * rg-replace-guard — deterministically block the ripgrep `-r` footgun.
 *
 * Problem
 * -------
 * Out of `grep` muscle memory it's easy to write `rg -rn 'pat'` intending
 * `-r` = "recursive". In ripgrep `-r` is `--replace`, so `-rn` parses as
 * "replace every match with the literal `n`". ripgrep already recurses by
 * default, so the `-r` does nothing useful — instead every match in the
 * OUTPUT is rewritten to the bundled letters (`n`, `l`, `i`, ...). It does
 * NOT modify files on disk, but it silently corrupts your search results and
 * wastes a turn. Same trap with `-rl`, `-ri`, `-rc`, `-nr`, etc.
 *
 * A CLAUDE.md note asks the model to avoid this, but that's advisory. This
 * extension makes it deterministic: the `tool_call` event fires before bash
 * runs, so we can inspect the command and block it with an explanatory reason
 * the model sees and can self-correct from — no human in the loop.
 *
 * Scope
 * -----
 * Only bundled short-flag clusters that pair `r` (=--replace) with other
 * short flags are blocked, e.g. `-rn`, `-rl`, `-ri`, `-rc`, `-nr`, `-rin`.
 * A lone `-r <value>` and the explicit long form `--replace=...` are treated
 * as intentional and pass through untouched. Detection is scoped per shell
 * segment so a legitimate `sed -rn ...` piped after an `rg` is not flagged.
 *
 * Override
 * --------
 * Set `RG_REPLACE_OK=1` in the environment, or include the marker
 * `rg-replace-ok` anywhere in the command, to bypass the guard for a genuine
 * bundled-replace invocation.
 *
 * Autofix (opt-in)
 * ----------------
 * Set `RG_AUTOFIX=1` to have the guard rewrite the command instead of
 * blocking it: the accidental `r` is stripped from the bundled cluster
 * (`-rn`→`-n`, `-nr`→`-n`, `-rl`→`-l`, `-rin`→`-in`) and the corrected
 * command runs, with a `ctx.ui.notify` so the correction is visible. The
 * rewrite is whole-token and whitespace-preserving, and only touches flag
 * tokens after an `rg`/`ripgrep` in the same shell segment. A full bypass
 * (`RG_REPLACE_OK` / `rg-replace-ok`) still runs the command exactly as typed.
 */

import type { BashToolCallEvent, ExtensionAPI, ToolCallEvent } from "@earendil-works/pi-coding-agent";

const RG_NAMES = new Set(["rg", "ripgrep"]);
const BYPASS_MARKER = "rg-replace-ok";

/** Short options in ripgrep that consume a value (either attached or next token). */
const RG_SHORT_OPTS_WITH_ARG = new Set([
	"e",
	"f",
	"E",
	"m",
	"j",
	"g",
	"d",
	"t",
	"T",
	"A",
	"B",
	"C",
	"M",
	"r",
]);

/** Long options in ripgrep that consume the next token when not passed with `=`. */
const RG_LONG_OPTS_WITH_ARG = new Set([
	"--regexp",
	"--file",
	"--pre",
	"--pre-glob",
	"--dfa-size-limit",
	"--encoding",
	"--engine",
	"--max-count",
	"--regex-size-limit",
	"--threads",
	"--glob",
	"--iglob",
	"--ignore-file",
	"--max-depth",
	"--max-filesize",
	"--type",
	"--type-not",
	"--type-add",
	"--type-clear",
	"--after-context",
	"--before-context",
	"--color",
	"--colors",
	"--context",
	"--context-separator",
	"--field-context-separator",
	"--field-match-separator",
	"--hostname-bin",
	"--hyperlink-format",
	"--max-columns",
	"--path-separator",
	"--replace",
	"--sort",
	"--sortr",
	"--generate",
]);

const ENV_OPTS_WITH_ARG = new Set(["-u", "-C", "-S", "--unset", "--chdir", "--split-string"]);
const SUDO_OPTS_WITH_ARG = new Set([
	"-u",
	"--user",
	"-g",
	"--group",
	"-C",
	"--close-from",
	"-D",
	"--chdir",
	"-R",
	"--chroot",
	"-T",
	"--command-timeout",
	"-h",
	"--host",
	"-p",
	"--prompt",
	"-r",
	"--role",
	"-t",
	"--type",
	"-U",
	"--other-user",
]);
const XARGS_OPTS_WITH_ARG = new Set([
	"-I",
	"-J",
	"-L",
	"-n",
	"-P",
	"-s",
	"-d",
	"-a",
	"-E",
	"--replace",
	"--max-lines",
	"--max-args",
	"--max-procs",
	"--max-chars",
	"--delimiter",
	"--arg-file",
	"--eof",
]);

interface ShellToken {
	raw: string;
	value: string;
	start: number;
	end: number;
	quoted: boolean;
	isRedirect?: boolean;
	redirectNeedsTarget?: boolean;
}

function isBashToolCall(event: ToolCallEvent): event is BashToolCallEvent {
	return event.toolName === "bash";
}

/** Strip every lowercase `r` (=--replace) from a bundled short-flag cluster. */
function stripReplaceFlag(cluster: string): string {
	return "-" + cluster.slice(1).replace(/r/g, "");
}

/** Strip a leading path so `/usr/bin/rg` compares equal to `rg`. */
function basename(value: string): string {
	return value.split("/").pop() ?? value;
}

const REDIRECT_OPS = ["<<<", "<<-", ">>", ">&", "<&", "<>", ">|", "<<", "&>>", "&>", ">", "<"];

function matchRedirectOp(command: string, index: number): string | null {
	for (const op of REDIRECT_OPS) {
		if (command.startsWith(op, index)) return op;
	}
	return null;
}

/**
 * Tokenize a shell command into top-level command segments while preserving
 * exact source spans (`start`/`end`) for in-place autofix rewrites.
 *
 * Respects single quotes, double quotes, backslash escapes (including `\\\n`
 * line continuations), `#` comments, I/O redirections (`2>&1`, `>/dev/null`),
 * and command separators (`;`, `|`, `||`, `&`, `&&`, `\n`, `(`, `)`, `` ` ``).
 */
function tokenizeSegments(command: string): ShellToken[][] {
	const segments: ShellToken[][] = [];
	let currentSegment: ShellToken[] = [];

	let inToken = false;
	let tokenStart = 0;
	let value = "";
	let quoted = false;

	const flushToken = (end: number) => {
		if (!inToken) return;
		currentSegment.push({
			raw: command.slice(tokenStart, end),
			value,
			start: tokenStart,
			end,
			quoted,
		});
		inToken = false;
		value = "";
		quoted = false;
	};

	const flushSegment = (end: number) => {
		flushToken(end);
		if (currentSegment.length > 0) {
			const cleaned: ShellToken[] = [];
			for (let k = 0; k < currentSegment.length; k++) {
				const tok = currentSegment[k];
				if (tok.isRedirect) continue;
				if (tok.redirectNeedsTarget) {
					k += 1; // also skip the target filename/fd token
					continue;
				}
				cleaned.push(tok);
			}
			if (cleaned.length > 0) segments.push(cleaned);
			currentSegment = [];
		}
	};

	let i = 0;
	while (i < command.length) {
		const ch = command[i];

		// Unquoted backslash-newline is a shell line continuation.
		if (ch === "\\" && command[i + 1] === "\n") {
			i += 2;
			continue;
		}

		if (!inToken) {
			if (ch === " " || ch === "\t" || ch === "\r") {
				i += 1;
				continue;
			}
			if (ch === "#") {
				while (i < command.length && command[i] !== "\n") i += 1;
				continue;
			}
		}

		// Redirections: optional unquoted fd digits at token start followed by `<`/`>` op,
		// or `&>` / `&>>` when starting a new token.
		const canStartRedirect =
			(!inToken && (ch === "<" || ch === ">" || (ch === "&" && command[i + 1] === ">"))) ||
			(inToken && !quoted && /^\d+$/.test(value) && (ch === "<" || ch === ">"));
		if (canStartRedirect) {
			const op = matchRedirectOp(command, i);
			if (op) {
				const redirStart = inToken ? tokenStart : i;
				inToken = false;
				value = "";
				quoted = false;
				i += op.length;
				// Read any attached redirect target (e.g. `2>&1`, `>/dev/null`).
				const targetStart = i;
				while (i < command.length) {
					const tc = command[i];
					if (
						tc === " " ||
						tc === "\t" ||
						tc === "\r" ||
						tc === "\n" ||
						tc === ";" ||
						tc === "|" ||
						tc === "&" ||
						tc === "(" ||
						tc === ")" ||
						tc === "`" ||
						tc === "<" ||
						tc === ">"
					) {
						break;
					}
					if (tc === "'") {
						i += 1;
						while (i < command.length && command[i] !== "'") i += 1;
						if (i < command.length) i += 1;
					} else if (tc === '"') {
						i += 1;
						while (i < command.length && command[i] !== '"') {
							if (command[i] === "\\" && i + 1 < command.length) i += 2;
							else i += 1;
						}
						if (i < command.length) i += 1;
					} else if (tc === "\\" && i + 1 < command.length) {
						i += 2;
					} else {
						i += 1;
					}
				}
				const hasAttachedTarget = i > targetStart;
				currentSegment.push({
					raw: command.slice(redirStart, i),
					value: command.slice(redirStart, i),
					start: redirStart,
					end: i,
					quoted: false,
					isRedirect: hasAttachedTarget,
					redirectNeedsTarget: !hasAttachedTarget,
				});
				continue;
			}
		}

		// Segment separators outside quotes.
		if (ch === "\n" || ch === ";" || ch === "(" || ch === ")" || ch === "`") {
			flushSegment(i);
			i += 1;
			continue;
		}
		if (ch === "|") {
			flushSegment(i);
			i += command[i + 1] === "|" ? 2 : 1;
			continue;
		}
		if (ch === "&") {
			flushSegment(i);
			i += command[i + 1] === "&" ? 2 : 1;
			continue;
		}

		// Horizontal whitespace ends the current token.
		if (ch === " " || ch === "\t" || ch === "\r") {
			flushToken(i);
			i += 1;
			continue;
		}

		if (ch === "'") {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			i += 1;
			while (i < command.length && command[i] !== "'") {
				value += command[i];
				i += 1;
			}
			if (i < command.length) i += 1;
			continue;
		}

		if (ch === '"') {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			i += 1;
			while (i < command.length && command[i] !== '"') {
				if (command[i] === "\\" && i + 1 < command.length) {
					const next = command[i + 1];
					if (next === "\n") {
						i += 2;
					} else if (next === '"' || next === "\\" || next === "$" || next === "`") {
						value += next;
						i += 2;
					} else {
						value += command[i];
						i += 1;
					}
				} else {
					value += command[i];
					i += 1;
				}
			}
			if (i < command.length) i += 1;
			continue;
		}

		if (ch === "\\") {
			if (!inToken) {
				inToken = true;
				tokenStart = i;
			}
			quoted = true;
			if (i + 1 < command.length) {
				value += command[i + 1];
				i += 2;
			} else {
				value += "\\";
				i += 1;
			}
			continue;
		}

		if (!inToken) {
			inToken = true;
			tokenStart = i;
		}
		value += ch;
		i += 1;
	}

	flushSegment(command.length);
	return segments;
}

function isEnvAssignment(token: ShellToken): boolean {
	return !token.quoted && /^[A-Za-z_][A-Za-z0-9_]*=/.test(token.value);
}

/**
 * Find the index of the actual executed command token in `tokens`, skipping
 * leading `VAR=val` assignments and transparent command wrappers (`env`,
 * `sudo`, `command`, `nohup`, `nice`, `timeout`, `stdbuf`, `xargs`, etc.).
 * Returns `-1` when no command is executed (e.g. `command -v rg`).
 */
function findCommandIndex(tokens: ShellToken[]): number {
	let idx = 0;
	while (idx < tokens.length) {
		if (isEnvAssignment(tokens[idx])) {
			idx += 1;
			continue;
		}

		const cmd = basename(tokens[idx].value);

		if (cmd === "env") {
			idx += 1;
			while (idx < tokens.length) {
				const tok = tokens[idx];
				const v = tok.value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (isEnvAssignment(tok)) {
					idx += 1;
					continue;
				}
				if (ENV_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "sudo") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (SUDO_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "command") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v.startsWith("-") && v !== "-") {
					// `command -v rg` / `command -V rg` only looks up `rg`, never runs it.
					if (/^-[A-Za-z]*[vV]/.test(v)) return -1;
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "builtin" || cmd === "exec" || cmd === "nohup" || cmd === "time") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (cmd === "exec" && v === "-a") {
					idx += 2;
					continue;
				}
				if (cmd === "time" && (v === "-f" || v === "-o" || v === "--format" || v === "--output")) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "nice") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-n" || v === "--adjustment") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "timeout") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-k" || v === "-s" || v === "--kill-after" || v === "--signal") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			idx += 1; // skip mandatory DURATION argument
			continue;
		}

		if (cmd === "stdbuf") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (v === "-i" || v === "-o" || v === "-e" || v === "--input" || v === "--output" || v === "--error") {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		if (cmd === "xargs") {
			idx += 1;
			while (idx < tokens.length) {
				const v = tokens[idx].value;
				if (v === "--") {
					idx += 1;
					break;
				}
				if (XARGS_OPTS_WITH_ARG.has(v)) {
					idx += 2;
					continue;
				}
				if (v.startsWith("-") && v !== "-") {
					idx += 1;
					continue;
				}
				break;
			}
			continue;
		}

		return idx;
	}
	return -1;
}

/**
 * Scan all segments of `command` and return every offending short-flag cluster
 * token passed to an `rg`/`ripgrep` command.
 */
function findOffendingTokens(command: string): ShellToken[] {
	const hits: ShellToken[] = [];

	for (const segment of tokenizeSegments(command)) {
		const cmdIdx = findCommandIndex(segment);
		if (cmdIdx < 0 || !RG_NAMES.has(basename(segment[cmdIdx].value))) continue;

		let expectingArg = false;
		for (let i = cmdIdx + 1; i < segment.length; i++) {
			const tok = segment[i];
			const val = tok.value;

			if (expectingArg) {
				expectingArg = false;
				continue;
			}
			if (val === "--") {
				break; // everything after `--` is positional
			}
			if (val.startsWith("--")) {
				if (!val.includes("=") && RG_LONG_OPTS_WITH_ARG.has(val)) {
					expectingArg = true;
				}
				continue;
			}
			if (!val.startsWith("-") || val === "-") {
				continue;
			}

			const chars = val.slice(1);
			if (chars.length === 1) {
				if (RG_SHORT_OPTS_WITH_ARG.has(chars)) {
					expectingArg = true;
				}
				continue;
			}

			// Bundled short-flag cluster (2+ flag characters).
			if (!/^[A-Za-z0.]{2,}$/.test(chars)) continue;

			for (let k = 0; k < chars.length; k++) {
				const ch = chars[k];
				if (ch === "r") {
					// Only flag clusters that bundle `r` with at least one other short flag
					// (so `-rr` = `-r r` is treated as intentional replacement and never stripped to `-`).
					if (chars.replace(/r/g, "").length > 0) {
						hits.push(tok);
					}
					break;
				}
				if (RG_SHORT_OPTS_WITH_ARG.has(ch)) {
					// An option-taking flag before `r` (e.g. `-tr`, `-er`, `-gr`, `-A2`)
					// consumes the rest of the cluster (or the next token if last).
					if (k === chars.length - 1) {
						expectingArg = true;
					}
					break;
				}
			}
		}
	}

	return hits;
}

/**
 * Return the first offending flag token in a command, or null. A cluster is
 * only flagged when passed in option position to an `rg`/`ripgrep` command.
 */
export function findRgReplaceFootgun(command: string): string | null {
	const hits = findOffendingTokens(command);
	return hits.length > 0 ? hits[0].value : null;
}

/**
 * Rewrite a command that trips the footgun by stripping the accidental `r`
 * from every offending bundled cluster passed to `rg`/`ripgrep`. Returns the
 * fixed command plus the list of `original -> fixed` flag rewrites, or null if
 * nothing was rewritten.
 */
export function fixRgReplaceFootgun(
	command: string,
): { command: string; rewrites: Array<{ from: string; to: string }> } | null {
	const hits = findOffendingTokens(command);
	if (hits.length === 0) return null;

	const rewrites: Array<{ from: string; to: string }> = [];
	let out = "";
	let cursor = 0;
	for (const hit of hits) {
		const fixed = stripReplaceFlag(hit.value);
		rewrites.push({ from: hit.raw, to: fixed });
		out += command.slice(cursor, hit.start) + fixed;
		cursor = hit.end;
	}
	out += command.slice(cursor);
	return { command: out, rewrites };
}

export default function rgReplaceGuard(pi: ExtensionAPI) {
	pi.on("tool_call", (event, ctx) => {
		if (!isBashToolCall(event)) return;

		const command = event.input.command;
		if (!command) return;

		if (process.env.RG_REPLACE_OK || command.includes(BYPASS_MARKER)) return;

		const offending = findRgReplaceFootgun(command);
		if (!offending) return;

		// Opt-in autofix: rewrite the command in place instead of blocking.
		if (process.env.RG_AUTOFIX) {
			const fix = fixRgReplaceFootgun(command);
			if (fix) {
				event.input.command = fix.command;
				const summary = fix.rewrites.map((r) => `${r.from} \u2192 ${r.to}`).join(", ");
				ctx?.ui?.notify?.(`rg-replace-guard: autofixed ${summary}`, "warning");
				return; // let the corrected command run
			}
		}

		const suffix = offending.slice(1).replace(/^.*r/, ""); // letters after `r`
		const replacementNote = suffix
			? `would replace every match with "${suffix}" in the output`
			: "replaces every match with the bundled letters in the output";

		return {
			block: true,
			reason:
				`Blocked \`${offending}\`: in ripgrep \`-r\` is \`--replace\`, not "recursive" ` +
				`(that's grep muscle memory). \`${offending}\` ${replacementNote}; ripgrep already ` +
				`recurses by default, so this silently corrupts your search results. ` +
				`Fix: drop the \`-r\` (e.g. \`rg -n 'pat'\`). If you truly want replacement, ` +
				`use the explicit long form \`rg --replace='...' 'pat'\`, or add the marker ` +
				`\`# ${BYPASS_MARKER}\` / set RG_REPLACE_OK=1 to bypass this guard. ` +
				`(Set RG_AUTOFIX=1 to auto-strip the \`-r\` instead of blocking.)`,
		};
	});
}
