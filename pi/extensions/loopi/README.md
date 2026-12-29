# loopi — Context-aware multi-session relay

A Pi extension that automates disk-backed session wrap-up and fresh 0-token
session handoffs via `ctx.newSession({ setup, withSession })`, with two-stage
context awareness and outer safety caps.

Instead of parsing a rigid plan format, the model reads `PLAN.md` / `DESIGN.md`
/ `HANDOFF.md` directly and chooses each session's unit of work, while the
extension enforces context thresholds, loop budgets, post-session checks, and
baton-passing.

## Usage

```
/loopi <goal> [flags]
/loopi status
/loopi pause
/loopi resume [note]
/loopi stop [--now]
```

Examples:

```
/loopi "Work through @PLAN.md one phase per session" --max 8 --max-cost $5
/loopi "Migrate callers of foo to bar and keep tests green" --wrap-at 140k --max-time 2h
/loopi "Audit error handling across src/ and write AUDIT.md" --no-commit --max 4
```

### Flags

| Flag | Default | Description |
|---|---|---|
| `--max <N>` | `10` | Max session legs (alias: `--max-legs`) |
| `--max-time <dur>` | `90m` | Wall-clock budget (`45s`, `90m`, `1.5h`, `2h30m`, or `none`) |
| `--max-tokens <N>` | unlimited | Cumulative new-token budget across all legs, excluding cache reads (`500k`, `1.5M`) |
| `--max-cost <USD>` | unlimited | Cumulative USD cost budget across all legs (`5`, `$2.50`); never triggers on models without pricing (pre-flight warns) |
| `--wrap-at <N\|%>` | `160k` | Per-session context wrap-up threshold (`160k` or `75%`) |
| `--retries <N>` | `2` | In-session retries when post-session checks fail |
| `--no-commit` | commits on | Disable per-session git commit & clean-tree checks |

## How it works

1. **Pre-flight confirmation:** Refuses to start while tracked files have
   uncommitted changes, so your edits never end up in the loop's commits
   (untracked files are fine; `--no-commit` only warns). Then shows a compact
   modal summarizing the goal, budgets, `--wrap-at`, and base git SHA (recorded
   for rollback reference in `HANDOFF.md`).
2. **Two-stage context awareness (`turn_end`, prompt-cache friendly):**
   - **~75% of `--wrap-at`** (default `120k`): injects a one-shot heads-up so
     the model avoids starting a large new subtask and can wrap up at a natural
     boundary.
   - **100% of `--wrap-at`** (default `160k`): repeats the wrap-up directive on
     every continuing turn until the model stops or Pi compacts the context.
     Loopi never aborts for context usage alone. Successful compaction resets
     both context warnings without resetting the loop budgets.
   - **Outer budget hit (`--max-time`, `--max-tokens`, `--max-cost`):** gives
     the model 6 turns to finish the run, with a final warning at 2 turns
     remaining. If the model keeps going, Loopi aborts and pauses the loop.
3. **End-of-session signaling (`loop_signal` tool):**
   - Registered with `defaultActive: false` (0 token overhead outside loops) and
     `terminate: true` (no wasted follow-up turn).
   - `loop_signal({ status: "done", reason? })` — overall goal is finished.
   - `loop_signal({ status: "pause", reason? })` — hit a `[pause]`/`[review]`
     gate or needs human input. Pauses after the same checks as `/loopi pause`.
   - Stopping normally without calling `loop_signal` is an **implicit handoff**
     to the next fresh session.
4. **Post-session sanity checks & baton-pass:**
   - Continuing legs require `HANDOFF.md` to be freshly updated and (unless
     `--no-commit` or outside git) a clean tracked working tree, at least one
     new commit, and untracked `HANDOFF.md` left uncommitted.
   - Missed checks retry in-session up to `--retries`, then pause with
     diagnostics (never auto-discarding work).
   - Active loop metadata (including the current model and thinking level)
     travels across `ctx.newSession({ setup })` as a Pi session custom entry
     (`pi-loop-state`) — no `.git/` writes and no extra state files on disk.
     `HANDOFF.md` stays on disk after termination with the commit log and
     starting `baseSha`.

## Pausing and stopping

| Command | What happens | Resumable |
|---|---|---|
| `Esc` | Interrupts immediately; files are left as they are | Yes |
| `/loopi pause` | The model wraps up, then the loop pauses | Yes |
| `/loopi stop` | The model wraps up, then the loop ends | No |
| `/loopi stop --now` | Aborts and ends the loop; files are left as they are | No |

`pause` and `stop` let the current turn finish, then repeat a wrap-up directive
on every turn until the model settles. No further session starts. If the checks
still fail after `--retries`, the loop pauses and reports what is missing.

`/loopi stop` on a cleanly paused loop ends it at once. On an interrupted loop it
runs the checks and asks the model to wrap up only if they fail.

| Exit | `HANDOFF.md` | Git (unless `--no-commit`) |
|---|---|---|
| Handoff to next session | Updated this session | New commit, no uncommitted tracked files |
| `pause`, `stop`, budget or `--max` reached | Updated this session | No uncommitted tracked files |
| Done in session 2 or later | Updated this session | No uncommitted tracked files |
| Done in session 1 | Not checked | No uncommitted tracked files |
| `Esc`, `stop --now` | Not checked | Not checked |

Every exit restores normal mode, disables `loop_signal`, and freezes the timer.

## HANDOFF.md

Loopi only checks that the file is non-empty and was updated; its format is up to
the model. If it already exists when the loop starts, pre-flight says so, and the
model is told to treat it as background (the loop goal takes priority), keep its
organization and still-relevant content, and correct what the loop made stale.

No backup file is written, but the original text is kept in the first session's
`pi-loop-state` entry:

```bash
jq -rn 'first(inputs | select(.customType == "pi-loop-state")) | .data.handoffPrevContent' <first-session>.jsonl
```

## Statusline & Mode Coordination

- **Statusline:** Publishes live progress via `ctx.ui.setStatus("loop", ...)`,
  rendered on the second row of `pi/extensions/raw-context-footer/index.ts`.
  Total token and cost budgets are shown whenever configured, e.g.:
  - `loop 2/10 · 14m/1h30m · 245k new ($1.82)`
  - `loop 2/10 · 14m/1h30m · 245k/1.0M new · $1.82/$5.00`

  "New" tokens are input + output + cache writes. Cache reads are excluded:
  each tool turn re-reads the whole context, so summing them inflates the total
  many times over. Cost is hidden while it is zero and no `--max-cost` is set.
- **Work mode (`pi/extensions/mode.ts`):** Coordinates via `pi.events`
  (`mode:set`) to switch from `normal` (ask before editing/committing/pushing)
  to `loop` (allow edits and local commits; do not `git push` by default unless
  the loop goal/prompt explicitly asks for it) strictly
  while a loop is running, restoring `normal` on pause, completion, or stop.
  You can also inspect or toggle manually with `/mode [normal|loop]`.

## Files

```
pi/extensions/
├── mode.ts                       # Lightweight normal|loop mode extension (/mode)
├── loopi/
│   ├── core.ts                   # Pure arg/budget/status/check logic (import type only)
│   ├── index.ts                  # Pi extension wiring, loop_signal tool, /loopi command
│   └── README.md                 # This file
├── raw-context-footer/index.ts   # Renders extension statuses on footer row 2
└── __tests__/
    ├── mode.test.ts              # Mode extension unit tests
    └── loopi.test.ts             # Core + relay lifecycle integration tests
```

## Testing

```bash
node --test pi/extensions/__tests__/mode.test.ts pi/extensions/__tests__/loopi.test.ts
```

## Activating

`~/.pi/agent/extensions` is symlinked to `~/dotfiles/pi/extensions/`. Run
`/reload` in an active Pi session or start a new session.
