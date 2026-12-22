# loop — Context-aware multi-session relay

A Pi extension that automates disk-backed session wrap-up and fresh 0-token
session handoffs via `ctx.newSession({ setup, withSession })`, with two-stage
context awareness and outer safety caps.

Instead of parsing a rigid plan format, the model reads `PLAN.md` / `DESIGN.md`
/ `HANDOFF.md` directly and chooses each session's unit of work, while the
extension enforces context thresholds, loop budgets, post-session checks, and
baton-passing.

## Usage

```
/loop <goal> [flags]
/loop status
/loop pause
/loop resume [note]
/loop stop
```

Examples:

```
/loop "Work through @PLAN.md one phase per session" --max 8 --max-cost $5
/loop "Migrate callers of foo to bar and keep tests green" --wrap-at 140k --max-time 2h
/loop "Audit error handling across src/ and write AUDIT.md" --no-commit --max 4
```

### Flags

| Flag | Default | Description |
|---|---|---|
| `--max <N>` | `10` | Max session legs (alias: `--max-legs`) |
| `--max-time <dur>` | `90m` | Wall-clock budget (`45s`, `90m`, `1.5h`, `2h30m`, or `none`) |
| `--max-tokens <N>` | unlimited | Cumulative token budget across all legs (`500k`, `1.5M`) |
| `--max-cost <USD>` | unlimited | Cumulative USD cost budget across all legs (`5`, `$2.50`) |
| `--wrap-at <N\|%>` | `160k` | Per-session context wrap-up threshold (`160k` or `75%`) |
| `--retries <N>` | `2` | In-session retries when post-session checks fail |
| `--no-commit` | commits on | Disable per-session git commit & clean-tree checks |

## How it works

1. **Pre-flight confirmation:** Shows a compact modal summarizing the goal,
   budgets, `--wrap-at`, base git SHA (recorded for rollback reference in
   `HANDOFF.md`), and any dirty tracked files.
2. **Two-stage context awareness (`turn_end`, prompt-cache friendly):**
   - **~75% of `--wrap-at`** (default `120k`): injects a one-shot heads-up so
     the model avoids starting a large new subtask and can wrap up at a natural
     boundary.
   - **100% of `--wrap-at`** (default `160k`): injects a firm wrap-up directive
     with a bounded grace window (5 turns / `+40k` tokens). Exceeding the grace
     window aborts and pauses so you can inspect the working tree.
   - **Outer budget hit (`--max-time`, `--max-tokens`, `--max-cost`):** triggers
     the same graceful wrap-up (3-turn grace window), then stops cleanly.
3. **End-of-session signaling (`loop_signal` tool):**
   - Registered with `defaultActive: false` (0 token overhead outside loops) and
     `terminate: true` (no wasted follow-up turn).
   - `loop_signal({ status: "done", reason? })` — overall goal is finished.
   - `loop_signal({ status: "pause", reason? })` — hit a `[pause]`/`[review]`
     gate or needs human input (resume later with `/loop resume [note]`).
   - Stopping normally without calling `loop_signal` is an **implicit handoff**
     to the next fresh session.
4. **Post-session sanity checks & baton-pass:**
   - Continuing legs require `HANDOFF.md` to be freshly updated and (unless
     `--no-commit` or outside git) a clean tracked working tree, at least one
     new commit, and untracked `HANDOFF.md` left uncommitted.
   - Missed checks retry in-session up to `--retries`, then pause with
     diagnostics (never auto-discarding work).
   - Active loop metadata travels across `ctx.newSession({ setup })` as a Pi
     session custom entry (`pi-loop-state`) — no `.git/` writes and no extra
     state files on disk. `HANDOFF.md` stays on disk after termination with the
     commit log and starting `baseSha`.
5. **Human interruption:** Pressing `Esc` mid-session pauses the loop cleanly
   (elapsed timer freezes while paused).

## Statusline & Mode Coordination

- **Statusline:** Publishes live progress via `ctx.ui.setStatus("loop", ...)`,
  rendered on the second row of `pi/extensions/raw-context-footer/index.ts`.
  Total token and cost budgets are shown whenever configured, e.g.:
  - `loop 2/10 · 14m/1h30m · 245k ($1.82)`
  - `loop 2/10 · 14m/1h30m · 245k/1.0M · $1.82/$5.00`
- **Work mode (`pi/extensions/mode.ts`):** Coordinates via `pi.events`
  (`mode:set`) to switch from `normal` (ask before editing/committing/pushing)
  to `loop` (allow edits and local commits; still never `git push`) strictly
  while a loop is running, restoring `normal` on pause, completion, or stop.
  You can also inspect or toggle manually with `/mode [normal|loop]`.

## Files

```
pi/extensions/
├── mode.ts                       # Lightweight normal|loop mode extension (/mode)
├── loop/
│   ├── core.ts                   # Pure arg/budget/status/check logic (import type only)
│   ├── index.ts                  # Pi extension wiring, loop_signal tool, /loop command
│   └── README.md                 # This file
├── raw-context-footer/index.ts   # Renders extension statuses on footer row 2
└── __tests__/
    ├── mode.test.ts              # Mode extension unit tests
    └── loop.test.ts              # Core + relay lifecycle integration tests
```

## Testing

```bash
node --test pi/extensions/__tests__/mode.test.ts pi/extensions/__tests__/loop.test.ts
```

## Activating

`~/.pi/agent/extensions` is symlinked to `~/dotfiles/pi/extensions/`. Run
`/reload` in an active Pi session or start a new session.
