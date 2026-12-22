# copy-block — Copy blockquotes and code blocks from assistant replies

A Pi extension that copies Markdown blockquotes (`> ...`, with the left margin
stripped) and fenced code blocks (`` ``` `` / `~~~`, without the fences)
directly from raw assistant message text in `ctx.sessionManager.getBranch()`.

Because it reads the underlying Markdown rather than terminal scrollback,
copied text has no `│` quote margins and no terminal line-wrapping breaks.

## Usage

- **Shortcut:** `Alt+c`
- **Command:** `/copy-block [quotes|code|latest|all]` (with tab completion)

### Picker flow

- Always opens a floating picker overlay across all assistant replies on the
  current branch (newest message first, document order within each message)
  with single-key home-row anchors.
- Copying the latest block is `Alt+c` → `f` (or `Enter`); earlier turns' blocks
  appear immediately below with `prev` / `N ago` labels.
- Pass `latest` (or press `Tab` in the overlay) to narrow to the last turn.

### Overlay controls

| Key | Action |
|---|---|
| `f d l s a h g u r i e o w p` | Immediately copy the labeled visible block and close |
| `j` / `k` or `↓` / `↑` | Move selection / scroll list (`j`/`k` reserved from anchors) |
| `Enter` | Copy selected block |
| `Tab` | Toggle scope between **all replies** and **last turn** |
| `1` / `2` / `3` | Filter by **all** / **quotes** / **code** |
| `Esc` / `Ctrl+c` | Cancel (`q` is intentionally unbound) |

## Extraction rules

- **Blockquotes (`quote`):** Contiguous lines starting with `>` have one
  leading `> ` (or `>`) stripped per line, preserving multi-paragraph blank
  lines, lists, nested quotes, and embedded fenced code blocks. Leading/trailing
  blank lines are trimmed.
- **Fenced code blocks (`code` / `code:<lang>`):** Supports backtick (3+) and
  tilde (3+) fences per CommonMark fence-length matching. Drops opening/closing
  fence lines and keeps indentation verbatim. `>` lines inside code fences are
  ignored as blockquotes.
- Empty quotes and empty code blocks are skipped.

## Clipboard

Pipes text to the first available clipboard command (`wl-copy` on Wayland,
falling back to `xclip -in -selection clipboard`, `xsel --clipboard --input`,
or `pbcopy`), with `stdout`/`stderr` ignored so background selection daemons
(`wl-copy`, `xclip`) do not block `spawnSync`.

## Files

```
copy-block/
├── index.ts         # Pi extension entry point, overlay UI, clipboard helper
├── extract.ts       # Pure Markdown block extractor & session collector (import type only)
├── extract.test.ts  # Standalone node:test suite
└── README.md        # This file
```

## Testing

```bash
node --test pi/extensions/copy-block/extract.test.ts
```

## Activating

`~/.pi/agent/extensions` is symlinked to `~/dotfiles/pi/extensions/`, and Pi
auto-discovers `extensions/*/index.ts`. Run `/reload` in an active session or
start a new Pi session.
