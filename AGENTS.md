# dotfiles

Personal dotfiles repository. Keep any machine- or work-specific configuration in separate private repositories or local override files, never in this public repository.

## Layout & Symlinks

Linked into `$HOME` via Nix Home Manager (`~/sources/nixos-config/home/base.nix`):

- `pi/` → `~/.pi/agent/` (`APPEND_SYSTEM.md`, `claude-bridge.json`, `keybindings.json`, `pi-fff.json`, `pi-stash.json`, `settings.json`, `skills/`, `themes/`, and `extensions/`)
- `claude/CLAUDE.md` → `~/.pi/agent/CLAUDE.md` (base user instructions; can be imported via `@~/dotfiles/claude/CLAUDE.md` by layered configs)
- `claude/skills/` → personal Claude skills (`pi/skills/` holds Pi-native skills)

When adding, renaming, or deleting a linked file or directory here, update the corresponding `mkOutOfStoreSymlink` entry in `~/sources/nixos-config/home/base.nix` (and any separate private Home Manager overlay if linked there) so `$HOME` does not end up with dangling symlinks.

## Conventions & Invariants

- **Shared Vim / Neovim config:** `nvim/init.vim` sources `~/.vimrc` (`vimrcs/{basic,plugins,filetypes}.vim`), and `vimrcs/filetypes.vim` re-sources `$MYVIMRC` when saving `.vim` files:
  - Keep `vimrcs/*.vim` compatible with both Vim and Neovim (do not share `undodir` between them — their binary undo formats are incompatible, `E824`).
  - Wrap all `autocmd`s in named `augroup`s with `autocmd!` / `{ clear = true }` so re-sourcing is idempotent.
  - Guard top-level plugin `require(...)` calls in `nvim/after/plugin/*.lua` with `pcall` so fresh launches before `:PlugInstall` do not emit Lua stacktraces.
- **Sourced shell configs (`bashrc`, `bash_aliases.sh`, `fzf_functions.sh`, `aliases/*.sh`):** Sourced into interactive shells — always use `return` (never `exit`), declare helper variables `local`, and avoid mutating global `IFS`.
- **Pi skill collisions:** When a tool installs skills in both `~/.agents/skills/` and `~/.claude/skills/`, [exclude the Claude copies](pi/extensions/claude-skills/README.md#user-level-skill-discovery) in `pi/settings.json` rather than deleting either installation.
- **Pi extensions (`pi/extensions/`):** `@earendil-works/pi-*` packages are provided at runtime by Pi's embedded loader rather than local `node_modules`. Keep pure logic/helpers using `import type` only (or lazy dynamic `import()` with a pure-JS fallback when runtime `@earendil-works/pi-tui` helpers are needed) so tests remain runnable directly under `node`. Note that `raw-context-footer/index.test.ts` imports `@earendil-works/pi-tui` directly and is therefore omitted from the standalone `node --test` command below.
- **Pi TUI dialogs in `tuiMode: "regular"`:** Bound custom dialog heights to the terminal viewport and wrap long-lived prompts in `ctx.ui.setWorkingVisible(false)` (`try`/`finally`) — `custom-prompt.ts` leaves a standalone `Working` row above the editor, and any render update above the viewport forces a full screen/scrollback clear. Use inline `ctx.ui.custom(..., { blocked })` rather than `overlay: true` when blocked-state reporting is required.

## Verification

```bash
# Standalone node:test suites
node --test pi/extensions/__tests__/*.test.ts \
  pi/extensions/copy-block/extract.test.ts \
  pi/extensions/focus/state.test.ts \
  pi/extensions/claude-skills/inline-skills.test.ts \
  pi/extensions/custom-prompt/at-autocomplete.test.ts

# Standalone extension script tests
node pi/extensions/at-imports/test.ts
node pi/extensions/claude-local/test.ts
node pi/extensions/claude-skills/test.ts

# Shell & Neovim sanity checks
bash -n bashrc bash_aliases.sh fzf_functions.sh aliases/nix_aliases.sh
nvim --headless "+qall"
```
