# Issues and TODOs

## Open

- [ ] neovim fzf (`:Rg`, `:Files`, etc.) opens a tmux floating pane now and is noticeably slower. Decide whether to keep it:
  - Cause: `junegunn/fzf` + `fzf.vim` track master (reinstalled 2026-09-20; fzf bin 0.74.4, plugin is a post-0.74.4 dev snapshot). The plugin's `s:default_layout()` (`~/.vim/plugged/fzf/plugin/fzf.vim`) now returns `{ 'tmux': '90%,60%' }` when tmux >= 3.7 (we have 3.7b) and `tmux list-commands new-pane` works, instead of the in-nvim float. Intentional upstream (CHANGELOG 0.74.5: floating pane by default, async/non-blocking fzf).
  - Verified: `:let g:fzf_layout = { 'window': { 'width': 0.9, 'height': 0.6 } }` makes it much faster, so the slowness is in the tmux pane path (not rg or the preview). `rg` itself is fast (~40ms).
  - Currently trying the tmux pane for a while. To revert, add that `g:fzf_layout` line to `vimrcs/plugins.vim` (fzf section).
  - If keeping it: time `tmux new-pane`, and check `tmux.conf` changes from `623e108` (hooks, status line, powerline) for launch-path overhead.
  - Pin `fzf` / `fzf.vim` (tag/commit) in `vimrcs/plugins.vim` so `:PlugUpdate` can't change this silently.
  - Related: `:Rg` has no `--style=default` (only `<c-p>` does). Consider `let g:fzf_vim = { 'options': '--style=default' }` if the fzf 0.72+ UI misbehaves in nvim's terminal buffer.
- [ ] Move non-sensitive skills to personal dotfiles (`~/dotfiles/claude/skills/`) and bridge skill discovery (when `~/.claude` is symlinked to a separate private dotfiles repo, skills in `~/dotfiles/claude/skills/` such as `claude-todos` aren't visible in `~/.claude/skills` until `pi/settings.json` / `~/.claude/skills` bridging is set up):
  - Reconcile drifted duplicates currently in both repos: `agent-notes`, `agent-tasks`, `agent-tidy`.
  - Audit and move generic skills currently only in the private repo: `grill-me`, `neovim-remote`, `nix-closure-size`, `pr-walkthrough`, `screenshot`, `tmux-send`, `gossip`, `learning-protocol`.
- [ ] Make `pi/extensions/claude-skills` work on fresh clones without manual `npm ci --ignore-scripts --legacy-peer-deps` (either via Home Manager activation in `nixos-config/home/base.nix` or by removing/vendoring the `yaml` dependency in `plugin-mirror.ts`)
- [ ] Re-assess built-in `vim.pack` (Neovim 0.12+) for lazy plugin loading / performance
- [ ] Audit mixed Vim/Neovim config so plain `vim` starts with consistent keybindings
- [ ] Evaluate background/async compaction for Pi with a <200k soft cap (to avoid blocking pauses and stay below the 200k provider pricing cliff):
  - Current setup uses `/loop` (160k) and `raw-context-footer` color cues (180k amber / 240k red) for manual/relay handoffs, with `compaction.modelOverrides` (`reserveTokens: 600000`) as a higher auto-compaction backstop (322k–449k on 1M models). Re-evaluate whether background/async compaction is still worthwhile on top of that workflow (or if a <200k soft cap is needed to avoid the 200k provider pricing cliff).
  - Candidate 1: `npm:@nothumanwork/pi-background-compaction` (`thehumanworks/pi-extensions/pi-background-compaction`) — holds finished summary until Pi's threshold (preserves live prompt cache), supports transcript mode (~95% cache hit on summarizer call) or dedicated fast/cheap summarizer model, durable jobs via `@earendil-works/pi-durable`. Tune `trigger` from `0.7` to `~0.85` to keep the re-prefilled tail small and avoid extra compaction cycles. Caveat: check licensing (no repo `LICENSE`) and deps before installing; requires explicit `model` + `enabled: true`.
  - Candidate 2: `npm:pi-async-compaction` (`almogdepaz/pi-async-compaction`) — MIT, zero-dep drop-in reusing stock Pi compaction, applies cleanly at idle or continuing `turn_end` boundary once over 80% start ratio (busts cache ~20% early and uses uncached serialized prompt, but very simple).
- [ ] Verify `choose-tree -Zw` / `-Zs` without `-G` on a grouped session under tmux 3.8+, then drop `-G` and the tmux 3.7b (`tmux/tmux#5180`) workaround comment from `tmux.conf` (keeping `-F "$TREE_FMT"`).

## Closed

- [x] Move non-sensitive pi configuration to dotfiles
- [x] Decouple work dotfiles into a standalone repository and retire legacy Dotbot bootstrap
