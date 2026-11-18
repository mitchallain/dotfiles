# dotfiles

This repository tracks my shell, editor, terminal, and coding-agent
configuration across NixOS and Linux machines.

## NixOS (Primary)

On NixOS, symlinks into `$HOME` are managed declaratively via Home Manager in
my separate `nixos-config` repository (`home/base.nix` using
`mkOutOfStoreSymlink`).

## Legacy Dotbot Bootstrap (Non-NixOS)

[dotbot](https://github.com/anishathalye/dotbot) (`./install` /
`install.conf.yaml`) and `scripts/install_funcs.sh` are kept as legacy
pre-NixOS bootstrap/reference for Ubuntu systems and are not actively maintained.

## Private Submodules

Machine- and work-specific configuration lives in separate private submodules.
Shell configs check for file existence before sourcing them so public configs
still load when private submodules are absent.

## TODO

- [x] update lsp.lua to use vim.lsp.config over require('lspconfig')
- [ ] ~switch to lazy plugin loading for performance~ wait for vim.pack in v0.12
      and re-assess
- [ ] let claude do some general performance optimization on neovim
- [ ] let claude do some general performance optimization on bash
- [ ] fix mixed vim/neovim config (vim should start with similar keybindings)

## References

Credit to Nathaniel Landau's
[awesome article "MY MAC OSX BASH PROFILE"](https://natelandau.com/my-mac-osx-bash_profile/)
which provided much of the inspiration for my `~/.bashrc`, despite being geared
towards Mac OS X.
