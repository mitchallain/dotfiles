# dotfiles

This repository tracks my shell, editor, terminal, and coding-agent
configuration across NixOS and Linux machines.

## NixOS (Primary)

On NixOS, symlinks into `$HOME` are managed declaratively via Home Manager in
my separate `nixos-config` repository (`home/base.nix` using
`mkOutOfStoreSymlink`).

## Private & Local Overrides

Machine- and work-specific configuration lives in separate private repositories
or local override files (`~/.bashrc.local`, `~/.vimrc.local`,
`~/.tmux.local.conf`). Public configs check for file existence before sourcing
them so everything loads cleanly without private overlays.

See [`TODO.md`](TODO.md) for open issues and planned cleanups.

## References

Credit to Nathaniel Landau's
[awesome article "MY MAC OSX BASH PROFILE"](https://natelandau.com/my-mac-osx-bash_profile/)
which provided much of the inspiration for my `~/.bashrc`, despite being geared
towards Mac OS X.
