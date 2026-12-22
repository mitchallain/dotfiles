# General Code Review Preferences

These guidelines encode personal preferences and are intentionally non-comprehensive. Apply sound engineering judgment per review beyond what is listed here.

## Core Principles

- **Ecosystem idiomaticity:** Code should be idiomatic for its language ecosystem. Repository-local conventions (from `CLAUDE.md`, `AGENTS.md`, linter configs, and surrounding code) override generic defaults.
- **Simplicity & ownership:** Actively flag unnecessary overloads, wrapper layers, or misplaced state ownership that forces extra constructors, getters, or plumbing — prefer the minimal design that preserves clean dependency-injection seams.
- **Unambiguous naming:** Any newly introduced names (symbols, modules, files, packages, build targets, config keys) must be clear and unambiguous when compared with existing code across the stack.
- **Public API & behavioral surface (non-blocking):** Flag breaking or notable changes to public surfaces. Treat all of the following as public API:
  - Exported libraries, headers, modules, packages, and build/flake outputs
  - Configuration surfaces, CLI flags/subcommands, environment variables, and schemas
  - Large functional or behavioral differences
  - Eagerly check for consumers both in-repo (e.g., `ffgrep`) and cross-repo (via `src search` if `src` is available on `PATH`). Always flag the breaking change even when no consumers are found, and include the consumer context (affected consumers found, or "no known consumers found").
- **Documentation & agent-guidance drift:** Flag comments or docstrings on modified code that have become inaccurate, and flag any `CLAUDE.md` / `AGENTS.md` / `README.md` instructions invalidated by the diff (moved paths, changed commands, altered architecture or conventions).

## Noise Control

- **Issues only:** Do not spend space listing what is good or passing. Only report actual issues worth attention.
- **Skip mechanical formatting:** Defer whitespace, line wrapping, import sorting, and formatter checks (e.g., `nix fmt`) to repo tooling and CI.
