---
name: merge-handoff
description: "Review an existing HANDOFF.md, cross-reference its logged changes against git commit history and working-tree state, and merge durable knowledge into checked-in documentation (README.md, CLAUDE.md, API/module docs, inline comments, TODOs). Presents a chunk-by-chunk review and waits for confirmation before editing any files. Triggers on: '/merge-handoff', 'merge handoff', 'clean up HANDOFF.md', 'persist handoff'."
---

# Merge Handoff (`/merge-handoff`)

Turn ephemeral session context in `HANDOFF.md` into durable, checked-in repository documentation after cross-referencing against git history.

**Core rule:** Never edit, create, or delete files during the initial analysis. Always present the structured review first and wait for the user's confirmation or adjustments.

## Arguments

- `/merge-handoff [<path>]`
- Default target: `HANDOFF.md` in the current working directory (or the git repository root via `git rev-parse --show-toplevel` if not in `cwd`).
- If no `HANDOFF.md` exists, tell the user and stop.

## Phase 1: Read & Cross-Reference (Read-Only)

1. **Read `HANDOFF.md` in full** and decompose its contents into distinct chunks (completed changes, technical discoveries/gotchas, benchmarks/rationale, git state notes, open tasks/next steps).
2. **Cross-reference against git history and working tree:**
   - Run `git status --short --branch` and `git diff --stat` (plus `git diff --cached --stat`) to inspect uncommitted and staged work.
   - Run `git log -n 20 --oneline --stat` (and targeted `git log -- <path>` or `git show <sha>` as needed) to verify each logged change in `HANDOFF.md`:
     - **Committed:** Identify the commit SHA(s) where the change landed.
     - **Uncommitted / Partial:** Identify changes still sitting in the working tree or index.
     - **Discrepancy / Superseded:** Flag anything claimed in `HANDOFF.md` that is missing, reverted, or differs from the actual code, as well as relevant recent commits not mentioned in `HANDOFF.md`.
   - If `HANDOFF.md` references submodules or sibling repos, check their `git status` / `git log` as well.
3. **Survey existing durable homes in the repository:**
   - Check root and relevant subdirectory docs: `README.md`, `CLAUDE.md`, `AGENTS.md`, `TODO.md`, `CHANGELOG.md`, `docs/`, API documentation, and module/package `README.md` files.
   - Read the target sections of candidate files so recommendations account for what is already documented vs. missing or outdated.

## Phase 2: Classify Each Chunk

Assign every chunk of information in `HANDOFF.md` to one of these dispositions:

| Disposition | What belongs here | Target |
|---|---|---|
| **Merge → `CLAUDE.md` / `AGENTS.md`** | Non-obvious repo conventions, architectural invariants, dev/test commands, environment quirks, footguns future coding sessions will hit | Existing or new section in `CLAUDE.md` / `AGENTS.md` |
| **Merge → `README.md` / Module Docs / API Docs** | User- or developer-facing behavior, feature overview, configuration options, CLI flags, API contracts, setup/test instructions | Root `README.md`, module `README.md`, or `docs/` |
| **Merge → Inline Code Comments** | Localized "why" context (e.g., why a workaround, timeout, or cache key exists) that belongs next to the implementation | Specific source file & symbol/line range |
| **Needs a Home (Suggest Options)** | Durable value without an obvious existing home (e.g., open follow-up tasks, benchmark methodology, cross-repo notes, architectural decisions) | Propose 2–3 concrete options (e.g., `TODO.md`, a new doc section, code comment, issue tracker, or agent notes) |
| **Drop (Ephemeral / Already in Git)** | Transient session state, or implementation summaries already clearly captured by committed code and commit messages | None (cite the commit SHA or current working-tree state) |

## Phase 3: Present the Review (Wait for Confirmation)

Present a concise, scannable review with three sections:

### 1. Git Cross-Reference Summary
A table or compact list mapping each change claimed in `HANDOFF.md` to its actual git status:
- **Item / File(s)** | **Git Status** (`Committed in <sha>`, `Uncommitted in working tree`, `Missing / Discrepancy`) | **Notes**

### 2. Chunk-by-Chunk Recommendations
Number each chunk (`[1]`, `[2]`, ...) so the user can easily reference them when replying:
- **Chunk `[N]`:** Brief summary of what `HANDOFF.md` says
- **Recommendation:** `Merge → <file> (<section>)` | `Drop` | `Needs a Home`
- **Proposed Content / Options:**
  - If merging: show the distilled, evergreen text to add or update (written in the target doc's voice, not raw session-log prose).
  - If unhomed: list concrete options with a recommended default.
  - If dropping: state why (e.g., "Already self-evident in `<sha>` and covered by existing `README.md`").

### 3. `HANDOFF.md` Disposition
Recommend whether to:
- **Delete `HANDOFF.md`** after merging (when all work is committed and all durable context is homed), or
- **Prune `HANDOFF.md`** down to only the remaining uncommitted/in-flight work.

End by asking the user to confirm or adjust the numbered recommendations before any edits are made.

## Phase 4: Execute Confirmed Edits

Once the user confirms (with any adjustments):
1. Apply the approved changes using `edit` (or `write` for newly approved files).
2. Keep documentation **evergreen**: write for future readers of the repo, not as a changelog of the past session (unless updating an actual `CHANGELOG.md`).
3. Delete or prune `HANDOFF.md` as agreed.
4. Report a brief summary of modified/deleted files. Do not commit or push unless explicitly asked.
