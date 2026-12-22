---
name: self-review
description: "Manual-invocation only via /skill:self-review. Review a diff you own to catch issues before merging, walk through findings one-by-one (or in batch mode), and apply all approved fixes in one pass at the end."
disable-model-invocation: true
---

# Self-Review (`/skill:self-review`)

Review a diff you own, surface real issues without noise, collect your decisions on each finding, and apply all approved edits cleanly in a single pass at the end.

**Core rules:**
- Do **not** ask upfront scoping questions (no Step 0 menu). Jump straight into inspecting the diff and complete the full analysis before going interactive. Only ask upfront if the diff target itself cannot be determined.
- Do **not** edit any files during analysis or while walking through findings. Keep line numbers stable and apply all approved changes together at the end.
- Do **not** auto-commit or push unless explicitly asked.
- Report **issues only** — do not pad with summaries of what looks good or passing checks.

## Arguments

`/skill:self-review [batch] [<git-range | --staged | path>] [<focus hints>]`

- `batch` — present all findings upfront as a numbered list for quick scan & bulk approval instead of one-by-one walkthrough (default is one-by-one).
- Optional diff target (e.g. `--staged`, `HEAD~3..HEAD`, specific path) and/or freeform focus hints (e.g. `focus on concurrency`).

## Phase 1: Gather Diff & Guidelines (Read-Only)

1. **Determine the diff:**
   - If the user passed an explicit range, flag (`--staged`), or path, use it.
   - Otherwise, detect the repo's default branch (`git symbolic-ref refs/remotes/origin/HEAD` or `main`/`master`):
     - **On a feature branch:** diff from merge-base to the current working tree so all branch commits, staged changes, and unstaged edits are included:
       ```bash
       git diff "$(git merge-base HEAD <default-branch>)"
       ```
       Also include any untracked non-ignored files (`git ls-files --others --exclude-standard`).
     - **On the default branch:** diff `HEAD` against the working tree (staged + unstaged) plus untracked non-ignored files. If the working tree is clean, fall back to `HEAD~1..HEAD` and state that in the header.
   - Read surrounding file context as needed to understand invariants, callers, and repo style — do not review hunks in isolation when context matters.

2. **Load layered guidelines** (only for languages touched by the diff):
   1. **Base preferences** (relative to this skill directory):
      - Always read `../_review-guidelines/general.md`.
      - Inspect the languages/file types present in the diff and read matching files under `../_review-guidelines/languages/` (e.g. `cpp.md`, `python.md`, `nix.md`, `bash.md`, `protobuf.md`, or any other `<lang>.md` present there).
   2. **Optional user/private overlay:** If `~/.pi/agent/review-guidelines/` exists, read `general.md` and any matching `languages/<lang>.md` there.
   3. **Repo context:** Check repo-local `CLAUDE.md` / `AGENTS.md` (root and relevant subdirectories via `git ls-files '**/CLAUDE.md' 'CLAUDE.md' '**/AGENTS.md' 'AGENTS.md'`), relevant linter/style configs (`.clang-tidy`, `pyproject.toml`, etc.), and `<repo>/.pi/review-guidelines/` if present. Repo conventions override generic defaults.

3. **Analyze the diff thoroughly:**
   - Apply the loaded preferences plus sound engineering judgment.
   - Check whether any modified code invalidates existing comments, docstrings, or `CLAUDE.md` / `AGENTS.md` / `README.md` guidance.
   - For any **public API, configuration surface, CLI/env interface, schema, or major behavioral change**: eagerly check for consumers both in-repo (`ffgrep`) and cross-repo (`src search` if `src` is available on `PATH`). Always flag the breaking change as a finding and include the consumer check result (impacted consumers found, or "no known consumers found").
   - Filter out trivial nits and mechanical formatting issues handled by repo tooling.

## Phase 2: Order & Present Findings

Order findings strictly by **impact first** using three severity labels:
- **High** — bugs, correctness/safety issues, wire/schema breaks, invalidated `CLAUDE.md`/docs
- **Medium** — public API/config/behavioral changes (with consumer context), design/idiomaticity/naming issues, missing tests, questionable new deps
- **Low** — smaller readability or idiom improvements genuinely worth considering

If there are **zero findings**, say so plainly (with the 1-line scope reviewed) and stop.

Always start with a compact 1–2 line scope & count header (do not summarize your own code):
```text
Reviewed <diff-scope> (<N> files) — <M> findings (<X> High, <Y> Medium, <Z> Low)
```

### Default Mode (One-by-One)

Present **Finding 1/M** immediately below the scope line, then **stop and wait** for the user's response before showing the next finding.

Format each finding concisely:
- **Header:** `Finding <i/M> [<Severity>] — <path>:<line>`
- **Issue:** What is wrong and why it matters.
- **Consumers** *(public API / behavioral changes only)*: Callers found in-repo / via `src`, or "no known consumers found."
- **Proposed fix:** Concrete change (brief snippet or description).
- **Prompt:** Ask whether to **accept**, **modify**, **reject**, or ask questions (the user can also say "batch the rest" or "stop here" at any point).

Track each decision internally without editing files yet. Answer any follow-up questions before advancing to the next finding.

### `batch` Mode

Present all findings upfront as a concise numbered list (`[1]`, `[2]`, ...) using the same impact-first ordering and fields (Header, Issue, Consumers if applicable, Proposed fix). Stop and wait for the user's instructions (e.g. "fix all", "fix 1, 3, skip 2", modifications, or questions).

## Phase 3: Apply Approved Fixes

Once all findings have been decided (or the user asks to apply now):
1. Apply all accepted and modified fixes together in one coherent pass using `edit` / `write`.
2. Report a concise summary of applied changes (grouped by file) and any skipped/rejected items.
3. If relevant verification commands (tests, build, lint) are known from `CLAUDE.md` or repo tooling, offer to run them — do not run heavy builds automatically unless asked.
4. Never commit or push unless explicitly asked.

## Phase 4: Finalize (Guidelines Reflection)

Before closing out, reflect on the review session to see if anything surfaced that is worth codifying for future reviews — such as a preference the user stated, a rejected false positive worth calibrating against, a new language heuristic, or a workflow improvement for this skill.

- If nothing genuinely reusable came up, skip silently (do not invent filler suggestions).
- Otherwise, propose the exact concise bullet(s) and target file, respecting the public/private boundary:
  - Generic, project-agnostic preferences → `../_review-guidelines/general.md` or `../_review-guidelines/languages/<lang>.md` (creating a new `<lang>.md` if needed)
  - Workflow adjustments → this `SKILL.md` (or sibling `../peer-review/SKILL.md`)
  - Private/org-specific rules → `~/.pi/agent/review-guidelines/`
  - Repo-specific rules → repo `CLAUDE.md` or `<repo>/.pi/review-guidelines/`
- Keep guideline files lean — only capture the user's stated preferences, not generic textbook advice. Wait for the user's confirmation before editing any guideline or skill files.
