---
name: peer-review
description: "Manual-invocation only via /skill:peer-review. Review a teammate's PR or branch to build understanding of the changes and walk through potential issues one-by-one (or in batch mode) so you can write your own PR comments."
disable-model-invocation: true
---

# Peer-Review (`/skill:peer-review`)

Help you understand a teammate's diff and evaluate potential issues so you can write your own PR comments.

**Core rules:**
- Do **not** ask upfront scoping questions (no Step 0 menu). Jump straight into inspecting the diff and complete the full analysis before going interactive. Only ask upfront if the diff target itself cannot be determined.
- Stay **read-only** with respect to GitHub/git-host PRs (never post, draft, or submit PR reviews via `gh`) and never modify the teammate's source files. The only permitted git mutation is fast-forward pulling a clean local tracking branch so your local checkout matches remote.
- Report **issues only** in the findings — do not pad with summaries of what looks good or passing checks.

## Arguments

`/skill:peer-review [batch] [<PR-URL | PR-number | branch/ref>] [<focus hints>]`

- `batch` — present all findings upfront as a numbered list after the Comprehension Brief instead of one-by-one walkthrough (default is one-by-one).
- Optional PR URL, PR number, branch/ref, and/or freeform focus hints.

## Phase 1: Locate Diff, Sync Local Branch & Gather Context (Read-Only)

1. **Check local checkout & remote sync first:**
   - Users frequently check out the PR branch locally before invoking this skill so they can browse alongside.
   - Check current branch, upstream tracking ref, and working-tree cleanliness (`git status --short --branch`).
   - If the target PR/branch is checked out locally:
     - Fetch its remote (`git fetch`) and compare local `HEAD` against its upstream tracking ref.
     - If behind and working tree is clean, fast-forward pull (`git pull --ff-only`) so analysis reflects the latest remote commits.
     - If local is dirty, ahead, or diverged, warn the user clearly and state exactly what ref/state is being reviewed.
     - Compute the branch diff against the PR base branch (or `$(git merge-base HEAD <default-branch>)`).
   - If the target is a PR URL/number **not** checked out locally, fetch the diff via `gh pr diff`.
   - If no argument was given: check if the current branch maps to an open PR (`gh pr view`) or has commits ahead of the default branch; only ask the user for a target if neither applies.

2. **Enrich with PR metadata & existing discussion (when a PR exists):**
   - Use `gh` (passing the PR URL or `-R <host/owner/repo>` / `--hostname` as appropriate — avoid `GH_HOST=` env prefixes) to fetch:
     - PR title, description, base branch, and commit list
     - Existing review comments, inline threads, and issue comments — **do not duplicate issues that have already been raised or resolved** unless there is an unresolved problem worth revisiting.

3. **Load layered guidelines** (only for languages touched by the diff):
   1. **Base preferences** (relative to this skill directory):
      - Always read `../_review-guidelines/general.md`.
      - Inspect the languages/file types present in the diff and read matching files under `../_review-guidelines/languages/` (e.g. `cpp.md`, `python.md`, `nix.md`, `bash.md`, `protobuf.md`, or any other `<lang>.md` present there).
   2. **Optional user/private overlay:** If `~/.pi/agent/review-guidelines/` exists, read `general.md` and any matching `languages/<lang>.md` there.
   3. **Repo context:** Check repo-local `CLAUDE.md` / `AGENTS.md`, relevant linter/style configs, and `<repo>/.pi/review-guidelines/` if present. Repo conventions override generic defaults.

4. **Analyze the diff thoroughly:**
   - Read surrounding code (when checked out locally) to understand context, invariants, and design trade-offs.
   - Apply the loaded preferences plus sound engineering judgment.
   - Check for stale comments/docstrings on modified code and invalidated `CLAUDE.md` / `AGENTS.md` / `README.md` instructions.
   - For any **public API, configuration surface, CLI/env interface, schema, or major behavioral change**: eagerly check for consumers both in-repo (`ffgrep`, when checked out locally) and cross-repo (`src search` if `src` is available on `PATH`). Always flag the breaking change as a finding and include the consumer check result (impacted consumers found, or "no known consumers found").
   - Filter out trivial nits, mechanical formatting handled by repo tooling, and points already covered in existing PR threads.

## Phase 2: Comprehension Brief & Findings

Order findings strictly by **impact first** using three severity labels:
- **High** — bugs, correctness/safety issues, wire/schema breaks, invalidated `CLAUDE.md`/docs
- **Medium** — public API/config/behavioral changes (with consumer context), design/idiomaticity/naming issues, missing tests, questionable new deps
- **Low** — smaller readability or idiom improvements genuinely worth considering

### Opening: Comprehension Brief

Start with a concise **Comprehension Brief** so the user builds an accurate mental model before evaluating individual findings:
- **What & why:** 2–5 tight bullets covering the goal, key architectural/behavioral changes, notable entry points/files, and any non-obvious subtleties or trade-offs.
- **Review header:** Scope reviewed (branch/PR, sync note if any) + finding count breakdown:
  `Reviewed <PR/branch> (<N> files) — <M> findings (<X> High, <Y> Medium, <Z> Low)`

If there are **zero findings**, present the Comprehension Brief and state plainly that no issues were found, then stop (available for questions about the PR).

### Default Mode (One-by-One)

Include **Finding 1/M** immediately below the Comprehension Brief in the same message, then **stop and wait** for the user's response (the user can ask general questions about the PR or respond to Finding 1).

Keep each finding focused on the technical point rather than verbose pre-written PR prose:
- **Header:** `Finding <i/M> [<Severity>] — <path>:<line>`
- **Issue:** What is wrong, why it matters, and brief technical suggestion/question for the author.
- **Consumers** *(public API / behavioral changes only)*: Callers found in-repo / via `src`, or "no known consumers found."
- **Prompt:** Invite the user to ask questions / dig deeper, or say **next** to move on (the user can also say "batch the rest" or "stop here" at any point). Assume the user is writing comments in GitHub synchronously as you go — do not ask whether to keep or drop each finding.

### `batch` Mode

Present all findings upfront below the Comprehension Brief as a concise numbered list (`[1]`, `[2]`, ...) using the same impact-first ordering and fields. Stop and wait for any questions or follow-ups.

## Phase 3: Finalize (Guidelines Reflection)

Once all findings have been walked through (or the user stops):
1. Briefly note that all findings have been covered and remain available for any remaining questions about the PR (never post or stage comments on GitHub).
2. Reflect on the review session to see if anything surfaced that is worth codifying for future reviews — such as a preference the user stated, a false positive worth calibrating against, a new language heuristic, or a workflow improvement for this skill:
   - If nothing genuinely reusable came up, skip silently (do not invent filler suggestions).
   - Otherwise, propose the exact concise bullet(s) and target file, respecting the public/private boundary:
     - Generic, project-agnostic preferences → `../_review-guidelines/general.md` or `../_review-guidelines/languages/<lang>.md` (creating a new `<lang>.md` if needed)
     - Workflow adjustments → this `SKILL.md` (or sibling `../self-review/SKILL.md`)
     - Private/org-specific rules → `~/.pi/agent/review-guidelines/`
     - Repo-specific rules → repo `CLAUDE.md` or `<repo>/.pi/review-guidelines/`
   - Keep guideline files lean — only capture the user's stated preferences, not generic textbook advice. Wait for the user's confirmation before editing any guideline or skill files.
