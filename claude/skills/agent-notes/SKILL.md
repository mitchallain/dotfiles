---
name: agent-notes
description: "Save, retrieve, and research knowledge in the agent notes knowledge graph. Use when asked to remember something, save what was learned, look up past findings, capture session context, or research a URL/topic. Triggers on: 'agent notes', 'save this to notes', 'remember this', 'what did we learn about', 'notes about', 'can you remember', 'save to notes', 'check notes for', 'write this down', 'note this', 'research this', 'what does this article say', 'read this link', 'ingest', 'process inbox', 'what is in the inbox', 'read the inbox'."
---

# Agent Notes

Save and retrieve knowledge in the agent notes knowledge graph.

**Config:** Read `~/.config/notes.json` (respecting `$XDG_CONFIG_HOME`) to resolve `{vault}`, `{notes_root}`, and `{tasks_root}` (expand `~` to `$HOME`). If absent, default to `vault: ~/notes`, `notes_root: ~/notes/06-agent-notes`, `tasks_root: ~/notes/07-agent-tasks`.

## Operations

**Save** — capture knowledge, learnings, or session context as a note.
**Recall** — search existing notes and return what's relevant.
**Research** — fetch a URL, recall related existing notes, discuss takeaways, file what's worth keeping.
**Ingest** — process raw documents from `_inbox/`: read, summarize, optionally research further, then file as proper notes.

## Directory Structure

Knowledge notes live at the root or in topic subdirectories. The structure is flexible
and `/agent-tidy` will reorganize over time. Projects are managed by `/agent-tasks` in
a separate `{tasks_root}` — but you should search them too when recalling.

```
{notes_root}/
├── _inbox/              # Drop raw documents here for ingestion
│   └── _processed/      # Originals moved here after ingestion
├── _index.md            # Content catalog (auto-maintained)
├── {topic}/             # Topic directories, created as needed
│   └── {note}.md
├── {note}.md            # Top-level notes are fine too
└── log.md               # Activity log (newest entries at top)
```

## Note Format

```markdown
---
title: Configure PostgreSQL Connection Pooling
type: note
created: 2026-03-30
tags: [postgres, connection-pooling, pgbouncer]
---
# Configure PostgreSQL Connection Pooling

Content goes here. Be specific and actionable — write something
useful to a future reader, not a vague summary.

Include code examples, commands, or concrete steps when applicable.

Link to related knowledge: [[postgres-tuning-guide]], [[connection-timeout-handling]].
```

**Required frontmatter:** `title`, `type`, `created`
**Optional:** `tags`, `source` (where the knowledge came from)

**Type values:** `note` (general knowledge), `session` (session capture),
`howto` (procedure/recipe), `decision` (recording a decision and rationale),
`research` (derived from a source URL)

**Research notes additionally:** `source` (the URL the knowledge came from)

## Searching Notes

Prefer the **qmd plugin** (`mcp__plugin_qmd_qmd__query`) for searching — it supports
BM25 keyword search (`lex`), semantic vector search (`vec`), and hypothetical document
search (`hyde`). Use collection `"notes"` and always provide an `intent` parameter.

```
# Quick keyword lookup
searches=[{type:'lex', query:'postgres connection'}], intent='connection pooling config'

# Best results (combine both)
searches=[{type:'lex', query:'postgres'}, {type:'vec', query:'database connection tuning'}], intent='...'
```

Fall back to Grep if qmd is unavailable or returns no results.

## Saving Knowledge

When asked to save or remember something:

1. **Determine the topic.** What is this knowledge about?
2. **Search for existing notes** on the topic — use qmd or grep `{notes_root}` and
   `{tasks_root}` for key terms.
   If a relevant note already exists, **update it** rather than creating a duplicate.
3. **Choose a filename.** Descriptive, kebab-case, globally unique across the vault.
   Check for collisions with a glob search before creating.
4. **Pick or create a topic directory** in the notes root. Use an existing topic if it
   fits, or create a new one. Don't over-organize — `/agent-tidy` handles that.
5. **Write the note.** Include:
   - Clear, actionable content
   - `[[wikilinks]]` to all related notes (search for them)
   - Code examples, commands, or steps where applicable
6. **Add backlinks.** If existing notes should link to this new note, edit them
   to add the `[[wikilink]]`.
7. **Update the index** — add the new note to `_index.md`.
8. **Log the save** — append to `log.md`.

## Recalling Knowledge

When asked to recall or look up something:

1. **Search broadly** — use qmd (`mcp__plugin_qmd_qmd__query`, collection `"notes"`)
   with both `lex` and `vec` sub-queries for best coverage. Also grep
   `{tasks_root}` (including its `02-archive/`)
   for relevant terms. Try multiple search terms if the first doesn't match.
2. **Read matching notes** and synthesize the answer.
3. **Cite sources** using `[[wikilinks]]` so the user can follow up.
4. If nothing is found, say so. Don't guess.
5. **Offer to file back.** If the synthesis is substantial or connects ideas in
   a new way, ask the user: "Want me to file this as a note?" Good answers
   should compound in the wiki, not vanish into chat history.
6. **Log the recall** — append to `log.md`.

## Researching a Source

When the user provides a URL or asks to research a link:

1. **Fetch the URL** using WebFetch. Extract key information.
2. **Recall related notes** — use qmd (`mcp__plugin_qmd_qmd__query`) and grep
   `{tasks_root}` for terms from the source. Read matching notes to understand
   existing knowledge.
3. **Discuss with the user.** Present key takeaways from the source and how they
   relate to (or contradict) existing notes. Don't auto-file — let the user
   direct what's worth keeping.
4. **File what the user approves.** Create or update notes with:
   - `type: research` and `source: {URL}` in frontmatter
   - `[[wikilinks]]` to all related existing notes
   - Backlinks from existing notes to the new one
5. **Update the index** — add new entries to `_index.md`.
6. **Log the research** — append to `log.md`.

## Ingesting Documents

When asked to ingest, or when the user says to process the inbox:

1. **List `_inbox/`** — glob for all files (any format). If empty, say so and stop.
2. **For each document**, working one at a time:
   a. **Read the document.** Understand its content, purpose, and key points.
   b. **Summarize** — present a short summary to the user: what it is, main takeaways,
      and what note(s) it could become.
   c. **Search for related notes** — use qmd and grep to find existing notes on the
      same topic. Report any matches.
   d. **Propose a filing plan** — suggest: topic directory, filename(s), note type,
      and whether any additional web research would add value.
   e. **Ask the user to confirm** before writing anything:
      - Approve the filing plan as-is, or adjust it
      - Whether to do supplementary web research first
      - Whether to merge into an existing note or create a new one
   f. **Execute** — write the note(s), add wikilinks in both directions, update
      `_index.md`.
   g. **Move the original** to `_inbox/_processed/` once filed.
3. **Log** — append one entry per ingested document to `log.md`:
   `## [{date}] ingest | {original-filename} → [[{filed-note}]]`

**Note types for ingested content:** use `note`, `howto`, `research`, or `decision`
as appropriate. Add `source` frontmatter if the document references an origin URL.

## Session Capture

When asked to capture what happened in a session:

1. Create a note with `type: session` and a date-prefixed filename
   (e.g., `2026-03-30-agent-notes-redesign.md`).
2. Summarize: what was done, key decisions made, what changed, what's next.
3. Link to all projects and notes that were touched or discussed.
4. **Update the index** — add the session note to `_index.md`.
5. **Log the session** — append to `log.md`.

## Activity Log

`{notes_root}/log.md` is an append-only chronological record of all wiki activity.
Shared across all agent skills (`/agent-notes`, `/agent-tasks`, `/agent-tidy`).

### Format

```markdown
# Activity Log

## [2026-04-06] save | Configure PostgreSQL Connection Pooling
Filed new note in `postgres/`. Links: [[postgres-tuning-guide]], [[connection-timeout-handling]].

## [2026-04-06] recall | pytest fixture scoping
Searched for pytest fixture scope rules. Found [[pytest-fixture-scoping]].

## [2026-04-06] research | https://example.com/article
Key takeaways discussed. Filed [[article-summary]] in `topic/`.
```

Each entry starts with `## [{date}] {operation} | {subject}` for grep parseability.
Operations: `save`, `recall`, `research`, `ingest`, `session`, `create-project`,
`add-task`, `link-pr`, `complete-task`, `archive`, `tidy`.

**Prepend new entries directly after the `# Activity Log` header line** — newest entries
go at the top. Create `log.md` if it doesn't exist, starting with `# Activity Log\n`.

## Notes Index

`_index.md` is a content catalog of all knowledge notes, organized by
topic directory. Updated on every save and research operation.

### Format

```markdown
# Notes Index

## docker

- [[multi-stage-build-caching]] — How to leverage Docker layer caching in multi-stage builds

## python

- [[virtualenv-vs-venv-tradeoffs]] — When to use virtualenv vs built-in venv
- [[pytest-fixture-scoping]] — How pytest fixture scopes affect test isolation
```

Each entry: `- [[filename]] — one-line summary`. Grouped under `## {topic}` headings
matching the directory names in the notes root. Top-level notes (no topic directory) go
under `## general`.

When adding a note, insert it alphabetically within its topic section. Create a new
topic section if needed.

## Permissions

- **Read:** any file under `{vault}` (hand-written notes outside `{notes_root}`/`{tasks_root}` are read-only)
- **Write:** only within `{notes_root}`
