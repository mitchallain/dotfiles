---
name: hevy
description: "Query and update the user's Hevy workout tracker via the Hevy REST API (workouts, routines, routine folders, exercise templates, exercise history, body measurements, user info). Use this whenever the user wants to log a workout, review workout/exercise history, check PRs or progress on a lift, manage routines, log or check body measurements, or otherwise asks anything about their Hevy data. Triggers on: 'log my workout', 'log today's lift', 'what did I do last leg day', 'add a routine', 'what's my bench PR', 'log my weight/measurements', 'hevy', 'how many workouts have I done'. Requires the HEVY_KEY environment variable (a Hevy Pro API key)."
---

# Hevy

Talks to the Hevy REST API (`https://api.hevyapp.com`, docs at
`https://api.hevyapp.com/docs/`) on behalf of the user, to log and query their
workout data. Auth is a per-account API key in `$HEVY_KEY`, sent as the
`api-key` header.

## Before doing anything

Check `$HEVY_KEY` is set. If not, tell the user to grab one from
`https://hevy.com/settings?developer` (requires Hevy Pro) and set it as
`HEVY_KEY` in their environment.

Run `scripts/hevy_api.sh GET /v1/user/info` once near the start of a session
that will display or log weights — it tells you the user's preferred
`weight_unit` (`kg`/`lbs`) and `distance_unit`. The API always speaks `kg`/
`meters` internally, so convert in both directions: convert the user's lbs
input to kg before sending, and convert kg responses back to their preferred
unit before displaying.

## Tools

- `scripts/hevy_api.sh METHOD PATH [JSON_BODY]` — authenticated request wrapper.
  Use this for every API call instead of hand-rolling curl; it attaches the
  `api-key` header and base URL, and surfaces the HTTP status on error.
- `scripts/hevy_templates.sh {search <query>|list|refresh}` — exercises are
  identified by `exercise_template_id`, not by name, and there's no search
  endpoint. This script fetches the ~450-entry exercise library once, caches
  it at `~/.cache/hevy/exercise_templates.json`, and lets you grep it by title.
  **Always resolve exercise names to template IDs through this script** before
  building a workout/routine body — don't guess IDs or call
  `/v1/exercise_templates` directly for lookups.
- `references/api.md` — condensed endpoint reference (paths, params, body
  shapes, gotchas). Read this before constructing any request body — the
  workout/routine/body-measurement JSON shapes have a few sharp edges
  (see "Things that will bite you" below).
- `references/openapi.json` — the full raw OpenAPI spec, for anything the
  summary doesn't cover (e.g. the exact enum values for a field).

## Common workflows

**Log a workout.** Get the exercises, sets (weight, reps, type), and
start/end time from the user — ask if ambiguous rather than guessing (e.g. if
they just say "I benched 185 for 3 sets of 8", confirm whether "today" means
now or the time they actually trained). For each exercise name, run
`hevy_templates.sh search "<name>"` to find its `exercise_template_id`; if
there are multiple close matches (e.g. "Bench Press" matches barbell, dumbbell,
cable, Smith machine variants), ask which one. Convert weights to kg if the
user gave them in lbs. Build the body per `references/api.md` and
`POST /v1/workouts`.

**Review history / "what did I do last time".** `GET /v1/workouts` paginated
(10/page) for a general feed, or `GET /v1/exercise_history/{templateId}` for
one exercise's history across all workouts (resolve the template ID via
`hevy_templates.sh search` first). For "my last leg day" style queries without
an exact date, pull a few pages of `/v1/workouts` and look at titles/exercises
rather than assuming page 1 is enough — Hevy doesn't support filtering workouts
by exercise or keyword server-side.

**PRs / progress trends.** Pull `/v1/exercise_history/{templateId}` and reason
over `weight_kg`/`reps` across entries yourself — the API doesn't compute PRs
for you. If you condense the history into a per-session "top set" table for
readability, that's fine for presenting the trend, but when you claim
something is a "first" or a "new PR," verify it against the *full* history,
not just your condensed table — a session can have more than one notable set
(e.g. a volume set alongside the top weight set), and checking only the
top-set column can make something look novel when it already happened a
session or two earlier.

**Routines.** List with `GET /v1/routines`, inspect one with
`GET /v1/routines/{id}` before editing it (so you preserve fields you're not
changing), create with `POST /v1/routines`, edit with
`PUT /v1/routines/{id}`. Routine folders work the same way at
`/v1/routine_folders`.

**Body measurements.** `POST /v1/body_measurements` to log a new date,
`PUT /v1/body_measurements/{date}` to edit an existing one. PUT replaces the
whole record — see the gotcha below.

## Things that will bite you

- **PUT on body measurements overwrites, not merges.** Any field you omit gets
  set to `null`. If the user wants to update just one measurement for a date
  that already has an entry, `GET /v1/body_measurements/{date}` first and
  resend all its existing values plus the change.
- **No exercise name field.** Every exercise reference in a workout/routine
  body is `exercise_template_id`. Never skip the `hevy_templates.sh search`
  step, even for exercises that seem unambiguous — Hevy often has several
  variants of the same lift (grip width, equipment, incline/decline).
- **Weights are always kg on the wire.** Don't pass through a user's lbs
  number unconverted, and don't display a raw `weight_kg` from a response
  without converting back if their `weight_unit` is `lbs`.
- **For dumbbell (and other two-handed) exercises, `weight_kg` is the
  combined total of both dumbbells, not the weight of one.** If the user
  says "60s" or "I used 60 lb dumbbells," that means 60 lb per hand — log it
  as `weight_kg` = 120 lb converted to kg, not 60. This isn't documented by
  the API itself (the field is just "weight in kg"), so don't take a stated
  per-hand number at face value without doubling it first. When displaying
  history back to the user, halve `weight_kg` if you want to state the
  per-dumbbell number instead of the total.
- **Creating a routine folder always inserts at index 0**, shifting existing
  folders down — mention this if the user cares about folder order.
- **`POST /v1/body_measurements` 409s if an entry already exists for that
  date** — fall back to PUT in that case rather than treating it as a hard
  failure.
- **Pagination maxes are small** for workouts/routines/routine_folders
  (`pageSize` max 10) but large for exercise_templates (max 100) — don't
  assume one page covers a workout list.
