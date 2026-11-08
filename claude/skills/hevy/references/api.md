# Hevy API reference

Base URL: `https://api.hevyapp.com`. Every request needs header `api-key: $HEVY_KEY`
(a UUID, generated at https://hevy.com/settings?developer — requires Hevy Pro).
Use `scripts/hevy_api.sh METHOD PATH [JSON_BODY]` for all calls; it adds the
header and base URL for you.

Weights are always `weight_kg` in the API, regardless of the user's display
preference. Check `/v1/user/info` for `weight_unit` (`kg`/`lbs`) and
`distance_unit` (`kilometers`/`miles`) and convert when presenting numbers
to the user — don't assume kg.

For dumbbell (and other two-handed) exercises, `weight_kg` is the **combined
total of both dumbbells**, not the per-hand weight — the API doesn't
document this, it's just this account's logging convention. "60 lb
dumbbells" → `weight_kg` for 120 lb, not 60.

Pagination is `page` (1-based) and `pageSize` on list endpoints; responses
include `page` and `page_count`. Max `pageSize` is endpoint-specific (10 for
workouts/routines/routine_folders, 100 for exercise_templates).

## Workouts

- `GET /v1/workouts?page=&pageSize=` — paginated list, newest first. Max pageSize 10.
- `GET /v1/workouts/count` — `{"workout_count": N}`.
- `GET /v1/workouts/events?page=&pageSize=&since=<ISO8601>` — updates/deletes since a
  timestamp, newest first. For syncing a local cache without refetching everything.
  Each event is either an `UpdatedWorkout` (`{"type":"updated","workout":{...}}`) or a
  `DeletedWorkout` (`{"type":"deleted","id":"...","deleted_at":"..."}`).
- `GET /v1/workouts/{workoutId}` — full detail for one workout.
- `POST /v1/workouts` — create a workout. Body: `{"workout": {...}}`, see below.
- `PUT /v1/workouts/{workoutId}` — update a workout. Same body shape as POST.

### Workout body shape (POST/PUT)

```json
{
  "workout": {
    "title": "Friday Leg Day 🔥",
    "description": "Medium intensity, focused on quads.",
    "start_time": "2024-08-14T12:00:00Z",
    "end_time": "2024-08-14T12:30:00Z",
    "is_private": false,
    "exercises": [
      {
        "exercise_template_id": "D04AC939",
        "superset_id": null,
        "notes": "Felt good today.",
        "sets": [
          {
            "type": "normal",
            "weight_kg": 100,
            "reps": 10,
            "distance_meters": null,
            "duration_seconds": null,
            "custom_metric": null,
            "rpe": null
          }
        ]
      }
    ]
  }
}
```

- `exercise_template_id` must come from `/v1/exercise_templates` (see
  `scripts/hevy_templates.sh search`) — there's no free-text exercise name field.
- `superset_id`: integer shared by all exercises performed as a superset; `null` otherwise.
- Set `type` is one of `warmup` | `normal` | `failure` | `dropset`.
- `rpe` if present must be one of `6, 7, 7.5, 8, 8.5, 9, 9.5, 10`.
- `start_time`/`end_time` are ISO 8601. **Timezone matters**: Hevy stores and displays
  times as given — if the user says "this morning" convert using their local timezone,
  not UTC-truncated-to-midnight.
- Times are returned in the response too, along with `id`, `created_at`, `updated_at`,
  and each exercise/set gets an `index` reflecting order.

## Routines

- `GET /v1/routines?page=&pageSize=` — max pageSize 10.
- `GET /v1/routines/{routineId}`
- `POST /v1/routines` — body `{"routine": {"title", "folder_id", "notes", "exercises": [...]}}`.
  `folder_id: null` puts it in the default "My Routines" folder.
  Exercise/set shape mirrors the workout body (template id + sets), with two
  routine-only additions: each exercise can carry `rest_seconds`, and each set can
  carry `rep_range: {"start": 8, "end": 12}` instead of (or alongside) a fixed `reps`
  — routine sets describe *targets*, not performed values.
- `PUT /v1/routines/{routineId}` — same shape as POST.

## Routine folders

- `GET /v1/routine_folders?page=&pageSize=` — max pageSize 10.
- `GET /v1/routine_folders/{folderId}`
- `POST /v1/routine_folders` — body `{"routine_folder": {"title": "..."}}`. New folder
  is inserted at index 0; other folders shift down.

## Exercise templates

- `GET /v1/exercise_templates?page=&pageSize=` — max pageSize 100. This is the full
  exercise library (built-in + custom). Prefer `scripts/hevy_templates.sh search <query>`
  over calling this directly — it caches the (large, ~450+ entry) list locally so you're
  not paging through it on every lookup. Run `hevy_templates.sh refresh` if the user has
  just created a custom exercise and it's not showing up in search yet.
- `GET /v1/exercise_templates/{exerciseTemplateId}` — one template by id.
- `POST /v1/exercise_templates` — create a custom exercise. Body:
  ```json
  {
    "exercise": {
      "title": "My Custom Exercise",
      "exercise_type": "weight_reps",
      "equipment_category": "barbell",
      "muscle_group": "chest",
      "other_muscles": ["biceps", "triceps"]
    }
  }
  ```
  See `CustomExerciseType`, `EquipmentCategory`, `MuscleGroup` enums in the raw spec
  (`references/openapi.json`) if you need the exact allowed values for these fields.

## Exercise history

- `GET /v1/exercise_history/{exerciseTemplateId}?start_date=&end_date=` — every set
  ever logged for that exercise, for progress tracking (e.g. "what's my bench PR
  trend"). Dates are optional filters, ISO 8601.

## Body measurements

- `GET /v1/body_measurements?page=&pageSize=`
- `GET /v1/body_measurements/{date}` — date is `YYYY-MM-DD`.
- `POST /v1/body_measurements` — body `{"body_measurement": {"date": "YYYY-MM-DD", ...}}`.
  Returns 409 if an entry already exists for that date — use PUT to edit it instead.
- `PUT /v1/body_measurements/{date}` — **replaces the whole entry**: any field you omit
  gets set to null, it does not merge. If you're changing one field, fetch the existing
  entry first and send all its values back plus your change.
  Fields (all nullable numbers except `date`): `weight_kg`, `lean_mass_kg`,
  `fat_percent`, `neck_cm`, `shoulder_cm`, `chest_cm`, `left_bicep_cm`,
  `right_bicep_cm`, `left_forearm_cm`, `right_forearm_cm`, `abdomen`, `waist`,
  `hips`, `left_thigh`, `right_thigh`, `left_calf`, `right_calf`.

## User info

- `GET /v1/user/info` — `{"id", "username", "name", "url", "weight_unit", "distance_unit"}`.
  Check this before displaying/logging weights to know which unit the user thinks in.

## Full spec

The complete OpenAPI schema (every field, every enum) is saved at
`references/openapi.json` if you need something not summarized above.
