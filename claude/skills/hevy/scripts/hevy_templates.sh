#!/usr/bin/env bash
# Cache and search Hevy's exercise template library.
#
# Exercise templates are how the API identifies exercises (every set you log
# references an exercise_template_id, not a free-text name). There's no
# search endpoint, so this script fetches the full paginated list once,
# caches it locally, and lets you grep it by title instead of paging through
# the API every time you need to find "Bench Press (Barbell)"'s ID.
#
# Usage:
#   hevy_templates.sh refresh          # (re)fetch all pages and update the cache
#   hevy_templates.sh search <query>   # case-insensitive substring match on title
#   hevy_templates.sh list             # dump the whole cache as id<TAB>title
#
# Requires jq. Uses hevy_api.sh (same directory) for authenticated requests.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/hevy"
CACHE_FILE="$CACHE_DIR/exercise_templates.json"

refresh() {
  mkdir -p "$CACHE_DIR"
  local page=1
  local page_count=1
  local tmp
  tmp="$(mktemp)"
  echo "[]" > "$tmp"

  while (( page <= page_count )); do
    local resp
    resp="$("$SCRIPT_DIR/hevy_api.sh" GET "/v1/exercise_templates?page=${page}&pageSize=100")"
    page_count="$(jq -r '.page_count' <<<"$resp")"
    jq -s '.[0] + .[1].exercise_templates' "$tmp" <(echo "$resp") > "${tmp}.next"
    mv "${tmp}.next" "$tmp"
    page=$((page + 1))
  done

  mv "$tmp" "$CACHE_FILE"
  echo "Cached $(jq 'length' "$CACHE_FILE") exercise templates to $CACHE_FILE" >&2
}

ensure_cache() {
  if [[ ! -f "$CACHE_FILE" ]]; then
    refresh
  fi
}

case "${1:-}" in
  refresh)
    refresh
    ;;
  search)
    QUERY="${2:?Usage: hevy_templates.sh search <query>}"
    ensure_cache
    jq -r --arg q "$QUERY" '
      .[] | select(.title | test($q; "i")) |
      "\(.id)\t\(.title)\t\(.primary_muscle_group)\t\(.equipment)"
    ' "$CACHE_FILE"
    ;;
  list)
    ensure_cache
    jq -r '.[] | "\(.id)\t\(.title)"' "$CACHE_FILE"
    ;;
  *)
    echo "Usage: hevy_templates.sh {refresh|search <query>|list}" >&2
    exit 1
    ;;
esac
