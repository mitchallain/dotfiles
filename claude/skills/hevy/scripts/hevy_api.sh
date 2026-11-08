#!/usr/bin/env bash
# Thin authenticated wrapper around the Hevy REST API.
#
# Usage:
#   hevy_api.sh METHOD PATH [JSON_BODY]
#
# Examples:
#   hevy_api.sh GET /v1/workouts?page=1&pageSize=10
#   hevy_api.sh GET /v1/workouts/count
#   hevy_api.sh POST /v1/workouts '{"workout": {...}}'
#   hevy_api.sh PUT /v1/routines/abc123 '{"routine": {...}}'
#
# PATH must start with /v1/... (see references/api.md for the full endpoint list).
# JSON_BODY is optional and only used for POST/PUT. Pass it as a single-quoted
# string, or use @filename.json to read the body from a file.
#
# Prints the raw JSON response to stdout. Non-2xx responses still print the
# response body (so callers can see the API's error message) and the script
# exits non-zero.

set -euo pipefail

BASE_URL="https://api.hevyapp.com"

METHOD="${1:?Usage: hevy_api.sh METHOD PATH [JSON_BODY]}"
API_PATH="${2:?Usage: hevy_api.sh METHOD PATH [JSON_BODY]}"
BODY="${3:-}"

if [[ -z "${HEVY_KEY:-}" ]]; then
  echo "Error: HEVY_KEY environment variable is not set." >&2
  echo "Get a key at https://hevy.com/settings?developer (requires Hevy Pro)." >&2
  exit 1
fi

if [[ "$API_PATH" != /v1/* ]]; then
  echo "Error: PATH must start with /v1/ (got: $API_PATH)" >&2
  exit 1
fi

CURL_ARGS=(-sS -X "$METHOD" "${BASE_URL}${API_PATH}" -H "api-key: ${HEVY_KEY}" -w "\n%{http_code}")

if [[ -n "$BODY" ]]; then
  CURL_ARGS+=(-H "Content-Type: application/json")
  if [[ "$BODY" == @* ]]; then
    CURL_ARGS+=(--data-binary "$BODY")
  else
    CURL_ARGS+=(-d "$BODY")
  fi
fi

RESPONSE="$(curl "${CURL_ARGS[@]}")"
HTTP_CODE="$(tail -n1 <<<"$RESPONSE")"
RESPONSE_BODY="$(sed '$d' <<<"$RESPONSE")"

echo "$RESPONSE_BODY"

if [[ "$HTTP_CODE" -lt 200 || "$HTTP_CODE" -ge 300 ]]; then
  echo "Error: HTTP $HTTP_CODE" >&2
  exit 1
fi
