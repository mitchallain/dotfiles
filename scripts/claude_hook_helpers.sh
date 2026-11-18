#!/usr/bin/env bash

# Shared helper functions for Claude Code hook scripts

# Validate that stdin is available and contains valid JSON
# Returns: 0 on success, 1 on failure
# Sets global variable: input (the JSON content)
validate_stdin_json() {
  # Check if stdin is available and not a terminal
  if [ -t 0 ]; then
    echo "Error: This script expects JSON data from Claude Code via stdin"
    return 1
  fi

  # Read all of stdin into a variable safely
  input=$(cat)

  # Validate JSON input
  if ! echo "$input" | jq -e . >/dev/null 2>&1; then
    echo "Error: Invalid JSON input"
    return 1
  fi

  return 0
}

# Get tmux pane information if running in tmux
# Returns: tmux info string (empty if not in tmux or on error)
get_tmux_info() {
  if [ -n "$TMUX_PANE" ]; then
    tmux display-message -p -t "${TMUX_PANE}" '#{session_name}:#{window_index}:#{window_name}' 2>/dev/null
  fi
}

# Return the debug log file path when CLAUDE_HOOK_DEBUG=1, or empty otherwise.
# Args: $1 = hook name (e.g. "notification", "stop")
get_hook_debug_log() {
  if [ "${CLAUDE_HOOK_DEBUG:-0}" != "1" ]; then
    return 0
  fi
  local hook_name="$1"
  local log_dir="${XDG_STATE_HOME:-$HOME/.local/state}/claude-hooks"
  echo "$log_dir/${hook_name}.log"
}

# Write a debug log entry (no-op when log_file is empty)
# Args: $1 = log file path, $2 = message
log_debug() {
  local log_file="$1"
  local message="$2"
  [ -z "$log_file" ] && return 0
  [ -L "$log_file" ] && return 1
  (umask 077 && printf '%s\n' "$message" >> "$log_file")
}

# Initialize a debug log file with timestamp (no-op when log_file is empty)
# Args: $1 = log file path
init_debug_log() {
  local log_file="$1"
  [ -z "$log_file" ] && return 0
  local log_dir
  log_dir="$(dirname "$log_file")"
  mkdir -p -m 700 "$log_dir" || return 1
  chmod 700 "$log_dir" 2>/dev/null || true
  [ -L "$log_file" ] && return 1
  (umask 077 && printf '%s - Script running\n' "$(date)" > "$log_file")
}

# Get appropriate notification icon based on context
# Args: $1 = notification type ("info"|"warning"|"error"|"success"|default)
# Returns: icon name for notify-send
get_notification_icon() {
  local notification_type="$1"

  case "$notification_type" in
    "info")
      echo "dialog-information"
      ;;
    "warning")
      echo "dialog-warning"
      ;;
    "error")
      echo "dialog-error"
      ;;
    "success")
      echo "emblem-default"
      ;;
    *)
      echo "terminal"
      ;;
  esac
}

# Default notification expire time in milliseconds
# 10 seconds = 10000ms
NOTIFICATION_EXPIRE_TIME=10000
