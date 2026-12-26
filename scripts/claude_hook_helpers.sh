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

# Walk the process tree to find an attached TTY
# Returns the TTY path (e.g. /dev/pts/0), or returns 1 if none found
find_active_tty() {
  local pid=$$
  for _ in 1 2 3 4 5; do
    pid=$(ps -p "$pid" -o ppid= 2>/dev/null | tr -d ' ')
    [ -z "$pid" ] && return 1
    local tty
    tty=$(ps -p "$pid" -o tty= 2>/dev/null | tr -d ' ')
    if [ -n "$tty" ] && [ "$tty" != "?" ] && [ -c "/dev/$tty" ]; then
      echo "/dev/$tty"
      return 0
    fi
  done
  return 1
}

# Strip control characters and OSC field delimiters from notification text
sanitize_osc_field() {
  printf '%s' "$1" | tr '\r\n\t;' '    ' | tr -d '\000-\037\177'
}

# Return 0 when running in a remote session (SSH/ET), including via live tmux env
is_remote_session() {
  if [ -n "${SSH_TTY:-}${SSH_CONNECTION:-}${SSH_CLIENT:-}${ET_VERSION:-}" ]; then
    return 0
  fi
  if [ -n "${TMUX:-}" ]; then
    local tmux_env
    tmux_env=$(tmux show-environment 2>/dev/null || true)
    if printf '%s\n' "$tmux_env" | grep -qE '^(SSH_TTY|SSH_CONNECTION|SSH_CLIENT|ET_VERSION)=.+'; then
      return 0
    fi
  fi
  return 1
}

# Return 0 when notifications should be sent via OSC 777 (Ghostty/WezTerm/iTerm or remote)
use_osc777_notifications() {
  if is_remote_session; then
    return 0
  fi
  if [ -n "${GHOSTTY_RESOURCES_DIR:-}${ITERM_SESSION_ID:-}${WEZTERM_PANE:-}" ]; then
    return 0
  fi
  case "${TERM_PROGRAM:-}" in
    ghostty|iTerm.app|WezTerm) return 0 ;;
  esac
  case "${TERM:-}" in
    xterm-ghostty*|wezterm*|rxvt-unicode*) return 0 ;;
  esac
  if [ -n "${TMUX:-}" ]; then
    local tmux_env client_terms
    tmux_env=$(tmux show-environment 2>/dev/null || true)
    if printf '%s\n' "$tmux_env" | grep -qE '^(GHOSTTY_RESOURCES_DIR|ITERM_SESSION_ID|WEZTERM_PANE)=.+'; then
      return 0
    fi
    client_terms=$(tmux list-clients -F '#{client_termname}' 2>/dev/null || true)
    if printf '%s\n' "$client_terms" | grep -qE '^(xterm-ghostty|wezterm|rxvt-unicode)'; then
      return 0
    fi
  fi
  return 1
}

# Send a notification via OSC 777 (remote or OSC-777-capable terminal) or notify-send (local desktop)
# Args: $1 = title, $2 = message, $3 = notification_type (optional), $4 = debug_log (optional)
send_notification() {
  local title="$1"
  local message="$2"
  local notification_type="${3:-}"
  local debug_log="${4:-}"

  if use_osc777_notifications; then
    local safe_title safe_message sent=0
    safe_title=$(sanitize_osc_field "$title")
    safe_message=$(sanitize_osc_field "$message")

    if [ -n "${TMUX:-}" ]; then
      local client_tty
      while IFS= read -r client_tty; do
        if [ -n "$client_tty" ] && [ -w "$client_tty" ]; then
          log_debug "$debug_log" "Sending OSC 777 to tmux client: $client_tty"
          if printf '\e]777;notify;%s;%s\a' "$safe_title" "$safe_message" > "$client_tty" 2>/dev/null; then
            sent=1
          fi
        fi
      done < <(tmux list-clients -F '#{client_tty}' 2>/dev/null)
      # Also flash in tmux status bar for when the terminal is focused
      tmux display-message "$safe_title: $safe_message" 2>/dev/null || true
      if [ "$sent" -eq 1 ] || is_remote_session; then
        return 0
      fi
    else
      local tty_path
      tty_path=$(find_active_tty)
      if [ -n "$tty_path" ] && [ -w "$tty_path" ]; then
        log_debug "$debug_log" "TTY found: $tty_path, sending OSC 777 notification"
        if printf '\e]777;notify;%s;%s\a' "$safe_title" "$safe_message" > "$tty_path" 2>/dev/null; then
          return 0
        fi
      fi
      if is_remote_session; then
        return 0
      fi
    fi
  fi

  if command -v notify-send >/dev/null 2>&1; then
    local icon
    icon=$(get_notification_icon "$notification_type")
    log_debug "$debug_log" "Sending desktop notification via notify-send"
    notify-send "$title" "$message" --icon="$icon" --expire-time="$NOTIFICATION_EXPIRE_TIME"
  fi
}

# Default notification expire time in milliseconds
# 10 seconds = 10000ms
NOTIFICATION_EXPIRE_TIME=10000
