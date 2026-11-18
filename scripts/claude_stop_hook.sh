#!/usr/bin/env bash

# Source helper functions
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/claude_hook_helpers.sh"

# Validate stdin and get JSON input
if ! validate_stdin_json; then
  exit 1
fi

# Initialize debug log (only active when CLAUDE_HOOK_DEBUG=1)
debug_log=$(get_hook_debug_log "stop")
init_debug_log "$debug_log"

# Get the path to the conversation transcript
transcript_path=$(echo "$input" | jq -r '.transcript_path')
log_debug "$debug_log" "Transcript path: $transcript_path"

# Extract summary from transcript if available
if [ -f "$transcript_path" ]; then
  # Get the text content of the first user prompt in the session (string or block array)
  summary=$(jq -rn '
    first(
      inputs
      | select(.type == "user")
      | .message.content
      | if type == "string" then .
        elif type == "array" then map(select(.type == "text") | .text) | join(" ")
        else empty end
      | select(length > 0)
    )
    | gsub("\\s+"; " ")
    | .[0:100]
  ' "$transcript_path" 2>/dev/null)
  log_debug "$debug_log" "Extracted summary: $summary"
else
  log_debug "$debug_log" "Transcript file not found: $transcript_path"
fi

# Fallback if transcript missing or summary extraction failed
if [ -z "$summary" ] || [ "$summary" = "null" ]; then
  summary="Session complete"
  log_debug "$debug_log" "Using fallback summary"
fi

# Get tmux pane info if running in tmux
tmux_info=$(get_tmux_info)
if [ -n "$tmux_info" ]; then
  log_debug "$debug_log" "Tmux info: $tmux_info"
fi

# Send the notification for normal completion
notification_title="ClaudeCode Finished"
notification_message="Prompt starting with '$summary...' is complete."

if [ -n "$tmux_info" ]; then
  notification_message="$notification_message ($tmux_info)"
fi

icon=$(get_notification_icon "success")
notify-send "$notification_title" "$notification_message" --icon="$icon" --expire-time="$NOTIFICATION_EXPIRE_TIME"

exit 0
