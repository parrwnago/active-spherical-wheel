#!/usr/bin/env bash
set -euo pipefail
tools_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
action="${1:-}"
if [[ -z "$action" ]]; then
  echo 'Usage: encoder.sh build|upload|capture|monitor [PowerShell options]' >&2
  exit 2
fi
shift
exec powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass \
  -File "$(wslpath -w "$tools_dir/encoder.ps1")" -Action "$action" "$@"
