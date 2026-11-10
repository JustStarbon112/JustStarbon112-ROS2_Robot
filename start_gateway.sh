#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_dir"

echo "Starting Raspberry Pi I/O gateway..."
echo "Keep this terminal open. Press Ctrl+C to stop the robot gateway."
exec ./pi/run_gateway.sh "$@"
