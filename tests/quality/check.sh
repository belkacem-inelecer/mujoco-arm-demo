#!/usr/bin/env bash
set -euo pipefail

root=$(git rev-parse --show-toplevel)
cd "$root"

tool_dir=$(mktemp -d)
trap 'rm -rf "$tool_dir"' EXIT
bash tests/quality/install-hadolint.sh "$tool_dir"
PATH="$tool_dir:$PATH" python -m pre_commit run --all-files
docker compose config -q
doxygen Doxyfile
