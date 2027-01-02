#!/usr/bin/env bash
set -euo pipefail

build_dir=${1:?Pass the directory containing compile_commands.json}
shift
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
if [[ ! -f "$build_dir/compile_commands.json" ]]; then
    printf 'Missing compilation database: %s/compile_commands.json\n' "$build_dir" >&2
    exit 2
fi
compiler=$(python3 - "$build_dir/compile_commands.json" <<'PY'
import json
import shlex
import sys

entry = json.load(open(sys.argv[1], encoding="utf-8"))[0]
command = entry.get("arguments") or shlex.split(entry["command"])
print(command[0])
PY
)
mapfile -t include_dirs < <(
    "$compiler" -E -x c++ - -v </dev/null 2>&1 |
        sed -n '/search starts here:/,/End of search list/{ /search starts here:/d; /End of search list/d; s/^ *//; p; }'
)
extra_args=()
extra_args+=(--extra-arg=-mmmx)
for directory in "${include_dirs[@]}"; do
    # Clang supplies its own intrinsic headers. GCC's compiler-internal headers
    # use builtins that are not part of Clang, so only share GCC's C++ library headers.
    if [[ "$directory" == */lib/gcc/*/include || "$directory" == */lib/gcc/*/include-fixed ]]; then
        continue
    fi
    extra_args+=(--extra-arg=-isystem "--extra-arg=$directory")
done
clang-tidy --quiet --config-file "$root/config/development-tools/clang-tidy.yaml" \
    -p "$build_dir" "${extra_args[@]}" "$@"
