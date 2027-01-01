#!/usr/bin/env bash
set -euo pipefail

destination=${1:?Pass the directory where hadolint should be installed}
version=2.20.0
expected=dd80566ef40c34262073b2a01cef83e1d7c7aabafcc389723cc8e2d8a1688c3a
temporary=$(mktemp)
trap 'rm -f "$temporary"' EXIT
curl -fsSL "https://github.com/hadolint/hadolint/releases/download/v${version}/hadolint-linux-x86_64" \
    -o "$temporary"
printf '%s  %s\n' "$expected" "$temporary" | sha256sum --check --status
install -D -m 0755 "$temporary" "$destination/hadolint"
