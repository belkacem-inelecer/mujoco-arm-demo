#!/usr/bin/env bash
set -euo pipefail
log="/output/$1.log"
shift
date -u '+--- %FT%TZ ---' >> "$log"
"$@" 2>&1 | tee -a "$log"
