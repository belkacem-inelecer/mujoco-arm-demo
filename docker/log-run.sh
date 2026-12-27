#!/usr/bin/env bash
set -eu
log="/output/$1.log"
shift
date -u '+--- %FT%TZ ---' >> "$log"
exec "$@" > >(tee -a "$log") 2>&1
