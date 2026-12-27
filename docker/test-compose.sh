#!/usr/bin/env bash
set -euo pipefail
for service in mathematical mathematical-headless moveit moveit-headless; do
    docker compose config --services | grep -Fx "$service" >/dev/null
done

check() {
    local service=$1 expected=$2 before
    before=$(docker compose run --rm -T --entrypoint bash "$service" -ec '
        if [[ -f "$1" ]]; then wc -c < "$1"; else echo 0; fi
    ' bash "/output/$service.log")
    docker compose run --rm -T "$service" | awk -v expected="$expected" '
        { print }
        $0 == expected { found = 1 }
        END { exit !found }
    '
    docker compose run --rm -T --entrypoint tail "$service" -c "+$((before + 1))" \
        "/output/$service.log" | grep -Fx "$expected"
}
if (( $# == 0 )); then
    set -- mathematical moveit
fi
for target in "$@"; do
    case "$target" in
        mathematical) check mathematical-headless '8/8 marks PASS' ;;
        moveit) check moveit-headless 'PASS loaded ompl_interface/OMPLPlanner' ;;
        *) echo "Unknown target $target" >&2; exit 2 ;;
    esac
done
