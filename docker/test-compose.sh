#!/usr/bin/env bash
set -euo pipefail
for service in mathematical mathematical-headless moveit moveit-headless; do
    docker compose config --services | grep -Fxq "$service"
done

check() {
    local service=$1 expected=$2 before
    before=$(docker compose run --rm -T --entrypoint bash "$service" -ec '
        if [[ -f "$1" ]]; then wc -c < "$1"; else echo 0; fi
    ' bash "/output/$service.log")
    docker compose run --rm -T "$service" | grep -Fx "$expected"
    docker compose run --rm -T --entrypoint tail "$service" -c "+$((before + 1))" \
        "/output/$service.log" | grep -Fx "$expected"
}
check mathematical-headless '8/8 marks PASS'
check moveit-headless 'PASS loaded ompl_interface/OMPLPlanner'
