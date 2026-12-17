#!/usr/bin/env bash
# Stop one previously launched simulation or Navigation process group.

set -euo pipefail

usage() {
    printf '%s\n' 'Usage: ros2_clean.sh [--dry-run] --pgid <process-group-id>'
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    usage
    exit 0
fi

dry_run=false
if [[ ${1:-} == --dry-run ]]; then
    dry_run=true
    shift
fi
if (( $# != 2 )) || [[ $1 != --pgid || ! $2 =~ ^[1-9][0-9]{0,9}$ ]] || (( $2 <= 1 || $2 > 2147483647 )); then
    usage >&2
    exit 2
fi
target_pgid=$2
own_pgid=$(ps -o pgid= -p "$$")
if (( target_pgid == own_pgid )); then
    printf 'Refusing to signal this shell process group (%s).\n' "$target_pgid" >&2
    exit 2
fi

group_members() {
    ps -ww -eo pid=,pgid=,euid=,stat=,args= |
        awk -v pgid="$target_pgid" '$2 == pgid && $4 !~ /^Z/'
}

require_owned_group() {
    if ! awk -v uid="$EUID" '$3 != uid { exit 1 }' <<<"$1"; then
        printf 'Process group %s has members owned by another user.\n' "$target_pgid" >&2
        return 2
    fi
}

wait_for_group_exit() {
    local deadline=$(( SECONDS + $1 ))
    while [[ -n "$(group_members)" ]]; do
        if (( SECONDS >= deadline )); then
            return 1
        fi
        sleep 0.1
    done
}

members=$(group_members)
if [[ -z $members ]]; then
    printf 'No live processes in group %s.\n' "$target_pgid"
    exit 0
fi
require_owned_group "$members"

printf 'Process group %s (PID PGID EUID STATE COMMAND)\n%s\n' "$target_pgid" "$members"
if $dry_run; then
    exit 0
fi

for step in INT:6 TERM:4 KILL:2; do
    sig=${step%:*}
    members=$(group_members)
    if [[ -z $members ]]; then
        break
    fi
    require_owned_group "$members"
    printf 'Sending SIG%s to process group %s.\n' "$sig" "$target_pgid"
    if ! kill -s "$sig" -- "-$target_pgid" && [[ -n "$(group_members)" ]]; then
        exit 1
    fi
    if wait_for_group_exit "${step#*:}"; then
        break
    fi
done

if [[ -n "$(group_members)" ]]; then
    printf 'Live processes remain in group %s.\n' "$target_pgid" >&2
    exit 1
fi
printf 'Process group %s stopped.\n' "$target_pgid"
