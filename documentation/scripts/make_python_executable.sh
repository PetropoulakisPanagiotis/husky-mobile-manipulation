#!/usr/bin/env bash
# Optional developer utility. The normal simulator build does not require it.
set -euo pipefail

printf '%s\n' 'Select a package or script directory in your checkout.' \
    'For example, from the repository root use ros2_ws/src/mybotshop/hsky_mujoco/scripts.'
read -r -p "Base directory: " base
case "$base" in
    '~') base="$HOME" ;;
    '~/'*) base="$HOME/${base:2}" ;;
esac
if [[ ! -d "$base" ]]; then
    printf 'Directory not found: %s\n' "$base" >&2
    exit 1
fi
base="$(realpath -- "$base")"

# Match the immediate parent only. Keep quoted characters and spaces in names.
read -r -p "Parent folders, e.g. scripts,nodes (blank for all): " filter
allowed=()
IFS=, read -ra folders <<< "$filter"
for folder in "${folders[@]}"; do
    folder="${folder#"${folder%%[![:space:]]*}"}"
    folder="${folder%"${folder##*[![:space:]]}"}"
    if [[ -n "$folder" ]]; then allowed+=("$folder"); fi
done
if [[ -n "${filter//[[:space:]]/}" && ${#allowed[@]} -eq 0 ]]; then
    echo 'Enter at least one folder name or leave the filter blank.' >&2
    exit 2
fi

parent_is_allowed() {
    local parent="${1%/*}" folder
    if (( ${#allowed[@]} == 0 )); then return 0; fi
    for folder in "${allowed[@]}"; do
        if [[ "${parent##*/}" == "$folder" ]]; then return 0; fi
    done
    return 1
}

# Stop on a failed scan instead of applying changes to a partial result.
candidates="$(mktemp)"
trap 'rm -f -- "$candidates"' EXIT
find "$base" \
    -type d \( -name .git -o -name build -o -name install -o -name log -o -name __pycache__ \) -prune -o \
    -type f -name '*.py' ! -name '__init__.py' -print0 > "$candidates"

files=()
while IFS= read -r -d '' file; do
    if parent_is_allowed "$file" && [[ ! -x "$file" ]]; then
        files+=("$file")
    fi
done < "$candidates"

if (( ${#files[@]} == 0 )); then
    echo "No matching Python files need execute permissions."
    exit 0
fi
printf 'Files to change (%d)\n' "${#files[@]}"
printf '  %q\n' "${files[@]}"
read -r -p "Make all listed files executable (chmod a+x)? [y/N]: " answer
case "${answer,,}" in
    y|yes) ;;
    *) echo "Cancelled. Nothing was changed."; exit 0 ;;
esac

for file in "${files[@]}"; do
    chmod a+x -- "$file"
done
printf 'Updated %d files.\n' "${#files[@]}"
