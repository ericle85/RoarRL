#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
work="$here/.."
oracle="$work/build/oracle"
scenes="$work/build/native_scenes"
out="$work/build/standalone_native"
arch -x86_64 "$out/layout" | diff "$here/layout_windows.txt" -
echo "layout $(wc -l < "$here/layout_windows.txt" | tr -d ' ') entries match windows"
for run in 0 1; do
    arch -x86_64 "$out/verify" "$scenes/scene_$run.bin" "$oracle/setup_$run.bin" \
        "$oracle/friction_$run.txt" "$oracle/substeps.bin" "$run" > "$out/verify_$run.log"
    cat "$out/verify_$run.log"
    case "$run" in 0) count=65710 ;; 1) count=65748 ;; esac
    grep -q "^verified $count substeps mismatches 0 " "$out/verify_$run.log"
done
sh "$here/run_closed_loop.sh" 0 1
sh "$here/run_closed_loop.sh" 1 0
