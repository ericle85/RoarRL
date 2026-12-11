#!/usr/bin/env bash
set -euo pipefail

if [[ $# == 0 || $1 == --help ]]; then
    printf '%s\n' 'Usage: bash tune_policy.sh [--best] CHECKPOINT_OR_RUN_DIR [--rules competition|training] [--sweep|--grid FILE] [--workers N]' 'Use --best with a training run directory to select its best recorded checkpoint.' 'Either path can be host:/absolute/path to copy the policy files over SSH.'
    exit 0
fi

root=$(cd -- "$(dirname -- "$0")/../.." && pwd)
best=false
if [[ $1 == --best ]]; then
    best=true
    shift
fi
checkpoint=${1:?checkpoint or run directory required}
shift
best_steps() {
    python3 -c 'import json, sys; n = json.load(open(sys.argv[1]))["best_steps"]; assert type(n) is int and n > 0; print(n)' "$1"
}

if [[ $checkpoint == *:/* ]]; then
    scratch=$(mktemp -d)
    trap 'rm -rf "$scratch"' EXIT
    saved_best=
    if $best; then
        scp -q -- "$checkpoint/three_lap_eval.json" "$scratch/"
        steps=$(best_steps "$scratch/three_lap_eval.json")
        saved_best="$checkpoint/best_three_lap/$steps"
        checkpoint="$checkpoint/data/checkpoints/*/$steps"
    fi
    local_checkpoint="$scratch/${checkpoint##*/}"
    mkdir "$local_checkpoint"
    if { [[ -z $saved_best ]] || ! scp -q -- "$saved_best/PPO_POLICY.pt" "$saved_best/BOOK_KEEPING_VARS.json" "$local_checkpoint/" 2>/dev/null; } \
        && ! scp -q -- "$checkpoint/PPO_POLICY.pt" "$checkpoint/BOOK_KEEPING_VARS.json" "$local_checkpoint/"; then
        printf '%s\n' 'Could not copy the checkpoint. The training run may have pruned it.' >&2
        exit 1
    fi
    checkpoint=$local_checkpoint
elif $best; then
    steps=$(best_steps "$checkpoint/three_lap_eval.json")
    if [[ -d $checkpoint/best_three_lap/$steps ]]; then
        checkpoint="$checkpoint/best_three_lap/$steps"
    else
        shopt -s nullglob
        candidates=("$checkpoint"/data/checkpoints/*/"$steps")
        shopt -u nullglob
        if [[ ${#candidates[@]} != 1 ]]; then
            printf 'Expected one retained checkpoint for best step %s; found %s.\n' "$steps" "${#candidates[@]}" >&2
            exit 1
        fi
        checkpoint=${candidates[0]}
    fi
fi
checkpoint=$(cd -- "$checkpoint" && pwd)
test -s "$checkpoint/PPO_POLICY.pt" && test -s "$checkpoint/BOOK_KEEPING_VARS.json"

args=("$@")
mounts=(-v "$root:/repo:ro" -v "$checkpoint:/checkpoints/${checkpoint##*/}:ro")
for ((i=0; i<${#args[@]}; i++)); do
    if [[ ${args[i]} == --grid ]]; then
        grid=${args[i+1]:?--grid requires a file}
        grid="$(cd -- "$(dirname -- "$grid")" && pwd)/$(basename -- "$grid")"
        test -f "$grid"
        mounts+=(-v "$grid:/grid.json:ro")
        args[i+1]=/grid.json
        break
    fi
done

docker build --platform linux/amd64 -f "$root/RoarSim/Dockerfile" -t roarsim "$root" >&2
docker build --platform linux/amd64 -t roarsim-checkpoint-eval - <<'EOF' >&2
FROM roarsim
RUN python3 -m pip install --no-cache-dir --index-url https://download.pytorch.org/whl/cpu torch==2.7.1
ENV OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
EOF
docker run --rm --platform linux/amd64 "${mounts[@]}" roarsim-checkpoint-eval python3 -u \
    /repo/roarsim_research/tools/tune_policy.py "/checkpoints/${checkpoint##*/}" ${args[@]+"${args[@]}"}
