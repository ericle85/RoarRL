#!/bin/sh
set -eu
host=${ROARSIM_HOST:-shrek@minipc-ubuntu}
cd "$(dirname "$0")"
run=$(git rev-parse --short HEAD)-$(date +%Y%m%d-%H%M%S)
dir="roarsim-runs/$run"
git diff --quiet HEAD || echo "warning: uncommitted changes are not included in $run" >&2
ssh "$host" "mkdir -p ~/$dir/src"
git archive HEAD | ssh "$host" "tar -x -C ~/$dir/src"
ssh "$host" "cd ~/$dir/src \
    && docker build -q --platform linux/amd64 -f RoarSim/Dockerfile -t roarsim . > /dev/null \
    && docker build -q -f RoarSim/Dockerfile.training -t roarsim-training:$run . > /dev/null \
    && docker run -d -t --name roarsim-train-$run --gpus all --shm-size=8g \
        -v ~/.netrc:/root/.netrc:ro -v ~/$dir:/out roarsim-training:$run $* > /dev/null"
echo "started $run on $host"
echo "logs:  ssh $host docker logs -f roarsim-train-$run"
echo "stop:  ssh $host docker stop roarsim-train-$run"
echo "files: $host:~/$dir"
