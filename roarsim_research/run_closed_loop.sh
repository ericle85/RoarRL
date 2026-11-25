#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
exec sh "$here/../RoarSim/tests/run_closed_loop.sh" "$@"
