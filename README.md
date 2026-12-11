# RoarRL

all of this is raw work so its going to be messy, beware of stale files


Reinforcement-learning and trajectory-optimization research for the
[ROAR Competition](https://github.com/ericle85/ROAR_Competition), built on a
custom Linux x86-64 racing simulator (`RoarSim`) and a Gymnasium environment
for the Monza track.

> The final shipped competition solution lives in
> [ROAR_Competition](https://github.com/ericle85/ROAR_Competition). This repo
> is the research playground that produced it.

## Layout

| Path | What it is |
|------|------------|
| `RoarSim/` | The simulator: PhysX-based racing sim, built from source in Docker (`RoarSim/Dockerfile`), with replay/state-hash tests and a native Python extension |
| `monza_env/` | Gymnasium environment: observation builder, reward function, done conditions, renderer, live HTML viewer |
| `roarsim_research/` | Research tooling: `bound/` (trajectory-bound optimization and inverse-control tools), `pipelines/`, `trials/`, `tools/` |
| `monza_research/` | Earlier exploration notes and findings (`APPROACHES.md`, `FINDINGS.md`) |
| `train.py`, `collector.py`, `ppo_eval*.py`, `train.sh` | PPO training entry points, checkpointing, and the three-lap evaluation schedule |
| `ga/` | Genetic-algorithm policy experiments (output only, not tracked) |

## Getting started

Build the simulator image (Linux x86-64, from the repository root):

```sh
docker build --platform linux/amd64 -f RoarSim/Dockerfile -t roarsim .
```

Smoke-test it:

```sh
docker run --rm --platform linux/amd64 roarsim smoke_test
```

Run the full test suite from a scratch checkout (replay and state-hash checks
must stay intact):

```sh
sh RoarSim/test.sh
```

Train PPO on Monza:

```sh
sh train.sh
```

For per-phase simulator timings, use `docker run --rm --entrypoint speed_test
roarsim` and `RoarSim/tests/bench.cpp`.

## Notes

- `RoarSim` targets **Linux x86-64 in Docker only**; do not build the macOS
  simulator or refresh the checked-in native libraries.
- `Monza/` (the CARLA assets) and `ROAR_PY/` are external, untracked
  dependencies; see `MONZA_SETUP.md`.
