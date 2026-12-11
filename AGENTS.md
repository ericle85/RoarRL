# RoarSim: Docker only

Shipped solution is on the cloud at https://github.com/ericle85/ROAR_Competition

- For RoarSim work, target Linux x86-64 in Docker. Build from the repository root with `docker build --platform linux/amd64 -f RoarSim/Dockerfile -t roarsim .`. The image builds the simulator from source.
- Run the image smoke test and `RoarSim/test.sh` inside Linux Docker. Use a scratch checkout for the full suite and keep its replay and state-hash checks intact.
- Run performance tests inside Docker on `shrek@minipc-ubuntu`, not on emulated Docker Desktop. For raw simulator speed, run `docker run --rm --entrypoint speed_test roarsim`. Use `RoarSim/tests/bench.cpp` for per-phase timings; do not include `MonzaEnv.step()` unless asked to measure Python overhead.
- Do not build, benchmark, or refresh the macOS simulator or the checked-in native libraries unless explicitly requested.
