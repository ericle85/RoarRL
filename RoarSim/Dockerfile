FROM ubuntu:22.04 AS runtime
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        clang make git ca-certificates python3.10 python3-pip \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir 'numpy==1.24.4' 'gymnasium==0.29.1' 'pyserde==0.10.4' 'numba==0.59.1' \
        scipy transforms3d pydantic pillow pyyaml tomli tomli-w msgpack shapely
RUN git config --global --add safe.directory '*'

FROM runtime AS simulator
COPY . /tmp/roarsim
RUN sh /tmp/roarsim/RoarSim/build.sh \
    && cp /tmp/roarsim/RoarSim/build/standalone_linux/libroarsim.so /tmp/roarsim/RoarSim/data/linux/ \
    && python3 -m pip install --no-cache-dir /tmp/roarsim \
    && data="$(python3 -c 'from pathlib import Path; import RoarSim; print(Path(RoarSim.__file__).parent / "data")')" \
    && install /tmp/roarsim/RoarSim/build/standalone_linux/speed_test "$data/linux/speed_test" \
    && ln -s "$data/linux/speed_test" /usr/local/bin/speed_test \
    && rm -rf /tmp/roarsim
WORKDIR /work
CMD ["python3", "-c", "from monza_env import MonzaEnv; env = MonzaEnv(); observation, _ = env.reset(); env.step([0, 0.5, 0, 0, 0]); env.close(); print('RoarSim is ready')"]
