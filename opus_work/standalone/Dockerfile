FROM ubuntu:22.04
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        clang make git ca-certificates python3.10 python3-pip \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir 'numpy==1.24.4' 'gymnasium==0.29.1' 'pyserde==0.10.4' 'numba==0.59.1' \
        scipy transforms3d pydantic pillow pyyaml tomli tomli-w msgpack shapely
RUN git config --global --add safe.directory '*'
