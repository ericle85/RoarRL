#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
out="$here/../build/native_python"
python=${PYTHON_X86:-/usr/local/bin/python3.10}
arch -x86_64 "$python" -m venv "$out"
arch -x86_64 "$out/bin/python" -m pip install \
    'numpy==1.24.4' 'gymnasium==0.29.1' 'pyserde==0.10.4' 'numba==0.59.1' \
    scipy transforms3d pydantic pillow pyyaml tomli tomli-w msgpack shapely
printf '%s\n' '#!/bin/sh' 'here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)' 'exec arch -x86_64 "$here/bin/python" "$@"' > "$out/python-x86"
chmod +x "$out/python-x86"
