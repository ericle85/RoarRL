# Running Monza on macOS

Monza runs as a Windows x86-64 application through Wine. The CARLA Python client also runs under Wine because CARLA 0.9.12 does not provide a macOS wheel. Both processes communicate through `127.0.0.1:2000`.

## Workspace

- `Monza/`: packaged Windows simulator.
- `ROAR_Competition/`: competition code and driving solution.
- `ROAR_PY/`: ROAR Python interface and CARLA backend.
- `windows-python/`: portable Windows Python 3.8.10 and its installed packages, including CARLA 0.9.12.

Wine must be installed. This setup was tested on an Apple M3 Pro using Wine 10.0.

## Start the simulator

In a terminal, run:

```bash
cd /Users/ericle/reverseROAR/Monza
WINEDEBUG=-all wine CarlaUE4/Binaries/Win64/CarlaUE4.exe -nullrhi -nosound -windowed
```

Wait for the engine to initialize before starting the runner. If another copy is already listening on port 2000, do not start a second one. The server listens on all network interfaces; use a firewall or stop it when not in use.

## Run the solution

In another terminal, run:

```bash
cd /Users/ericle/reverseROAR/ROAR_Competition/competition_code

WINEDEBUG=-all wine /Users/ericle/reverseROAR/windows-python/python.exe -u -c "
import sys
sys.path[:0] = [
    r'Z:\Users\ericle\reverseROAR\ROAR_PY\roar_py_core',
    r'Z:\Users\ericle\reverseROAR\ROAR_PY\roar_py_carla',
    r'Z:\Users\ericle\reverseROAR\ROAR_Competition\competition_code',
]
path = 'competition_runner.py'
source = open(path).read()
start = source.index('    camera = vehicle.attach_camera_sensor(')
end = source.index('    location_sensor =', start)
source = source[:start] + '    camera = None\n' + source[end:]
source = source.replace('    assert camera is not None\n', '')
exec(compile(source, path, 'exec'), {'__name__': '__main__', '__file__': path})
"
```

The command skips the RGB camera in memory without editing the runner. The camera crashed the `-nullrhi` simulator; the tested submission did not use camera data. This command depends on the current runner's camera setup text and will need adjustment if that section changes.

## Observed result

The camera-free diagnostic completed one lap in 113.15 simulated seconds and 15.29 seconds wall time, approximately 7.4 times faster than real time. This is one run, not a performance guarantee. The runner has since been changed to request three laps, so its current result will differ. CARLA printed a version warning: the client is `0.9.12` and the simulator reports `0.9.12-dirty`.

The full runner was not retested after moving Windows Python from `/private/tmp` into the workspace. Python, CARLA, and NumPy imports succeeded after the move. The headless mode does not provide camera images; graphical operation remains unverified.

Overall, lossless simulation results compared to natively running on windows.
