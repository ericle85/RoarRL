import platform
import sys

from setuptools import Distribution, setup
from wheel.bdist_wheel import bdist_wheel


if sys.platform not in ("darwin", "linux") or platform.machine().lower() not in ("x86_64", "amd64"):
    raise RuntimeError("RoarSim requires x86-64 Python on macOS or Linux; Apple Silicon requires x86-64 Python under Rosetta")


class BinaryDistribution(Distribution):
    def has_ext_modules(self):
        return True


class BinaryWheel(bdist_wheel):
    def get_tag(self):
        python, abi, platform_tag = super().get_tag()
        return python, abi, platform_tag.replace("universal2", "x86_64")


setup(
    name="roarsim",
    version="0.1.0",
    python_requires=">=3.10",
    install_requires=["numpy>=1.24,<3", "gymnasium>=0.29,<2", "numba>=0.59"],
    packages=["RoarSim", "RoarSim.src", "RoarSim.src.sim", "monza_env"],
    package_data={"RoarSim": ["data/*", "data/darwin/*", "data/linux/*"], "monza_env": ["viewer.html", "car_mesh.bin", "racing_line_313.csv"]},
    distclass=BinaryDistribution,
    cmdclass={"bdist_wheel": BinaryWheel},
)
