"""Run the EKF regression and the threaded simulated drivetrain integration."""

import os
from pathlib import Path
import shlex
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]


def main():
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    flags = ["-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", "-Iinclude"]
    with TemporaryDirectory(prefix="guantrain-host-") as directory:
        work = Path(directory)
        delayed = work / "delayed-wall"
        subprocess.run([
            *compiler, *flags, "tests/delayed_wall.cpp",
            "src/guantrain/localization/ekf.cpp", "src/guantrain/localization/distanceFusion.cpp",
            "-o", str(delayed),
        ], cwd=ROOT, check=True)
        subprocess.run([delayed], check=True, timeout=10)
        print("GuanTrain delayed wall-fusion regression passed", flush=True)

        integration = work / "integration"
        sources = sorted(path.relative_to(ROOT) for path in (ROOT / "src/guantrain").rglob("*.cpp"))
        subprocess.run([
            *compiler, *flags, "-pthread", "-Itests/stubs", "tests/integration.cpp",
            *sources, "-o", str(integration),
        ], cwd=ROOT, check=True)
        subprocess.run([integration], check=True, timeout=40)


if __name__ == "__main__":
    main()
