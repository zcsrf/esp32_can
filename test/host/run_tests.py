#!/usr/bin/env python3
"""Tests the library on a PC, against a simulated TWAI driver and FreeRTOS.

    python test/host/run_tests.py --can-common <path to can_common/src>

Needs g++, clang++ or Visual Studio. Everything is built twice, as for IDF 5.5 and IDF 4.4, in a temporary folder.
This checks the logic only. Timing, interrupts and real concurrency still have to be tested on an ESP32.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
VSWHERE = Path(os.environ.get("ProgramFiles(x86)", "C:/")) / "Microsoft Visual Studio/Installer/vswhere.exe"


def visual_studio_env():
    """The environment that cl.exe needs, or None without Visual Studio."""
    if not VSWHERE.exists():
        return None
    found = subprocess.run([str(VSWHERE), "-latest", "-products", "*", "-requires",
                            "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath"],
                           capture_output=True, text=True).stdout.strip()
    vcvars = Path(found) / "VC/Auxiliary/Build/vcvars64.bat"
    if not found or not vcvars.exists():
        return None
    output = subprocess.run(f'"{vcvars}" >nul && set', shell=True, capture_output=True, text=True, errors="replace").stdout
    return dict(line.split("=", 1) for line in output.splitlines() if "=" in line)


def copy_can_common(source, target):
    """Copies can_common, with names for its unnamed unions. Visual Studio doesn't accept those with member functions."""
    target.mkdir()
    shutil.copy(source / "can_common.cpp", target)
    header = (source / "can_common.h").read_text(encoding="utf-8", errors="replace")
    parts = header.split("typedef union {")
    header = parts[0] + "".join(f"typedef union NamedUnion{i} {{{part}" for i, part in enumerate(parts[1:]))
    (target / "can_common.h").write_text(header, encoding="utf-8")


def build_command(compiler, includes, defines, out):
    source = str(HERE / "test_main.cpp")
    if compiler == "cl":
        return (["cl", "/nologo", "/EHsc", "/std:c++20", "/permissive", "/W0"] + [f"/I{i}" for i in includes] +
                [f"/D{d}" for d in defines] + [source, f"/Fo{out}/", f"/Fe{out}/tests.exe"])
    return ([compiler, "-std=gnu++2a", "-g", "-w"] + [f"-I{i}" for i in includes] + [f"-D{d}" for d in defines] +
            [source, "-o", f"{out}/tests.exe"])


def run_variant(name, defines, compiler, env, includes, tmp):
    out = Path(tmp) / name
    out.mkdir()
    build = subprocess.run(build_command(compiler, includes, defines, out), cwd=out, env=env, capture_output=True,
                           text=True, errors="replace", shell=compiler == "cl")
    exe = str(out / "tests.exe")
    if build.returncode != 0:
        return name, 0, 1, ["BUILD FAILED\n" + build.stdout + build.stderr]
    count = int(subprocess.run([exe], capture_output=True, text=True).stdout)

    def run(number):
        try:
            result = subprocess.run([exe, str(number)], capture_output=True, text=True, timeout=20)
        except subprocess.TimeoutExpired:
            return False, f"FAIL  test {number} timed out"
        if result.returncode == 0:
            return True, "ok    " + result.stdout.strip()
        reason = "" if result.returncode == 1 else f"\n      crashed with code {result.returncode}"
        return False, "FAIL  " + result.stdout.strip() + reason

    with ThreadPoolExecutor(4) as pool:
        results = list(pool.map(run, range(count)))
    return name, sum(ok for ok, _ in results), count, [text for _, text in results]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--can-common", required=True, help="the src folder of the can_common library")
    parser.add_argument("--src", default=str(HERE.parent.parent / "src"), help="the library sources to test")
    args = parser.parse_args()

    can_common = Path(args.can_common).resolve()
    if not (can_common / "can_common.cpp").exists():
        parser.error(f"there is no can_common.cpp in {can_common}")

    env = None
    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        env = visual_studio_env()
        if not env:
            sys.exit("No C++ compiler found. Install g++, clang++ or Visual Studio.")
        compiler = "cl"

    variants = {"IDF 5.5": [], "IDF 4.4": ["MOCK_OLD_IDF"]}
    failed = False
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        copy_can_common(can_common, Path(tmp) / "can_common")
        includes = [HERE / "mock", Path(args.src).resolve(), Path(tmp) / "can_common"]
        with ThreadPoolExecutor() as pool:
            jobs = [pool.submit(run_variant, name, defines, compiler, env, includes, tmp) for name, defines in variants.items()]
            for job in jobs:
                name, passed, count, lines = job.result()
                print(f"{name}: {passed}/{count} passed")
                print("\n".join("  " + line for line in lines))
                failed |= passed != count
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
