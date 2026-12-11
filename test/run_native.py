"""Run hardware-independent regression checks using Zig's C++ compiler."""
import argparse
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--compiler", default="zig")
args = parser.parse_args()
repo = Path(__file__).resolve().parent.parent
output = repo / ".pio" / "native-tests"
output.mkdir(parents=True, exist_ok=True)

for name, sources in (
    ("regression", ("com",)),
    ("eeprom_config_test", ("eeprom_config",)),
    ("shutdown_test", ("dpll_controller", "sonication_controller")),
):
    binary = output / (name + (".exe" if sys.platform == "win32" else ""))
    subprocess.run([
        args.compiler, "c++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-I" + str(repo / "test/native/stubs"), "-I" + str(repo / "include"),
        "-I" + str(repo / "lib/AD9833-Library-Arduino-master"),
        str(repo / f"test/native/{name}.cpp"),
        *(str(repo / f"src/{source}.cpp") for source in sources),
        "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
