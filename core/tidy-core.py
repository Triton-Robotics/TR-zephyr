import json
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

database = Path("build/Infantry/compile_commands.json")
core = Path("core").resolve()
entries = []
if not database.is_file():
    sys.exit("Missing Infantry compilation database. Run make infantry-build first.")
for entry in json.loads(database.read_text()):
    source = (Path(entry["directory"]) / entry["file"]).resolve()
    if not source.is_relative_to(core) or source.suffix != ".cpp":
        continue
    args = shlex.split(entry["command"])
    # Use Clang's ARM intrinsics and keep the SDK's C++ headers.
    remove = {
        "-mfp16-format=ieee", "-fno-reorder-functions", "-mtp=soft",
        "-specs=picolibc.specs", "-fno-defer-pop", "--param=min-pagesize=0",
    }
    entry["arguments"] = [arg for arg in args if arg not in remove]
    del entry["command"]
    entries.append(entry)

if not entries:
    sys.exit("No core sources in the Infantry build. Run make infantry-build first.")


def write_database(directory):
    Path(directory, "compile_commands.json").write_text(json.dumps(entries))


def sdk_includes():
    compiler = os.environ.get("ZEPHYR_CXX", entries[0]["arguments"][0])
    flags = ["-mcpu=cortex-m4", "-mthumb", "-E", "-x", "c++", "-v", "-"]
    result = subprocess.run(
        [compiler, *flags], input="", capture_output=True, text=True,
        env={**os.environ, "LC_ALL": "C"},
    )
    if result.returncode:
        sys.exit(result.stderr)
    paths = []
    reading = False
    for line in result.stderr.splitlines():
        if line == "#include <...> search starts here:":
            reading = True
        elif line == "End of search list.":
            break
        elif reading:
            path = Path(line.strip()).resolve()
            # GCC's ARM intrinsic headers use builtins that Clang cannot parse.
            if path.name == "include" and "gcc" in path.parts:
                continue
            paths.extend(["--extra-arg=-isystem", f"--extra-arg={path}"])
    if not paths:
        sys.exit(f"Could not find Zephyr SDK include paths using {compiler}")
    return paths


def run_tidy(tidy, verbose):
    with tempfile.TemporaryDirectory() as directory:
        write_database(directory)
        sources = [entry["file"] for entry in entries]
        executable = [tidy] if Path(tidy).is_file() else shlex.split(tidy)
        command = [*executable, "-p", directory, *sdk_includes(), *sources]
        result = subprocess.run(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        if verbose or result.returncode:
            print(result.stdout, end="")
        else:
            for line in result.stdout.splitlines():
                if "warning:" in line or "error:" in line:
                    print(line)
        return result.returncode


if __name__ == "__main__":
    try:
        if sys.argv[1] == "--run":
            sys.exit(run_tidy(sys.argv[2], sys.argv[3] == "1"))
        # Support existing local Makefiles that only request the database.
        write_database(sys.argv[1])
        for entry in entries:
            print(entry["file"])
    except OSError as error:
        sys.exit(str(error))
