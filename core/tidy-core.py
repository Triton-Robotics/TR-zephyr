import json
import shlex
import sys
from pathlib import Path

database = Path("build/Infantry/compile_commands.json")
core = Path("core").resolve()
entries = []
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
Path(sys.argv[1], "compile_commands.json").write_text(json.dumps(entries))
for entry in entries:
    print(entry["file"])
