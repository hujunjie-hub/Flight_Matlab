"""Read the firmware contract from the DLL and record its build identity."""

import ctypes
import json
from pathlib import Path
import subprocess
import sys


def main(flight: Path, dll: Path) -> None:
    runtime = ctypes.CDLL(str(dll))
    runtime.fmt_flight_nav_width.restype = ctypes.c_uint
    runtime.fmt_flight_contract_revision.restype = ctypes.c_uint
    revision = runtime.fmt_flight_contract_revision()
    git = ["git", "-C", str(flight)]
    commit = subprocess.check_output([*git, "rev-parse", "HEAD"], text=True).strip()
    dirty = bool(subprocess.check_output(
        [*git, "status", "--porcelain", "--untracked-files=no"], text=True).strip())
    manifest = {
        "flight_commit": commit,
        "flight_worktree_modified": dirty,
        "product_contract_revision": f"{revision:#010x}",
        "navigation_frame_bytes": runtime.fmt_flight_nav_width(),
    }
    output = dll.with_name("flight_build.json")
    output.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Flight {commit[:8]} · contract {revision:#010x} · "
          f"navigation frame {manifest['navigation_frame_bytes']} bytes")


if __name__ == "__main__":
    main(*(Path(value).resolve() for value in sys.argv[1:]))
