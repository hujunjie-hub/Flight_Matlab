"""Install validated MBD port sources into a Flight firmware candidate tree."""

import argparse
import json
from pathlib import Path
import re
import shutil


PORT_MANIFEST = Path(__file__).resolve().parent / "firmware" / "ports.json"
RUNTIME_SOURCES = {"rt_nonfinite.c", "rtGetInf.c", "rtGetNaN.c"}
LAND_SOURCE = "fms/quad_x4/flight_safety/fms_safety.c"
AUTHORITY_SOURCE = "fms/quad_x4/operator_authority/operator_authority.c"
LEGACY_SOURCES = {
    "inner": {"attitude_rate_control/rate_adrc.c", "control_allocation/control_allocation.c"},
    "outer": {"position_tracking/control_reference.c"},
}
SELECTION_BEGIN = "# BEGIN FLIGHT MBD PORTS"
SELECTION_END = "# END FLIGHT MBD PORTS"
SELECTION_ANCHOR = "    group.extend(DefineGroup(name, sources, depend=[dependency], CPPPATH=paths,"


def update_selection(source, groups):
    group_lines = []
    for group, paths in groups.items():
        group_lines.append(f"    if name == {group!r}:")
        if group == "Control":
            for prefix, replacements in LEGACY_SOURCES.items():
                group_lines.append(
                    f"        sources = [path for path in sources if path not in "
                    f"[{prefix} + '/' + filename for filename in {sorted(replacements)!r}]]"
                )
        group_lines.extend(["        sources = sources + [",
                            *(f"            {path!r}," for path in paths),
                            "        ]"])
    selection = "\n".join(["    " + SELECTION_BEGIN, *group_lines, "    " + SELECTION_END, ""])
    if SELECTION_BEGIN in source:
        before, separator, after = source.partition("    " + SELECTION_BEGIN)
        _, end, rest = after.partition("    " + SELECTION_END + "\n")
        if not separator or not end:
            raise ValueError("Cannot replace existing MBD source selection")
        return before + selection + rest
    if source.count(SELECTION_ANCHOR) != 1:
        raise ValueError("Review the firmware model source selection")
    if not all(repr(path) in source for paths in LEGACY_SOURCES.values() for path in paths):
        raise ValueError("Firmware Control sources have changed")
    return source.replace(SELECTION_ANCHOR, selection + SELECTION_ANCHOR, 1)


def replace_fms_functions(path, names, previously_staged):
    source = path.read_text(encoding="utf-8")
    for name in names:
        pattern = rf"(?ms)^(?:static uint(?:8|32)_t|void) {name}\([^;]*?\)\s*\{{.*?^\}}(?:\n\n|\n?\Z)"
        source, count = re.subn(pattern, "", source)
        if (count == 0 and not previously_staged) or count > 1:
            raise ValueError(f"Review the firmware definition of {name}")
    return source


def stage(flight, code):
    ports = json.loads(PORT_MANIFEST.read_text(encoding="utf-8"))["ports"]
    model = flight / "middleware" / "model"
    sconscript = model / "SConscript"
    generated = model / "generated_mbd"
    input_sources = {}
    groups = {"FlightManagement": [], "Control": []}
    runtime = {}
    shared = {}

    for definition in ports:
        port = definition["name"]
        required = {definition["source"], *(name + ".c" for name in definition["models"])}
        bundle = code / "flight_ports" / port
        files = sorted(path for path in bundle.iterdir() if path.suffix in {".c", ".h"})
        if not required.issubset(path.name for path in files):
            raise ValueError(f"Incomplete MBD export: {bundle}")
        group = definition["group"]
        for path in files:
            relative = Path(port) / path.name
            input_sources[relative] = path
            if path.suffix != ".c":
                continue
            selected = (Path("generated_mbd") / relative).as_posix()
            if path.name in RUNTIME_SOURCES:
                contents = re.sub(rb"/\*.*?\*/\s*", b"", path.read_bytes(), flags=re.S)
                if path.name in runtime:
                    if contents != runtime[path.name]:
                        raise ValueError(f"Incompatible generated C runtime source: {path}")
                    continue
                runtime[path.name] = contents
                shared[path.name] = selected
            else:
                groups[group].append(selected)

    source_selection = sconscript.read_text(encoding="utf-8")
    previously_staged = SELECTION_BEGIN in source_selection
    fms_replacements = {
        model / LAND_SOURCE: ("fms_land_dwell_us", "fms_land_tick"),
        model / AUTHORITY_SOURCE: ("fms_authority_update", "fms_nav_attitude_invalid",
                                   "fms_first_reference_pending", "fms_failsafe_update"),
    }
    fms_changes = {
        path: replace_fms_functions(path, names, previously_staged)
        for path, names in fms_replacements.items()
    }
    selection = update_selection(source_selection, groups)
    runtime_begin = "# BEGIN FLIGHT MBD RUNTIME"
    runtime_end = "# END FLIGHT MBD RUNTIME"
    selection = re.sub(rf"(?ms)^{runtime_begin}\n.*?^{runtime_end}\n", "", selection)
    anchor = "if GetDepend('FMS_ENABLE') or GetDepend('GUIDANCE_ENABLE'):"
    if selection.count(anchor) != 1:
        raise ValueError("Review the firmware group selection")
    # Compile the shared C runtime wherever either model owner is enabled.
    runtime_group = (
        f"{runtime_begin}\n"
        "if GetDepend('FMS_ENABLE') or GetDepend('CONTROLLER_ENABLE'):\n"
        f"    group.extend(DefineGroup('MbdRuntime', {list(shared.values())!r}, depend=[]))\n"
        f"{runtime_end}\n"
    )
    selection = selection.replace(anchor, runtime_group + anchor, 1)

    for relative, path in input_sources.items():
        destination = generated / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, destination)
    for path, source in fms_changes.items():
        path.write_text(source, encoding="utf-8")
    sconscript.write_text(selection, encoding="utf-8")
    (generated / "ports.json").write_text(json.dumps({
        "ports": [port["name"] for port in ports], "groups": groups, "runtime": list(shared.values()),
        "generated_files": sorted(path.as_posix() for path in input_sources),
    }, indent=2) + "\n", encoding="utf-8")
    print(f"Staged {len(ports)} MBD ports in {flight}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("flight_candidate", type=Path)
    parser.add_argument("--code", type=Path,
                        default=Path(__file__).resolve().parents[2] / "work/mbd_codegen/arm_stm32")
    options = parser.parse_args()
    stage(options.flight_candidate.resolve(), options.code.resolve())
