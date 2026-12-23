"""Connect the shared road adapter without extending the controller or recorder schema."""

import re
from pathlib import Path
from ddevsim.solver_api import parse_simfile
from .interface import TandemRoad
from .sti import WHEELS


def prepare(model, names, scene):
    par, sim = model / "run_all.par", model / "simfile.sim"
    text = par.read_text(encoding="utf8")
    lines = sim.read_text(encoding="utf8")
    names = tuple(names)
    if tuple(re.findall(r"(?m)^EXPORT\s+(\S+)", text)) != names:
        raise ValueError("unexpected native wheel telemetry")
    missing = tuple(
        f"{prefix}_{w}"
        for prefix in ("Yaw", "Roll")
        for w in WHEELS
        if f"{prefix}_{w}" not in names
    )
    if missing:
        n = len(names)
        text, count = re.subn(
            r"(?m)^END[ \t]*\n?\Z",
            "".join("EXPORT " + name + "\n" for name in missing) + "END\n",
            text,
        )
        lines, matches = re.subn(
            rf"(?m)^PORTS_EXP\s+{n}[ \t]*$", f"PORTS_EXP {n + len(missing)}", lines
        )
        if count != 1 or matches != 1:
            raise ValueError("unexpected wheel telemetry ports")
        par.write_text(text, encoding="utf8")
        sim.write_text(lines, encoding="utf8")
    (wrapper,) = set(re.findall(r"(?m)^EXTERNAL_TIRE_MODULE_DLL (.+)$", text))
    ports = names + missing
    return ports, TandemRoad(
        ports, scene, Path(parse_simfile(sim)["DLLFILE"]), Path(wrapper.strip()), text
    )
