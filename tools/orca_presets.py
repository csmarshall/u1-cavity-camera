"""
Flatten Snapmaker Orca presets so the headless CLI accepts them.

The CLI rejects thin presets that only name a parent ("process not compatible with printer"), so
each preset's `inherits` chain is resolved against the bundled system profiles and the user's
own presets, child keys winning. Files carry a UTF-8 BOM. The U1 process key
`wipe_tower_filament` makes the 2.4.1 CLI segfault, so it is dropped (Orca falls back to its default).
"""
import glob
import json
import logging
import os
from typing import Any

log = logging.getLogger("orca_presets")

APP = "/Applications/Snapmaker Orca.app"
CLI = APP + "/Contents/MacOS/Snapmaker_Orca"
SYSTEM = APP + "/Contents/Resources/profiles/Snapmaker"
USER = os.path.expanduser("~/Library/Application Support/Snapmaker_Orca/user/default")
DROP = {"wipe_tower_filament"}
# Preset bookkeeping keys, not settings
NOT_SETTINGS = {"name", "from", "type", "inherits", "instantiation", "setting_id", "print_settings_id", "filament_settings_id",
                "printer_settings_id", "compatible_printers", "compatible_printers_condition", "version", "is_custom_defined"}


def _index(kind: str) -> dict[str, str]:
    """{preset name: file} for one kind (machine, process, filament), user presets overriding system ones."""
    out = {}
    for root in (SYSTEM, USER):
        for path in glob.glob(os.path.join(root, kind, "**", "*.json"), recursive=True):
            try:
                with open(path, encoding="utf-8-sig") as f:
                    name = json.load(f).get("name")
            except (OSError, ValueError) as e:
                log.debug("skip %s: %s", path, e)
                continue
            if name:
                out[name] = path
    return out


def flatten(kind: str, name: str, overrides: dict[str, Any] | None = None) -> dict[str, Any]:
    """The preset `name` of `kind` with its whole inherits chain merged in, then `overrides` applied."""
    idx = _index(kind)
    chain, cur = [], name
    while cur:
        if cur not in idx:
            raise KeyError(f"{kind} preset {cur!r} not found (needed by {name!r})")
        with open(idx[cur], encoding="utf-8-sig") as f:
            d = json.load(f)
        chain.append(d)
        cur = d.get("inherits")
    out = {}
    for d in reversed(chain):
        out.update(d)
    out.pop("inherits", None)
    for k in DROP:
        out.pop(k, None)
    out["name"] = name
    out["from"] = "User"
    # The CLI matches a process's compatible_printers against the machine's printer_settings_id,
    # which the bundled U1 machine file leaves as a stale "MyToolChanger 0.4 nozzle - Copy"
    id_key = {"machine": "printer_settings_id", "process": "print_settings_id", "filament": "filament_settings_id"}[kind]
    out[id_key] = [name] if kind == "filament" else name
    # ... and still refuses the pair ("process not compatible with printer"), so the flattened
    # process and filaments drop the restriction; the caller picks a matching set explicitly
    if kind != "machine":
        out["compatible_printers"] = []
        out["compatible_printers_condition"] = ""
    if overrides:
        out.update(overrides)
    log.debug("Flattened %s %r from %d files", kind, name, len(chain))
    return out
