# SPDX-License-Identifier: Apache-2.0
"""Written by chip. Steps of its own, and two repairs.

Moves the power stripes onto the supply columns of macros.

Where a block has one stripe layer, and a macro has its supply pins on the same
layer, LibreLane cuts every stripe short of the macro, which leaves it without
power. This step runs after OpenROAD.GeneratePDN and draws full-height stripes on
the macro's own columns instead. Where it comes from is in chip's NOTICE.
"""
import json as _json
import os
import re as _re
import types as _types

from librelane.steps import Step
from librelane.steps.odb import OdbpyStep
from librelane.steps.openroad import GeneratePDN

import librelane.steps.netgen as _netgen
import librelane.steps.yosys as _yosys

HERE = os.path.dirname(os.path.abspath(__file__))


@Step.factory.register()
class MacroStripes(OdbpyStep):
    id = "Chip.MacroStripes"
    name = "Power Stripes Over Macros"

    def get_script_path(self):
        return os.path.join(HERE, "odb_macro_stripes.py")


@Step.factory.register()
class CheckStripes(GeneratePDN):
    """Counts again what the power grid lacks, now that the macros have power."""

    id = "Chip.CheckStripes"
    name = "Check Stripes Over Macros"

    def get_script_path(self):
        return os.path.join(HERE, "check_stripes.tcl")


# Yosys keeps the word `signed` at the ports of the netlist, and OpenROAD stops there
# with a syntax error. A netlist of cells does no arithmetic, so the word means nothing.
_SIGNED = _re.compile(r"^(\s*(?:input|output|inout|wire)\s+)signed\s+", _re.M)
# The class that holds it has moved between versions.
_owner = next(k for k in _yosys.Synthesis.__mro__ if "run" in k.__dict__)
_synthesise = _owner.run


def _without_signed(self, *args, **kwargs):
    views, metrics = _synthesise(self, *args, **kwargs)
    for path in views.values():
        path = str(path)
        if path.endswith(".v") and os.path.isfile(path):
            with open(path, encoding="utf-8") as f:
                text = f.read()
            plain = _SIGNED.sub(r"\1", text)
            if plain != text:
                with open(path, "w", encoding="utf-8") as f:
                    f.write(plain)
    return views, metrics


_owner.run = _without_signed


# netgen writes the SRAM's power pin names (VDD!, VSS!, VDDARRAY!) into its
# LVS JSON with a stray backslash ("\VDD!"), which is not a valid JSON escape,
# so librelane.steps.netgen.LVS dies in json.loads before the LVS checker
# runs. Repair such escapes and retry.
_BAD_ESCAPE = _re.compile(r'\\(\\|[^"\\/bfnrtu])')


def _repair_escapes(s):
    return _BAD_ESCAPE.sub(
        lambda m: "\\\\" if m.group(1) == "\\" else "\\\\" + m.group(1), s
    )


def _loads_repairing_escapes(s, *args, **kwargs):
    try:
        return _json.loads(s, *args, **kwargs)
    except _json.JSONDecodeError:
        return _json.loads(_repair_escapes(s), *args, **kwargs)


_netgen.json = _types.SimpleNamespace(
    loads=_loads_repairing_escapes,
    load=_json.load,
    dumps=_json.dumps,
    dump=_json.dump,
    JSONDecodeError=_json.JSONDecodeError,
)
