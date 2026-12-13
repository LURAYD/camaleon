# SPDX-FileCopyrightText: © 2026 Luis Gonzalez (Camaleon)
# SPDX-FileCopyrightText: © 2026 Mike Kovetsky (protoemu, Apache-2.0)
# SPDX-FileCopyrightText: © 2026 Ken Pettit (ihp-um-janestreet-prism, Apache-2.0)
# SPDX-License-Identifier: Apache-2.0
"""
LibreLane plugin for Camaleon (tt_um_lurayd_camaleon):
1. ExtendPowerStripes: runs full-height Metal4 VPWR/VGND stripes over the IHP
   512x32 SRAM macro's own supply columns so VDD!, VDDARRAY!, and VSS! are
   powered and Tiny Tapeout's pin_check passes.
2. BuffersOnSramPins: places one sg13cmos5l_buf_2 beside each of the 76 live
   input pins and 32 output pins of the SRAM macro (post-CTS, pre-hold-repair)
   so slow-corner input slew (<= 0.5952 ns) and output max-cap (<= 0.064 pF)
   pass across all corners.
3. DiodesOnSramPins: places sg13cmos5l_antennanp/A diodes on every SRAM input
   net (at the buffer input where the long wire ends) before global routing.
4. Netgen LVS JSON escape fix for IHP SRAM power pins (\VDD!, \VSS!, \VDDARRAY!).

Adapted from Ken Pettit's ihp-um-janestreet-prism and Mike Kovetsky's
librelane_plugin_proteus (both Apache-2.0).
"""
import json as _json
import os
import re as _re
import types as _types
from decimal import Decimal

from librelane.config import Variable
from librelane.steps import Step
from librelane.steps.odb import OdbpyStep
from librelane.steps.openroad import DetailedPlacement
from librelane.steps.step import CompositeStep

import librelane.steps.netgen as _netgen

HERE = os.path.dirname(os.path.abspath(__file__))
MACRO_PREFIX = "RM_IHPSG13"
PIN_NET_PREFIX = "sram_pin_net_"


@Step.factory.register()
class ExtendPowerStripes(OdbpyStep):
    """Run full-height Metal4 VPWR/VGND stripes over the IHP SRAM macro columns."""

    id = "Camaleon.ExtendPowerStripes"
    name = "Extend Power Stripes Over the SRAM Macro"

    config_vars = [
        Variable("EXTEND_STRIPES_LAYER", str, "The tile's vertical single-layer PDN layer.", default="Metal4"),
        Variable(
            "EXTEND_STRIPES_SRAM_LAYER",
            str,
            "Layer of the IHP SRAM power columns (Metal4 on CMOS5L).",
            default="Metal4",
        ),
        Variable(
            "EXTEND_STRIPES_CLEARANCE",
            Decimal,
            "Spacing kept between a drawn stripe and opposite-polarity rails/pins.",
            units="µm",
            default=Decimal("0.24"),
        ),
        Variable(
            "EXTEND_STRIPES_STACK_PITCH",
            Decimal,
            "Spacing of via stacks along an SRAM power column.",
            units="µm",
            default=Decimal("10"),
        ),
        Variable(
            "EXTEND_STRIPES_PIN_FACE_MARGIN",
            Decimal,
            "No rail via stack within this distance of a macro edge carrying pins.",
            units="µm",
            default=Decimal("0"),
        ),
        Variable(
            "EXTEND_STRIPES_SRAM_ALL_COLUMNS",
            bool,
            "Put a stripe on every legal supply column of an IHP SRAM.",
            default=False,
        ),
        Variable(
            "EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER",
            bool,
            "In each bit-cell array of an IHP SRAM, add a VPWR/VGND pair on every other pair.",
            default=True,
        ),
    ]

    def get_script_path(self):
        return os.path.join(HERE, "odb_stripes.py")

    def get_command(self):
        cmd = super().get_command() + [
            "--layer",
            self.config["EXTEND_STRIPES_LAYER"],
            "--sram-layer",
            self.config["EXTEND_STRIPES_SRAM_LAYER"],
            "--clearance",
            str(self.config["EXTEND_STRIPES_CLEARANCE"]),
            "--stack-pitch",
            str(self.config["EXTEND_STRIPES_STACK_PITCH"]),
            "--pin-face-margin",
            str(self.config["EXTEND_STRIPES_PIN_FACE_MARGIN"]),
        ]
        cmd += ["--sram-all-columns" if self.config["EXTEND_STRIPES_SRAM_ALL_COLUMNS"] else "--sram-grid-columns"]
        if self.config["EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER"]:
            cmd += ["--sram-array-every-other"]
        return cmd


@Step.factory.register()
class SramPinBufferPlacement(OdbpyStep):
    """Place one SRAM_PIN_BUFFER_CELL beside every live signal pin of the SRAM macro."""

    id = "Camaleon.SramPinBufferPlacement"
    name = "Buffers on SRAM Signal Pins"

    config_vars = [
        Variable(
            "SRAM_PIN_BUFFER_CELL",
            str,
            "Buffer cell placed beside each live signal pin of the IHP SRAM macro.",
            default="sg13cmos5l_buf_2",
        ),
    ]

    def get_script_path(self):
        return os.path.join(HERE, "odb_sram_buffers.py")

    def get_command(self):
        return super().get_command() + [
            "--buffer-cell",
            self.config["SRAM_PIN_BUFFER_CELL"],
            "--macro-prefix",
            MACRO_PREFIX,
            "--net-prefix",
            PIN_NET_PREFIX,
        ]


@Step.factory.register()
class BuffersOnSramPins(CompositeStep):
    """Place a buffer beside each of the 108 live signal pins of the SRAM, then legalize."""

    id = "Camaleon.BuffersOnSramPins"
    name = "Buffers on SRAM Pins"
    Steps = [SramPinBufferPlacement, DetailedPlacement]


@Step.factory.register()
class SramPinDiodePlacement(OdbpyStep):
    """Place one DIODE_CELL per SRAM input at the end of its long wire."""

    id = "Camaleon.SramPinDiodePlacement"
    name = "Diodes on SRAM Input Pins"

    def get_script_path(self):
        return os.path.join(HERE, "odb_sram_diodes.py")

    def get_command(self):
        cell, pin = self.config["DIODE_CELL"].split("/")
        return super().get_command() + [
            "--diode-cell",
            cell,
            "--diode-pin",
            pin,
            "--macro-prefix",
            MACRO_PREFIX,
            "--net-prefix",
            PIN_NET_PREFIX,
        ]


@Step.factory.register()
class DiodesOnSramPins(CompositeStep):
    """Place antenna diodes on every SRAM input pin (or its buffer input), then legalize."""

    id = "Camaleon.DiodesOnSramPins"
    name = "Diodes on SRAM Pins"
    Steps = [SramPinDiodePlacement, DetailedPlacement]


# Repair Netgen's stray backslash escape on IHP SRAM power pins (\VDD!, \VSS!, \VDDARRAY!)
_BAD_ESCAPE = _re.compile(r'\\(\\|[^"\\/bfnrtu])')


def _repair_escapes(s):
    return _BAD_ESCAPE.sub(lambda m: "\\\\" if m.group(1) == "\\" else "\\\\" + m.group(1), s)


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
