# SPDX-FileCopyrightText: © 2026 Ken Pettit (ihp-um-janestreet-prism, Apache-2.0)
# SPDX-FileCopyrightText: © 2026 Mike Kovetsky (protoemu, Apache-2.0)
# SPDX-License-Identifier: Apache-2.0
#
# Place one antenna diode per signal input pin of the IHP SRAM macro (on the
# buffer input when odb_sram_buffers.py inserted a pin buffer).
import click
import odb

from reader import click_odb
from diodes import DiodeInserter


def long_wire_end(pin, net_prefix):
    """Terminal where the long wire ends: the buffer input if buffered."""
    if not pin.getNet().getName().startswith(net_prefix):
        return pin
    buf = next(t.getInst() for t in pin.getNet().getITerms() if t.isOutputSignal())
    return next(t for t in buf.getITerms() if t.isInputSignal())


class MacroPinDiodes(DiodeInserter):
    def __init__(self, reader, macro_prefix, net_prefix, **kwargs):
        super().__init__(reader, **kwargs)
        self.macro_prefix = macro_prefix
        self.net_prefix = net_prefix

    def execute(self):
        self.count = 0
        for inst in list(self.block.getInsts()):
            master = inst.getMaster()
            if not master.isBlock() or not master.getName().startswith(self.macro_prefix):
                continue
            n = moved = 0
            for it in inst.getITerms():
                if not it.isInputSignal():
                    continue
                net = it.getNet()
                if net is None or net.isSpecial():
                    continue
                end = long_wire_end(it, self.net_prefix)
                self.insert_diode(end.getNet(), end, None)
                n += 1
                moved += end is not it
            self.count += n
            print(f"[INFO] {inst.getName()}: diodes for {n} input pins, {moved} at pin buffer")


@click.command()
@click.option("-c", "--diode-cell", required=True, help="diode cell name")
@click.option("-p", "--diode-pin", required=True, help="diode cell pin")
@click.option("--macro-prefix", required=True, help="master name prefix of macros to protect")
@click.option("--net-prefix", required=True, help="name prefix of nets between buffers and pins")
@click_odb
def sram_diodes(reader, diode_cell, diode_pin, macro_prefix, net_prefix):
    di = MacroPinDiodes(
        reader,
        macro_prefix,
        net_prefix,
        diode_cell=diode_cell,
        diode_pin=diode_pin,
        side_strategy="pin",
        threshold_microns=0,
        port_protect_polarities=[],
        verbose=False,
    )
    di.execute()
    print(f"[INFO] inserted {di.count} diodes for {macro_prefix}* input pins")


if __name__ == "__main__":
    sram_diodes()
