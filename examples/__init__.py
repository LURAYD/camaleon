"""Example programs. See README.md in this folder."""

from model.isa import OP_CFG_WC


def cell(index, **registers):
    """Instructions that write the named registers of one wire cell."""
    return [(OP_CFG_WC, index, name, value) for name, value in registers.items()]
