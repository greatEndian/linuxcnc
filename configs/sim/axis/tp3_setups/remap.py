# M287 P1..P9: choice of the [DYNAMICS] mode from a program or from MDI
import os
import hal
import linuxcnc
from interpreter import INTERP_OK


def mode_prolog(self, **words):
    """checks the word; m287.ngc ends the program with the reason (a text returned from here would be lost)"""
    p = words.get("p")
    why = 0
    if p is None or p != int(p) or not 1 <= p <= 9:
        why = 1
    elif linuxcnc.ini(os.environ["INI_FILE_NAME"]).find("DYNAMICS", "MODE_%d" % p) is None:
        why = 2
    elif not hal.component_exists("dynamics"):
        why = 3
    elif self.cutter_comp_side:
        why = 4
    self.params["why"] = why
    self.params["mode"] = p or 0
    self.params["same"] = float(not why and self.task and hal.get_value("dynamics.program") == p == hal.get_value("dynamics.active")
                                and not hal.get_value("dynamics.waits"))
    return INTERP_OK
