"""Diagnostic variant, not used in the judged runs: linearise the rotation at step t+1.

The solver pairs the position of step t+1 with the rotation matrix of step t
(rda_solver.py: para_rot_list[t] is built from nom_s[:, t]), while H and I in the
paper, and the authors' own OBCA code, take both from the same step. This wrapper
rebuilds the rotation parameters from nom_s[:, t+1]. Only for process_num=1.
"""
from math import cos, sin

import numpy as np


def apply(solver_class):
    name = "update_state_parameter" if hasattr(solver_class, "update_state_parameter") else "assign_state_parameter"
    original = getattr(solver_class, name)

    def patched(self, nom_s, nom_u, nom_dis):
        original(self, nom_s, nom_u, nom_dis)
        for t in range(self.T):
            p = nom_s[2, t + 1]
            d = np.array([[-sin(p), -cos(p)], [cos(p), -sin(p)]])
            self.para_rot_list[t].value = np.array([[cos(p), -sin(p)], [sin(p), cos(p)]])
            self.para_drot_list[t].value = d
            self.para_drot_phi_list[t].value = p * d
    setattr(solver_class, name, patched)
