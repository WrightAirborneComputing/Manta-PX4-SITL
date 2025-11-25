#!/usr/bin/env python3
# Reorient STL from (X=Left, Y=Down, Z=Backward) to FRD (X=Forward, Y=Right, Z=Down)
# using explicit rotations to avoid matrix transpose/sign confusions.

import os
import numpy as np
import pyvista as pv

# ----- CONFIG -----
INPUT_STL  = r".\Manta-BP-V2.stl"
OUTPUT_STL = r".\Manta-BP-V2_FRD.stl"
RECENTER   = True   # recenter at origin after rotation
# ------------------

def main():
    if not os.path.exists(INPUT_STL):
        raise SystemExit("Input STL not found: %s" % INPUT_STL)

    # Load mesh
    mesh = pv.read(INPUT_STL)

    # 1) Rotate about +Y by -90 degrees:
    #    This maps forward (which was -Z) onto +X.
    mesh.rotate_y(-90.0, inplace=True)

    # 2) Rotate about +X by +90 degrees:
    #    This aligns +Y to Right and +Z to Down.
    mesh.rotate_x(+90.0, inplace=True)

    # Optionally recenter at origin (helps many viewers/pipelines)
    if RECENTER:
        cx, cy, cz = mesh.center
        mesh.translate((-cx, -cy, -cz), inplace=True)

    # Recompute normals (good practice after big transforms)
    mesh = mesh.triangulate().compute_normals(auto_orient_normals=True, inplace=False)

    # Save out
    mesh.save(OUTPUT_STL, binary=True)
    print("Wrote:", OUTPUT_STL)

if __name__ == "__main__":
    main()
