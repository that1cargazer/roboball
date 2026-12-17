"""
Orbis Rover — Master CAD Build Script
=====================================
Regenerates all parametric STL meshes (reaction flywheel, monolithic chassis,
side-bed flywheel frame, and drive wheel couplers) into `cad/stl/`.
"""

from build_flywheel_frame import main as build_frame
from build_monolithic_chassis import main as build_monolithic
from generate_drive_coupler import main as build_couplers
from generate_flywheel import main as build_flywheel


def main() -> None:
    print("== [1/4] Generating 65 mm Reaction Flywheel ==")
    build_flywheel()
    print("\n== [2/4] Generating Monolithic Coaxial Chassis ==")
    build_monolithic()
    print("\n== [3/4] Generating Side-Bed Flywheel Frame ==")
    build_frame()
    print("\n== [4/4] Generating Drive Wheel Hub Couplers ==")
    build_couplers()
    print("\nAll parametric CAD artifacts built successfully.")


if __name__ == "__main__":
    main()
