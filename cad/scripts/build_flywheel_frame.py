"""
Orbis Rover — Dual Side-Bed Flywheel Frame Generator
====================================================
Alternative internal frame layout derived from `base_chassis_frame.stl`:
- Truncates the upper mast above Z = 42.0 mm.
- Integrates symmetrical dual motor mounting beds at X = ±48.0 mm, Y = -2.0 mm.
- Cuts 4x M2 bolt holes (12.0 mm bolt circle), 6.5 mm boss bore, and wire slots.
"""

from pathlib import Path
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

CAD_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BASE_FRAME = CAD_ROOT / "stl" / "chassis" / "base_chassis_frame.stl"
DEFAULT_OUTPUT_STL = CAD_ROOT / "stl" / "chassis" / "chassis_flywheel_mount.stl"


def build_flywheel_frame(
    frame_stl_path: Path = DEFAULT_BASE_FRAME,
    cut_z: float = 42.0,
    motor_x_offsets: tuple[float, float] = (-48.0, 48.0),
    motor_y_offset: float = -2.0,
    bed_width: float = 68.0,
    bed_depth: float = 28.0,
    bed_thick: float = 3.0,
    bed_z_bot: float = 6.0,
    motor_boss_dia: float = 6.5,
    m2_hole_dia: float = 2.4,
    m2_bolt_circle: float = 12.0,
) -> trimesh.Trimesh:
    frame = trimesh.load(str(frame_stl_path))
    vp = np.ascontiguousarray(frame.vertices, dtype=np.float32)
    tv = np.ascontiguousarray(frame.faces, dtype=np.uint32)
    m_frame = Manifold(Mesh(vert_properties=vp, tri_verts=tv))

    # 1. Truncate upper mast above cut_z
    cut_box = Manifold.cube([200.0, 100.0, 30.0], center=True).translate([0.0, 0.0, cut_z + 15.0])
    m_trunc = m_frame - cut_box

    # 2. Symmetrical motor mounting plates
    left_plate = Manifold.cube([bed_width, bed_depth, bed_thick], center=True).translate(
        [motor_x_offsets[0], motor_y_offset, bed_z_bot + bed_thick / 2.0]
    )
    right_plate = Manifold.cube([bed_width, bed_depth, bed_thick], center=True).translate(
        [motor_x_offsets[1], motor_y_offset, bed_z_bot + bed_thick / 2.0]
    )
    motor_plates = left_plate + right_plate

    # 3. Brushless stator mounting pattern & wire channels
    holes = []
    r_bolt = m2_bolt_circle / 2.0
    for xm in motor_x_offsets:
        holes.append(
            Manifold.cylinder(
                height=10.0,
                radius_low=motor_boss_dia / 2.0,
                radius_high=motor_boss_dia / 2.0,
                circular_segments=32,
            ).translate([xm, motor_y_offset, bed_z_bot - 2.0])
        )
        for angle in (45, 135, 225, 315):
            rad = np.deg2rad(angle)
            hx = xm + r_bolt * np.cos(rad)
            hy = motor_y_offset + r_bolt * np.sin(rad)
            holes.append(
                Manifold.cylinder(
                    height=10.0,
                    radius_low=m2_hole_dia / 2.0,
                    radius_high=m2_hole_dia / 2.0,
                    circular_segments=24,
                ).translate([hx, hy, bed_z_bot - 2.0])
            )
        wire_slot = Manifold.cube([8.0, 5.0, 10.0], center=True).translate(
            [xm + (7.0 if xm < 0 else -7.0), motor_y_offset, bed_z_bot + 1.5]
        )
        holes.append(wire_slot)

    all_holes = holes[0]
    for h in holes[1:]:
        all_holes = all_holes + h

    new_frame = m_trunc + (motor_plates - all_holes)
    mesh_out = new_frame.to_mesh()
    return trimesh.Trimesh(vertices=mesh_out.vert_properties[:, :3], faces=mesh_out.tri_verts, process=True)


def main(output_path: Path = DEFAULT_OUTPUT_STL) -> None:
    tri = build_flywheel_frame()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tri.export(str(output_path))
    print(f"Exported: {output_path} (watertight={tri.is_watertight}, volume={tri.volume:,.1f} mm^3)")


if __name__ == "__main__":
    main()
