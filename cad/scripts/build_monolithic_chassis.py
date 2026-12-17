"""
Orbis Rover — Monolithic Coaxial Reaction-Wheel Chassis Generator
=================================================================
Generates a single watertight internal chassis STL designed to fit cleanly
inside the 220 mm inner-diameter spherical shell:

1. Coaxial Dual Reaction-Wheel Tower (X = 0.0 mm, Y = -2.0 mm):
   - Lower deck at Z = 43.0 mm (Motor 1, flywheel swept volume Z in [47, 57] mm).
   - Wrap-around arch at X = ±36.5 mm and rear spine at Y = +34.5 mm giving
     >= 2.0 mm radial clearance around the 65 mm lower flywheel.
   - Upper deck at Z = 61.0 mm (Motor 2, flywheel swept volume Z in [65, 75] mm).
2. Unobstructed Horizontal Drive Motor Bays:
   - Left bay (X in [-85, -20] mm) and Right bay (X in [20, 85] mm) remain open
     for horizontal gearmotor insertion (axle line Y = -2.0 mm, Z = 22.0 mm).
3. Integrated Lower Ballast & Battery Tray:
   - 81.0 x 68.0 x 18.0 mm cavity (Z in [-82.8, -64.8] mm) fused via four
     8 x 8 mm vertical pylons with a 36 mm center cable conduit.
"""

from pathlib import Path
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

CAD_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BASE_FRAME = CAD_ROOT / "stl" / "chassis" / "base_chassis_frame.stl"
DEFAULT_OUTPUT_STL = CAD_ROOT / "stl" / "chassis" / "chassis_monolithic.stl"


def build_monolithic_chassis(
    frame_stl_path: Path = DEFAULT_BASE_FRAME,
    cut_z: float = 40.0,
    axis_x: float = 0.0,
    axis_y: float = -2.0,
    lower_deck_z: float = 43.0,
    upper_deck_z: float = 61.0,
    deck_thick: float = 3.0,
    deck_size: float = 36.0,
    motor_boss_dia: float = 6.5,
    motor_m2_dia: float = 2.4,
    motor_m2_circle: float = 12.0,
    ballast_w: float = 81.0,
    ballast_d: float = 68.0,
    ballast_h: float = 18.0,
    ballast_z_bot: float = -82.8,
    ballast_ym: float = -4.0,
    pylon_size: float = 8.0,
) -> trimesh.Trimesh:
    print(f"Loading base frame: {frame_stl_path}")
    frame = trimesh.load(str(frame_stl_path))
    vp = np.ascontiguousarray(frame.vertices, dtype=np.float32)
    tv = np.ascontiguousarray(frame.faces, dtype=np.uint32)
    m_frame = Manifold(Mesh(vert_properties=vp, tri_verts=tv))

    # 1. Trim upper mast and legacy bracket geometry above cut_z
    cut_box = Manifold.cube([200.0, 100.0, 50.0], center=True).translate([0.0, 0.0, cut_z + 25.0])
    m_base = m_frame - cut_box

    # 2. Lower reaction-wheel deck (Z in [43.0, 46.0])
    lower_base = Manifold.cube([deck_size, deck_size, 5.0 + deck_thick], center=True).translate(
        [axis_x, axis_y, 38.0 + (5.0 + deck_thick) / 2.0]
    )

    # 3. Wrap-around arch clearing lower 65 mm flywheel (R = 32.5 mm + 2.0 mm margin)
    arch_h = (upper_deck_z + deck_thick) - 38.0
    arch_z_mid = 38.0 + arch_h / 2.0

    upright_left = Manifold.cube([5.0, 16.0, arch_h], center=True).translate([axis_x - 36.5, axis_y, arch_z_mid])
    upright_right = Manifold.cube([5.0, 16.0, arch_h], center=True).translate([axis_x + 36.5, axis_y, arch_z_mid])
    rear_spine = Manifold.cube([50.0, 4.0, arch_h], center=True).translate([axis_x, axis_y + 36.5, arch_z_mid])

    upper_deck = Manifold.cube([deck_size, deck_size, deck_thick], center=True).translate(
        [axis_x, axis_y, upper_deck_z + deck_thick / 2.0]
    )

    tie_span = 36.5 - deck_size / 2.0 + 2.0
    tie_left = Manifold.cube([tie_span, 12.0, deck_thick], center=True).translate(
        [axis_x - 27.0, axis_y, upper_deck_z + deck_thick / 2.0]
    )
    tie_right = Manifold.cube([tie_span, 12.0, deck_thick], center=True).translate(
        [axis_x + 27.0, axis_y, upper_deck_z + deck_thick / 2.0]
    )
    tie_rear = Manifold.cube([16.0, tie_span, deck_thick], center=True).translate(
        [axis_x, axis_y + 26.5, upper_deck_z + deck_thick / 2.0]
    )

    base_tie_l = Manifold.cube([tie_span, 12.0, 4.0], center=True).translate([axis_x - 27.0, axis_y, 40.0])
    base_tie_r = Manifold.cube([tie_span, 12.0, 4.0], center=True).translate([axis_x + 27.0, axis_y, 40.0])
    base_tie_rear = Manifold.cube([16.0, tie_span, 4.0], center=True).translate([axis_x, axis_y + 26.5, 40.0])

    tower_structure = (
        lower_base
        + upper_deck
        + upright_left
        + upright_right
        + rear_spine
        + tie_left
        + tie_right
        + tie_rear
        + base_tie_l
        + base_tie_r
        + base_tie_rear
    )

    # 4. Motor mount holes (12 mm M2 bolt circle + 6.5 mm boss clearance + wire slot)
    holes = []
    r_bolt = motor_m2_circle / 2.0
    for z_d in (lower_deck_z, upper_deck_z):
        holes.append(
            Manifold.cylinder(
                height=deck_thick + 6.0,
                radius_low=motor_boss_dia / 2.0,
                radius_high=motor_boss_dia / 2.0,
                circular_segments=32,
            ).translate([axis_x, axis_y, z_d - 3.0])
        )
        for angle in (45, 135, 225, 315):
            rad = np.deg2rad(angle)
            hx = axis_x + r_bolt * np.cos(rad)
            hy = axis_y + r_bolt * np.sin(rad)
            holes.append(
                Manifold.cylinder(
                    height=deck_thick + 6.0,
                    radius_low=motor_m2_dia / 2.0,
                    radius_high=motor_m2_dia / 2.0,
                    circular_segments=24,
                ).translate([hx, hy, z_d - 3.0])
            )
        holes.append(
            Manifold.cube([8.0, 5.0, deck_thick + 6.0], center=True).translate(
                [axis_x, axis_y - 11.0, z_d + deck_thick / 2.0]
            )
        )

    all_holes = holes[0]
    for h in holes[1:]:
        all_holes = all_holes + h
    tower_final = tower_structure - all_holes

    # 5. Monolithic lower battery & ballast tray
    box_outer = Manifold.cube([ballast_w, ballast_d, ballast_h], center=True).translate(
        [0.0, ballast_ym, ballast_z_bot + ballast_h / 2.0]
    )
    box_cav = Manifold.cube([ballast_w - 6.0, ballast_d - 6.0, ballast_h], center=True).translate(
        [0.0, ballast_ym, ballast_z_bot + 3.0 + ballast_h / 2.0]
    )
    ballast_tray = box_outer - box_cav

    # 6. Four structural pylons + lateral cross-ties
    pylon_h = 7.0 - (ballast_z_bot + ballast_h - 1.0)
    pylon_z_mid = (ballast_z_bot + ballast_h - 1.0) + pylon_h / 2.0

    pylons = [
        Manifold.cube([pylon_size, pylon_size, pylon_h], center=True).translate([px, py, pylon_z_mid])
        for px in (-22.0, 22.0)
        for py in (-20.0, 12.0)
    ]
    tie_front = Manifold.cube([ballast_w - 12.0, 6.0, 4.0], center=True).translate([0.0, -20.0, 6.0])
    tie_rear = Manifold.cube([ballast_w - 12.0, 6.0, 4.0], center=True).translate([0.0, 12.0, 6.0])

    all_pylons = pylons[0]
    for p in pylons[1:]:
        all_pylons = all_pylons + p
    all_pylons = all_pylons + tie_front + tie_rear

    # 7. Solid boolean union & verification
    chassis = m_base + tower_final + ballast_tray + all_pylons
    mesh_out = chassis.to_mesh()
    tri_chassis = trimesh.Trimesh(vertices=mesh_out.vert_properties[:, :3], faces=mesh_out.tri_verts, process=True)

    radial_dist = np.linalg.norm(tri_chassis.vertices, axis=1)
    tt_l = Manifold.cube([65.0, 44.0, 24.0], center=True).translate([-52.5, -2.0, 22.0])
    tt_r = Manifold.cube([65.0, 44.0, 24.0], center=True).translate([52.5, -2.0, 22.0])
    coll_l = (tower_final + all_pylons) ^ tt_l
    coll_r = (tower_final + all_pylons) ^ tt_r

    print(f"Watertight: {tri_chassis.is_watertight}")
    print(f"Volume: {tri_chassis.volume:,.2f} mm^3")
    print(f"Dimensions (W x D x H): {tri_chassis.extents.round(2).tolist()} mm")
    print(f"Max radial envelope: {radial_dist.max():.2f} mm (shell ID limit: 110.00 mm)")
    print(f"Drive bay clearance collisions — L: {coll_l.volume():.2f} mm^3, R: {coll_r.volume():.2f} mm^3")
    return tri_chassis


def main(output_path: Path = DEFAULT_OUTPUT_STL) -> None:
    tri = build_monolithic_chassis()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tri.export(str(output_path))
    print(f"Exported: {output_path} ({output_path.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
