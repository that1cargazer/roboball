"""
Orbis Rover — Parametric Drive Wheel Hub Coupler Generator
==========================================================
Generates watertight STL meshes for the curved-base D-shaft wheel coupler:
- 4.0 mm D-shaft motor bore (3.5 mm across flat, 0.5 mm flat cut) with FDM clearance
- 8.0 mm hub collar with 1.0 mm conical base fillet
- Captive M3 hex nut pocket (5.6 mm across flats) & 3.2 mm set-screw bore at Z = 4.7 mm
- 25.0 x 25.0 mm base plate contoured to R = 100.0 mm cylindrical curvature
"""

from pathlib import Path
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

CAD_ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = CAD_ROOT / "stl" / "drivetrain"


def build_coupler(
    shaft_diameter: float = 4.0,
    min_diameter: float = 3.5,
    collar_height: float = 8.0,
    collar_diameter: float = 10.0,
    base_side: float = 25.0,
    base_thickness: float = 4.0,
    cylinder_radius: float = 100.0,
    m3_nut_flat: float = 5.6,
    m3_nut_depth: float = 2.6,
    screw_diameter: float = 3.2,
    screw_z: float = 4.7,
    base_flare_height: float = 1.0,
    base_flare_extra_r: float = 1.2,
    center_xy: tuple[float, float] = (0.0, 0.0),
    segments: int = 128,
) -> trimesh.Trimesh:
    cx, cy = center_xy
    r_collar = collar_diameter / 2.0
    r_screw = screw_diameter / 2.0

    # 1. Curved square mounting base (25 x 25 mm, R = 100 mm along X)
    box_z_len = base_thickness + 3.0
    box = Manifold.cube([base_side, base_side, box_z_len], center=True).translate([0.0, 0.0, -box_z_len / 2.0])
    cyl_100 = (
        Manifold.cylinder(
            height=base_side + 10.0,
            radius_low=cylinder_radius,
            radius_high=cylinder_radius,
            circular_segments=256,
        )
        .rotate([0, 90, 0])
        .translate([-(base_side + 10.0) / 2.0, 0.0, cylinder_radius - base_thickness])
    )
    curved_base = (box ^ cyl_100).translate([cx, cy, 0.0])

    # 2. Hub collar & conical base fillet
    collar = Manifold.cylinder(
        height=collar_height + 0.5, radius_low=r_collar, radius_high=r_collar, circular_segments=segments
    ).translate([cx, cy, -0.5])
    solid_body = curved_base + collar

    if base_flare_height > 0:
        flare = Manifold.cylinder(
            height=base_flare_height,
            radius_low=r_collar + base_flare_extra_r,
            radius_high=r_collar,
            circular_segments=segments,
        ).translate([cx, cy, 0.0])
        solid_body = solid_body + flare

    # 3. D-shaft motor bore
    r_bore = shaft_diameter / 2.0
    d_flat = min_diameter - r_bore
    theta = np.arccos(np.clip(d_flat / r_bore, -1.0, 1.0))
    arc_angles = np.linspace(theta, 2.0 * np.pi - theta, segments // 2)
    pts_bore = np.array([[r_bore * np.cos(a), r_bore * np.sin(a)] for a in arc_angles], dtype=np.float32)
    d_bore = Manifold.extrude(CrossSection([pts_bore]), height=collar_height + 0.05, n_divisions=1).translate([cx, cy, 0.0])

    # 4. Captive M3 hex nut slot
    r_hex = m3_nut_flat / np.sqrt(3.0)
    hex_angles = np.deg2rad([30, 90, 150, 210, 270, 330])
    hex_pts = np.array([[r_hex * np.cos(a), r_hex * np.sin(a)] for a in hex_angles], dtype=np.float32)
    shelf_x = cx + (r_collar - m3_nut_depth)
    hex_prism = (
        Manifold.extrude(CrossSection([hex_pts]), height=m3_nut_depth + 3.0, n_divisions=1)
        .rotate([0, 90, 0])
        .translate([shelf_x, cy, screw_z])
    )

    # 5. M3 set-screw clearance bore
    screw_len = (r_collar - m3_nut_depth) + 1.0
    screw_cyl = (
        Manifold.cylinder(height=screw_len, radius_low=r_screw, radius_high=r_screw, circular_segments=48)
        .rotate([0, 90, 0])
        .translate([cx + 0.5, cy, screw_z])
    )

    coupler_manifold = solid_body - d_bore - hex_prism - screw_cyl
    mesh = coupler_manifold.to_mesh()
    return trimesh.Trimesh(vertices=mesh.vert_properties[:, :3], faces=mesh.tri_verts, process=True)


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    mesh_centered = build_coupler(center_xy=(0.0, 0.0))
    out_centered = OUTPUT_DIR / "drive_coupler_centered.stl"
    mesh_centered.export(str(out_centered), file_type="stl")
    print(f"Exported: {out_centered} (watertight={mesh_centered.is_watertight}, volume={mesh_centered.volume:.2f} mm^3)")

    mesh_cad = build_coupler(center_xy=(-90.0, -35.0))
    out_cad = OUTPUT_DIR / "drive_coupler_cad_origin.stl"
    mesh_cad.export(str(out_cad), file_type="stl")
    print(f"Exported: {out_cad} (watertight={mesh_cad.is_watertight}, volume={mesh_cad.volume:.2f} mm^3)")


if __name__ == "__main__":
    main()
