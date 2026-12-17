"""
Orbis Rover — 65 mm Perimeter-Weighted Reaction Flywheel Generator
==================================================================
- Outer Diameter: 65.0 mm, Rim Height: 10.0 mm
- 12x perimeter M5 hex nut pockets (8.2 mm across flats, 8.0 mm depth)
  to concentrate rotational inertia at the outer rim.
- Rotor Hub Mount: 5.0 mm pilot bore + 4x M2 bolt holes on 9.0 mm bolt circle
  (compatible with Emax ECOII 2004 brushless outrunners).
"""

from pathlib import Path
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

CAD_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT_STL = CAD_ROOT / "stl" / "drivetrain" / "flywheel_65mm_m5.stl"


def build_flywheel(
    outer_diameter: float = 65.0,
    rim_height: float = 10.0,
    inner_rim_radius: float = 23.0,
    hub_diameter: float = 18.0,
    hub_height: float = 6.0,
    spoke_thickness: float = 2.5,
    spoke_height: float = 3.0,
    num_nuts: int = 12,
    m5_nut_flat: float = 8.2,
    nut_pocket_depth: float = 8.0,
    hub_pilot_dia: float = 5.0,
    hub_m2_dia: float = 2.4,
    hub_m2_circle: float = 9.0,
) -> trimesh.Trimesh:
    r_outer = outer_diameter / 2.0
    r_hub = hub_diameter / 2.0

    # 1. Outer rim ring
    outer_cyl = Manifold.cylinder(height=rim_height, radius_low=r_outer, radius_high=r_outer, circular_segments=128)
    inner_cyl = Manifold.cylinder(
        height=rim_height + 1.0, radius_low=inner_rim_radius, radius_high=inner_rim_radius, circular_segments=128
    ).translate([0.0, 0.0, -0.5])
    rim = outer_cyl - inner_cyl

    # 2. Central hub
    hub = Manifold.cylinder(height=hub_height, radius_low=r_hub, radius_high=r_hub, circular_segments=64)

    # 3. Four radial spokes
    spokes = []
    for angle in (0, 90, 180, 270):
        spoke = Manifold.cube([r_outer - 1.0, spoke_thickness, spoke_height], center=True)
        spoke = spoke.translate([(r_outer - 1.0) / 2.0, 0.0, spoke_height / 2.0]).rotate([0, 0, angle])
        spokes.append(spoke)

    all_spokes = spokes[0]
    for s in spokes[1:]:
        all_spokes = all_spokes + s

    solid_fw = rim + hub + all_spokes

    # 4. Perimeter M5 hex ballast nut pockets
    r_nut = (r_outer + inner_rim_radius) / 2.0
    m5_r = m5_nut_flat / np.sqrt(3.0)
    hex_angles = np.deg2rad([30, 90, 150, 210, 270, 330])
    hex_pts = [[m5_r * np.cos(a), m5_r * np.sin(a)] for a in hex_angles]
    cs_hex = CrossSection([np.array(hex_pts, dtype=np.float32)])
    nut_prism = Manifold.extrude(cs_hex, height=nut_pocket_depth + 1.0, n_divisions=1)

    nut_holes = []
    for i in range(num_nuts):
        rad = np.deg2rad(i * (360.0 / num_nuts))
        nut_holes.append(nut_prism.translate([r_nut * np.cos(rad), r_nut * np.sin(rad), rim_height - nut_pocket_depth]))

    all_nuts = nut_holes[0]
    for n in nut_holes[1:]:
        all_nuts = all_nuts + n

    # 5. Rotor hub pilot + M2 bolt circle
    pilot = Manifold.cylinder(
        height=hub_height + 2.0, radius_low=hub_pilot_dia / 2.0, radius_high=hub_pilot_dia / 2.0, circular_segments=32
    ).translate([0.0, 0.0, -1.0])

    m2_holes = []
    for ang in (0, 90, 180, 270):
        rad = np.deg2rad(ang)
        mx = (hub_m2_circle / 2.0) * np.cos(rad)
        my = (hub_m2_circle / 2.0) * np.sin(rad)
        m2_holes.append(
            Manifold.cylinder(
                height=hub_height + 2.0, radius_low=hub_m2_dia / 2.0, radius_high=hub_m2_dia / 2.0, circular_segments=24
            ).translate([mx, my, -1.0])
        )

    all_m2 = m2_holes[0]
    for h in m2_holes[1:]:
        all_m2 = all_m2 + h

    fw_manifold = solid_fw - all_nuts - pilot - all_m2
    mesh = fw_manifold.to_mesh()
    return trimesh.Trimesh(vertices=mesh.vert_properties[:, :3], faces=mesh.tri_verts, process=True)


def main(output_path: Path = DEFAULT_OUTPUT_STL) -> None:
    tri = build_flywheel()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tri.export(str(output_path))
    print(f"Exported: {output_path} (watertight={tri.is_watertight}, volume={tri.volume:,.1f} mm^3)")


if __name__ == "__main__":
    main()
