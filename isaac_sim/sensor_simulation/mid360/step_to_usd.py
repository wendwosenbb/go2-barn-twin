# Mid-360 housing mesh (laptop, no GPU): Livox's STEP CAD -> USD meshes for the Mid360 asset.
#
# Run from anywhere, venv active (FreeCAD's Python is 3.8 like the venv, so it imports our
# source-built pxr through the venv's PYTHONPATH):
#   freecadcmd isaac_sim/sensor_simulation/mid360/step_to_usd.py
# In:  third_party/livox_scan_mode/mid-360-asm.stp   (Livox's CAD: third-party, git-ignored)
# Out: third_party/livox_scan_mode/Mid360_housing.usdc (derived from it: git-ignored too)
#
# Rules this script follows:
#   - FreeCAD's Import.insert (keeps colours and names) needs the GUI: in freecadcmd it
#     segfaults. Part.read reads the geometry alone, without colours or part names.
#   - Most of the body is a compound of SHELLS, not solids (1,246 of 1,715 faces): tessellate
#     every sub-shape, not only shape.Solids, or the middle of the housing is missing.
#   - CAD units are millimetres with Y up; the twin is metres with Z up (scene conventions), in
#     LIVOX'S point-cloud frame: +X points AWAY from the connector (user manual, "Mid-360
#     Coordinates"), while the CAD has the connector at +X. Rotate +90 deg about X (Y up -> Z up)
#     and 180 deg about Z (connector to -X): (x, y, z)_cad -> (-x, z, y), then scale by 0.001.
#     Both are proper rotations (det +1): no mirroring. The dome's centre (CAD x = z = 0) is the
#     frame's origin in plan view, as in the manual's figure.
#   - The bottom of the base is the mounting face: shift so it rests on z = 0, as the asset's
#     origin is the mount point (the OS1's base sits 36.22 mm below its beam origin).
#   - CAD meshes are not subdivision surfaces: subdivisionScheme "none", or a renderer smooths
#     them into blobs (USD's fallback is Catmull-Clark).
#   - Mesh with MeshPart.meshFromShape (linear AND angular limit), not Shape.tessellate: the
#     latter over-refines small B-spline faces (6,000+ triangles on a 7 mm2 patch; 1.2 M
#     triangles in total at the settings below).
#   - The dome looks faceted in a render: that's flat shading (no normals authored), not too few
#     triangles. 0.2 rad gave 271 k triangles and the same look; 0.5 rad (68 k) is kept.
#   - Tessellated CAD faces can come out with mixed winding: doubleSided = True so no face
#     renders black from behind.
#
# The beams start INSIDE this housing: build_mid360_asset.py references it INACTIVE (an active
# housing stops every ray at ~3 cm; Lesson 2, pitfall 9: the RTX lidar hits guide geometry too).

import os

import numpy as np
import MeshPart                               # FreeCAD's mesher (freecadcmd only)
import Part                                   # FreeCAD's OpenCASCADE wrapper
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
TP = os.path.normpath(os.path.join(HERE, "..", "..", "..", "third_party", "livox_scan_mode"))
STEP = os.path.join(TP, "mid-360-asm.stp")
OUT = os.path.join(TP, "Mid360_housing.usdc")
LINEAR_MM = 0.2                               # max chord error, mm
ANGULAR_RAD = 0.5                             # max angle between neighbouring facets, rad
MIN_VOLUME_MM3 = 1.0                          # solids below this are zero-volume markers: skipped

# Sub-shapes of the STEP's top compound, named from their bounds (Dec 7 probe, CAD frame, mm):
#   0  solid  y -0.96..35.48, diameter 51      the top cap (optical window region)
#   1  solid  y -25.92..-17.82, 64.8 x 64.8    the base plate (mounting face at y = -25.92)
#   2  solid  x 26.5..40.3                     the connector
#   3-6 solids, zero volume, 0.4 mm            markers: skipped
#   7  compound of shells, 1,246 faces         the body between base and cap
NAMES = {0: "top_cap", 1: "base_plate", 2: "connector", 7: "body"}
COLORS = {"top_cap": (0.05, 0.05, 0.06), "base_plate": (0.35, 0.36, 0.38),
          "connector": (0.55, 0.56, 0.58), "body": (0.30, 0.31, 0.33)}   # display colours only


def cad_to_usd(points_mm):
    """(N, 3) CAD points (mm, Y up, connector at +X) -> metres, Z up, Livox frame (connector at -X)."""
    p = np.asarray(points_mm, dtype=np.float64)
    return np.stack([-p[:, 0], p[:, 2], p[:, 1]], axis=1) * 0.001


def main():
    shape = Part.read(STEP)
    print(f"read {STEP}: {len(shape.Faces)} faces, {len(shape.Solids)} solids, "
          f"{len(shape.SubShapes)} sub-shapes")

    # Tessellate each named sub-shape: (vertices, triangles) per part.
    parts = {}
    for i, sub in enumerate(shape.SubShapes):
        if sub.ShapeType == "Solid" and sub.Volume < MIN_VOLUME_MM3:
            continue
        name = NAMES.get(i, f"part_{i}")
        mesh = MeshPart.meshFromShape(Shape=sub, LinearDeflection=LINEAR_MM,
                                      AngularDeflection=ANGULAR_RAD, Relative=False)
        verts, tris = mesh.Topology
        v = cad_to_usd([(p.x, p.y, p.z) for p in verts])
        f = np.asarray(tris, dtype=np.int32)
        parts[name] = (v, f)
        print(f"  {i}: {name:11s} {sub.ShapeType:8s} {len(v):6d} vertices {len(f):6d} triangles")

    # Rest the base on z = 0: the asset's origin is the mounting face.
    z_min = min(v[:, 2].min() for v, _ in parts.values())
    for name in parts:
        parts[name][0][:, 2] -= z_min
    allv = np.concatenate([v for v, _ in parts.values()])
    lo, hi = allv.min(axis=0), allv.max(axis=0)
    print(f"bounds (m): x {lo[0]:.4f}..{hi[0]:.4f}  y {lo[1]:.4f}..{hi[1]:.4f}  z {lo[2]:.4f}..{hi[2]:.4f}"
          f"  -> {1000 * (hi - lo).round(4)} mm (datasheet 65 x 65 x 60)")
    print(f"CAD origin lands at z = {-z_min * 1000:.2f} mm above the mounting face "
          "(NOT the point-cloud origin: the manual's IMU offset, z = -44.12 mm, rules it out)")

    stage = Usd.Stage.CreateNew(OUT)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Mid360_housing")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    root.GetPrim().SetCustomDataByKey("barn:source", "livox_scan_mode/mid-360-asm.stp (Livox CAD)")
    root.GetPrim().SetCustomDataByKey("barn:cadOriginZ", float(-z_min))   # metres above the base

    for name, (v, f) in parts.items():
        mesh = UsdGeom.Mesh.Define(stage, f"/Mid360_housing/{name}")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, dtype=np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.reshape(-1)))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateExtentAttr([Gf.Vec3f(*v.min(axis=0).tolist()), Gf.Vec3f(*v.max(axis=0).tolist())])
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*COLORS.get(name, (0.4, 0.4, 0.4)))])

    stage.GetRootLayer().Save()
    print(f"wrote {OUT} ({os.path.getsize(OUT) / 2**20:.2f} MiB)")


main()                  # freecadcmd runs the file as a script: no __name__ == "__main__" guard
