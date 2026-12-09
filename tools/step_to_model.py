"""
Turn the Fusion 360 STEP export (CAD/ARM.step) into the robot model used by the GUI,
the website twin, and (later) the Isaac Sim / Isaac Lab model.

What it writes into the output folder:
  <link>_parts.stl   printed brackets/links of that link     (binary STL, metres)
  <link>_servos.stl  servo housings that ride on that link   (coarser mesh to save size)
  mass_props.json    volume + centre of mass of every CAD part, per link

Every mesh is expressed in its link's JOINT FRAME: the origin is a point on the joint's
rotation axis, and the axes are parallel to the CAD/base axes. That works because the
kinematic zero in robot_config.py is defined as the CAD pose, so at q = 0 every joint
frame is just a translated copy of the base frame. The GUI places link i's mesh at the
FK transform of joint i and it lines up with no extra rotation.

How the link grouping and joint points below were found (see the git history / notes):
  * Component names in the STEP: "XM,H-430_idler" (XM430), "XL-320", "M2-3"/"M3-4" (the
    brackets that join motors 2->3 and 3->4) and 7 loose bodies (body0..body6).
  * Each servo's output horn is its largest cylindrical face (r = 9.9 mm on the XM430,
    8.9 mm on the XL-320). The horn's axis line gives the joint axis; which side of the
    housing it sits on gives the positive rotation direction.
  * Which body touches the horn = the link that joint drives; which bodies touch the
    housing = the link the servo is mounted on. (The base yaw servo used to be mounted upside
    down, its housing turning with link 1; since the 2026-12-09 rebuild the housing is fixed in
    the base and its horn turns link 1, so "XM,H-430_idler:6" is listed under "base".)
If the CAD changes, re-check LINKS before regenerating.

Requires OpenCascade's Python bindings (Python 3.12):
    uv venv -p 3.12 occ && uv pip install -p occ/bin/python cadquery-ocp numpy
    occ/bin/python tools/step_to_model.py CAD/ARM.step static/meshes
"""
import json
import struct
import sys

import numpy as np
# --- OpenCascade (OCP) imports: STEP reading with names (XCAF), meshing, geometry queries
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.Bnd import Bnd_Box
from OCP.GProp import GProp_GProps
from OCP.OCP.collections import Sequence_TDF_Label
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.gp import gp_Pnt

# ---------------------------------------------------------------------------- model
# Height of the bottom of the base bracket in CAD coordinates. The robot's base frame
# is put there so the robot "stands" on z = 0. All values are millimetres in CAD space.
Z_BASE = -43.1

# link name -> (CAD parts on that link, a point on the joint axis that drives it)
# The joint point becomes the mesh origin; robot_config.py uses the same points.
LINKS = {
    "base":   (["body5", "XM,H-430_idler:6"],                       (0, 0, Z_BASE)),     # + J1 servo (fixed since 2026-12-09)
    "link1":  (["body2", "XM,H-430_idler:4"],                       (0, 0, 0)),          # J1 yaw (Z)
    "link2":  (["M2-3:1", "body0", "XM,H-430_idler:5"],             (0, 0, 41.6)),       # J2 shoulder (X)
    "link3":  (["M3-4:1", "body6", "XL-320:3"],                     (0, -155.6, 172.2)), # J3 elbow (X)
    "link4":  (["body1", "XL-320:4"],                               (0, -255.2, 53.5)),  # J4 forearm roll
    "link5":  (["body3", "XL-320:5"],                               (0, -278.3, 26.0)),  # J5 wrist pitch (X)
    "finger": (["body4"],                                           (24.1, -308.8, 26.0)),  # gripper jaw (Z)
}
# Servo housings get a coarser mesh: they are detailed (screws, internals) but visually simple.
SERVO_PARTS = {"XM,H-430_idler:4", "XM,H-430_idler:5", "XM,H-430_idler:6",
               "XL-320:3", "XL-320:4", "XL-320:5"}
FINE = dict(min_vol=50.0, defl=0.25, ang=0.4)     # printed parts: 0.25 mm chord error
COARSE = dict(min_vol=300.0, defl=0.8, ang=0.8)   # servos: 0.8 mm, and skip solids < 0.3 cm^3


# ---------------------------------------------------------------------------- STEP I/O
def read_step(path):
    """Read the STEP with names (XCAF) and return {part name: shape placed in CAD space}."""
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)                      # keep component names like "XL-320:3"
    if reader.ReadFile(path) != 1:
        raise SystemExit(f"could not read {path}")
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else "?"

    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)                     # the top-level "ARM" assembly
    comps = Sequence_TDF_Label()
    tool.GetComponents_s(roots.Value(1), comps)   # its direct children

    parts = {}
    for i in range(1, comps.Length() + 1):
        comp = comps.Value(i)
        ref = TDF_Label()
        tool.GetReferredShape_s(comp, ref)        # component -> its part definition
        # place the part definition with the component's location (= its pose in the assembly)
        shape = tool.GetShape_s(ref).Moved(tool.GetLocation_s(comp))
        if name(comp).startswith("=>"):
            # unnamed compound of loose bodies (brackets drawn directly in the top assembly):
            # split into solids and number them in file order: body0, body1, ...
            ex, k = TopExp_Explorer(shape, TopAbs_SOLID), 0
            while ex.More():
                parts[f"body{k}"] = ex.Current()
                k += 1
                ex.Next()
        else:
            parts[name(comp)] = shape
    return parts


# ---------------------------------------------------------------------------- meshing
def triangles(shape, origin_mm, min_vol, defl, ang):
    """
    Tessellate every solid of `shape` (skipping solids smaller than min_vol mm^3, e.g. screws)
    and return an (N, 3, 3) float32 array of triangles in METRES, relative to origin_mm.
    """
    tris = []
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    while ex.More():
        solid = ex.Current()
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, props)
        if props.Mass() >= min_vol:
            BRepMesh_IncrementalMesh(solid, defl, False, ang, True)   # writes a triangulation on each face
            fx = TopExp_Explorer(solid, TopAbs_FACE)
            while fx.More():
                face = TopoDS.Face(fx.Current())
                loc = TopLoc_Location()
                tri = BRep_Tool.Triangulation_s(face, loc)
                if tri is not None:
                    trsf = loc.Transformation()                       # face's own placement
                    nodes = [tri.Node(i).Transformed(trsf) for i in range(1, tri.NbNodes() + 1)]
                    pts = np.array([[p.X(), p.Y(), p.Z()] for p in nodes])
                    flip = face.Orientation() == TopAbs_REVERSED      # keep normals pointing outward
                    for i in range(1, tri.NbTriangles() + 1):
                        a, b, c = tri.Triangle(i).Get()               # 1-based node indices
                        t = [pts[a - 1], pts[b - 1], pts[c - 1]]
                        tris.append(t[::-1] if flip else t)
                fx.Next()
        ex.Next()
    return ((np.array(tris) - np.array(origin_mm)) / 1000.0).astype(np.float32)


def write_stl(path, tris):
    """Binary STL: 80-byte header, triangle count, then (normal, 3 vertices, attribute) records."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"link mesh from ARM.step".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


# ---------------------------------------------------------------------------- main
def main(step_path, out):
    parts = read_step(step_path)
    missing = [p for names, _ in LINKS.values() for p in names if p not in parts]
    if missing:
        raise SystemExit(f"parts not found in the STEP (did the CAD change?): {missing}")

    report = {"triangles": {}, "parts": {}}
    for link, (names, origin) in LINKS.items():
        # one file for printed parts, one for servo housings (if the link carries any)
        for kind, opts in (("parts", FINE), ("servos", COARSE)):
            chosen = [p for p in names if (p in SERVO_PARTS) == (kind == "servos")]
            if not chosen:
                continue
            tris = np.concatenate([triangles(parts[p], origin, **opts) for p in chosen])
            write_stl(f"{out}/{link}_{kind}.stl", tris)
            report["triangles"][f"{link}_{kind}"] = len(tris)
        # volume and centre of mass per part (link frame, metres). Note: VolumeProperties
        # REPLACES the result each call, so each part gets its own GProp_GProps.
        for p in names:
            props = GProp_GProps()
            BRepGProp.VolumeProperties_s(parts[p], props)
            c = props.CentreOfMass()
            report["parts"][p] = dict(
                link=link, vol_cm3=round(props.Mass() / 1000, 3),
                com_m=[round((v - o) / 1000, 5) for v, o in zip((c.X(), c.Y(), c.Z()), origin)])

    with open(f"{out}/mass_props.json", "w") as f:
        json.dump(report, f, indent=1)
    print("triangles per mesh:", report["triangles"])

    # Tool centre point: look at both jaws within 12 mm of their tips (y = -363.2 mm)
    # and print their x/z extent; the TCP is the middle of the gap between them.
    tip_box = BRepPrimAPI_MakeBox(gp_Pnt(-100, -363.5, -100), gp_Pnt(100, -351.0, 200)).Shape()
    for jaw in ("body3", "body4"):
        region = BRepAlgoAPI_Common(parts[jaw], tip_box).Shape()
        box = Bnd_Box()
        BRepBndLib.Add_s(region, box)
        lo, hi = box.CornerMin(), box.CornerMax()
        print(f"{jaw} tip region: x[{lo.X():.1f}, {hi.X():.1f}] "
              f"y[{lo.Y():.1f}, {hi.Y():.1f}] z[{lo.Z():.1f}, {hi.Z():.1f}] mm")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
