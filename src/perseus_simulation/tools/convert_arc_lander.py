"""Convert the lander prop in "Moon Rover Props.stp" to a Gazebo mesh.

The STEP holds 4 props side by side as ~175 loose solids. The lander is the
first one (lowest y): a 1.6 x 1.6 m deck on four legs with a ramp down one
side (+x) and solar flaps on the other two. This script groups the solids into
props by touching bounding boxes, takes the lander, and writes it in metres
with the origin at the deck centre on the ground (feet at z = 0):

  models/arc2026_lander/meshes/lander.obj (+ lander.mtl)

Run it with FreeCAD's command-line interpreter (FreeCAD 1.x, e.g. flatpak):
  flatpak run --command=freecadcmd org.freecad.FreeCAD -c \\
    "exec(open('src/perseus_simulation/tools/convert_arc_lander.py').read())"
from the repository root.
"""

import os

import FreeCAD  # noqa: F401  (document machinery for Import)
import Import
import MeshPart

REPO = os.getcwd()
STEP = os.path.join(REPO, "Moon Rover Props.stp")
OUT = os.path.join(REPO, "src", "perseus_simulation", "models", "arc2026_lander", "meshes")

# Deck centre in the STEP's frame (mm). The ground is the feet's lowest point.
DECK_CENTRE_MM = (-1314.0, 1332.0)
# Solids that are solar flaps (coloured as panels), by their STEP object name.
PANEL_SOLIDS = {"Part__Feature006", "Part__Feature013"}
TOLERANCE_MM = 50.0      # bounding boxes this close belong to one prop
DEFLECTION_MM = 2.0      # tessellation accuracy (with 0.35 rad angular)


def boxes_touch(a, b):
    return (a.XMin <= b.XMax + TOLERANCE_MM and b.XMin <= a.XMax + TOLERANCE_MM
            and a.YMin <= b.YMax + TOLERANCE_MM and b.YMin <= a.YMax + TOLERANCE_MM
            and a.ZMin <= b.ZMax + TOLERANCE_MM and b.ZMin <= a.ZMax + TOLERANCE_MM)


def main():
    doc = FreeCAD.newDocument("props")
    Import.insert(STEP, doc.Name)
    objs = [o for o in doc.Objects if o.TypeId == "Part::Feature" and o.Shape.Solids]
    parent = list(range(len(objs)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(len(objs)):
        for j in range(i + 1, len(objs)):
            if boxes_touch(objs[i].Shape.BoundBox, objs[j].Shape.BoundBox):
                parent[root(i)] = root(j)
    groups = {}
    for i in range(len(objs)):
        groups.setdefault(root(i), []).append(objs[i])
    props = sorted(groups.values(), key=lambda g: min(o.Shape.BoundBox.YMin for o in g))
    lander = props[0]
    ground_z = min(o.Shape.BoundBox.ZMin for o in lander)

    os.makedirs(OUT, exist_ok=True)
    lines = ["mtllib lander.mtl"]
    nv = nn = 0
    by_mat = {"metal": [], "panel": []}
    for o in lander:
        by_mat["panel" if o.Name in PANEL_SOLIDS else "metal"].append(o)
    for mat, solids in by_mat.items():
        lines += [f"g {mat}", f"usemtl {mat}"]
        for o in solids:
            mesh = MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=DEFLECTION_MM,
                                          AngularDeflection=0.35)
            pts, faces = mesh.Topology
            base = nv
            for p in pts:
                lines.append("v %.5f %.5f %.5f" % ((p.x - DECK_CENTRE_MM[0]) / 1000,
                                                   (p.y - DECK_CENTRE_MM[1]) / 1000,
                                                   (p.z - ground_z) / 1000))
            nv += len(pts)
            for a, b, c in faces:          # flat normal per face
                n = (pts[b] - pts[a]).cross(pts[c] - pts[a])
                if n.Length == 0:
                    continue
                n.normalize()
                lines.append("vn %.4f %.4f %.4f" % (n.x, n.y, n.z))
                nn += 1
                lines.append(f"f {base + a + 1}//{nn} {base + b + 1}//{nn} {base + c + 1}//{nn}")
    with open(os.path.join(OUT, "lander.obj"), "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(OUT, "lander.mtl"), "w") as f:
        f.write("newmtl metal\nKa 0.75 0.75 0.76\nKd 0.75 0.75 0.76\nKs 0.4 0.4 0.4\nNs 30\n"
                "newmtl panel\nKa 0.12 0.16 0.30\nKd 0.12 0.16 0.30\nKs 0.6 0.6 0.7\nNs 60\n")
    print(f"lander: {len(lander)} solids, {nv} vertices, {nn} faces -> {OUT}")


main()
