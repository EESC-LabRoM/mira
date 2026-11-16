import json
import os
import sys

import fast_simplification
import numpy as np
import trimesh
from OCP.BRep import BRep_Tool
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool

STEP, OUT = sys.argv[1:3]

R = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])

GROUPS = {
    "Drone_5pol": "frame",
    "Protetor_5pol": "guard",
    "Espassador": "spacers",
    "Motor 2107.5": "motors",
    "Suporte Jetson": "supports",
    "Suporte_D435I": "supports",
    "A603": "jetson",
    "Bateria": "battery",
    "IntelRealsense_D435_Multibody": "realsense",
    "XT60E-M": "electronics",
    "Tekko32 F4 4in1 Mini 45A ESC V1.3 v4": "electronics",
    "NxtPX4v2": "electronics",
    "Propeller CCW Pusher": "prop",
    "Propeller CW Pusher": "prop",
}

MASS_KG = {
    "frame": 0.130,
    "guard": 0.100,
    "spacers": 0.015,
    "motors": 0.132,
    "supports": 0.010,
    "jetson": 0.100,
    "battery": 0.190,
    "realsense": 0.072,
    "electronics": 0.080,
    "prop": 0.0045,
}

MAX_FACES = {"frame": 20000, "guard": 20000, "jetson": 20000, "electronics": 20000}


def name(label):
    attribute = TDataStd_Name()
    label.FindAttribute(TDataStd_Name.GetID_s(), attribute)
    return attribute.Get().ToExtString()


def read_leaves(path):
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(path)
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    leaves = []

    def walk(label, location, path):
        component = TDF_Label()
        if tool.IsReference_s(label):
            tool.GetReferredShape_s(label, component)
        else:
            component = label
        children = TDF_LabelSequence()
        tool.GetComponents_s(component, children)
        label_name = name(label) or name(component)
        if children.Length() == 0:
            leaves.append((path, label_name, tool.GetShape_s(label).Moved(location)))
            return
        location = location * tool.GetLocation_s(label) if tool.IsReference_s(label) else location
        for i in range(1, children.Length() + 1):
            walk(children.Value(i), location, path + [label_name])

    walk(roots.Value(1), TopLoc_Location(), [])
    return leaves


def triangles(shape):
    BRepMesh_IncrementalMesh(shape, 0.2, False, 0.5, True)
    vertices, faces = [], []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            transform = location.Transformation()
            base = sum(len(v) for v in vertices)
            vertices.append(
                np.array(
                    [
                        (p.X(), p.Y(), p.Z())
                        for p in (mesh.Node(i).Transformed(transform) for i in range(1, mesh.NbNodes() + 1))
                    ]
                )
            )
            reverse = face.Orientation() == TopAbs_REVERSED
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                faces.append((base + a - 1, base + c - 1, base + b - 1) if reverse else (base + a - 1, base + b - 1, base + c - 1))
        explorer.Next()
    return np.vstack(vertices), np.array(faces)


def mass_properties(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    centre = props.CentreOfMass()
    inertia = props.MatrixOfInertia()
    matrix = np.array([[inertia.Value(i, j) for j in range(1, 4)] for i in range(1, 4)])
    centre = np.array([centre.X(), centre.Y(), centre.Z()])
    volume = props.Mass()
    return volume, centre, matrix


def combine(parts):
    mass = sum(m for m, _, _ in parts)
    centre = sum(m * c for m, c, _ in parts) / mass
    inertia = sum(i + m * (d @ d * np.eye(3) - np.outer(d, d)) for m, c, i in parts for d in [c - centre])
    return mass, centre, inertia


def to_base(point_mm, origin_mm):
    return R @ (point_mm - origin_mm) * 1e-3


def merge(items):
    vertices, faces, offset = [], [], 0
    for v, f in items:
        vertices.append(v)
        faces.append(f + offset)
        offset += len(v)
    return trimesh.Trimesh(np.vstack(vertices), np.vstack(faces), process=True)


def write(mesh, filename, limit=None):
    if limit and len(mesh.faces) > limit:
        v, f = fast_simplification.simplify(mesh.vertices, mesh.faces, target_count=limit)
        mesh = trimesh.Trimesh(v, f)
    mesh.export(os.path.join(OUT, filename))
    return len(mesh.faces)


leaves = read_leaves(STEP)
imu_shape = next(s for p, n, s in leaves if any(x.startswith("LGA-14") for x in p))
imu_vertices, _ = triangles(imu_shape)
imu = (imu_vertices.min(0) + imu_vertices.max(0)) / 2
imu[0] = 0.0

grouped = {}
for path, leaf, shape in leaves:
    top = path[1] if len(path) > 1 else leaf
    group = GROUPS[top.rsplit(":", 1)[0]]
    grouped.setdefault(top if group == "prop" else group, []).append(shape)

os.makedirs(OUT, exist_ok=True)
report = {"origin_cad_mm": imu.tolist(), "groups": {}, "rotors": {}}
hubs = {}
props = {}
for key, shapes in grouped.items():
    group = "prop" if key.startswith("Propeller") else key
    properties = [mass_properties(s) for s in shapes]
    density = MASS_KG[group] / sum(v for v, _, _ in properties)
    parts = [(v * density, to_base(c, imu), R @ (i * density) @ R.T * 1e-6) for v, c, i in properties]
    items = []
    for shape in shapes:
        vertices, faces = triangles(shape)
        items.append(((R @ (vertices - imu).T).T * 1e-3, faces))
        if group == "motors":
            centre = (items[-1][0].min(0) + items[-1][0].max(0)) / 2
            hubs[{(1, -1): 0, (-1, 1): 1, (1, 1): 2, (-1, -1): 3}[(int(np.sign(centre[0])), int(np.sign(centre[1])))]] = centre
    mass, centre, inertia = combine(parts)
    mesh = merge(items)
    if group == "prop":
        props[key] = (mesh, mass, centre, inertia)
    else:
        report["groups"][key] = {
            "faces": write(mesh, key + ".stl", MAX_FACES.get(key)),
            "bounds": mesh.bounds.tolist(),
            "mass": mass,
            "com": centre.tolist(),
            "inertia": inertia.tolist(),
        }

for key, (mesh, mass, centre, inertia) in props.items():
    middle = mesh.bounds.mean(0)
    index = min(hubs, key=lambda k: np.linalg.norm(hubs[k][:2] - middle[:2]))
    hub = np.array([*hubs[index][:2], middle[2]])
    local = mesh.copy()
    local.vertices -= hub
    report["rotors"][index] = {
        "source": key,
        "hub": hub.tolist(),
        "faces": write(local, f"prop_{index}.stl"),
        "mass": mass,
        "com": (centre - hub).tolist(),
        "inertia": inertia.tolist(),
    }

print(json.dumps(report, indent=1))
