# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["cadquery-ocp-novtk==8.0.1.2.0", "numpy", "scipy", "pillow"]
# ///
import argparse
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound
from PIL import Image
from scipy.spatial.transform import Rotation

SOURCE_SHA256 = "ca8cf2491dd40999d7c939f97a104b3bf7009d8b0edc876aa6ccf57f4ed78aab"
MODEL = Path(__file__).resolve().parent
MESHES = MODEL / "meshes"


def export_aircraft(source):
    if hashlib.sha256(source.read_bytes()).hexdigest() != SOURCE_SHA256:
        raise ValueError("Expected the Wrapped airframe.step export used for this tag layout")
    reader = STEPControl_Reader()
    if reader.ReadFile(str(source)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError("Cannot load the STEP assembly")
    assembly = reader.OneShape()
    solids = []
    explorer = TopExp_Explorer(assembly, TopAbs_SOLID)
    while explorer.More():
        solids.append(explorer.Current())
        explorer.Next()
    if len(solids) != 127:
        raise ValueError("Unexpected STEP assembly structure")
    MESHES.mkdir(parents=True, exist_ok=True)
    for name, parts in (("wrapped_frame", solids[:122]), ("wrapped_film", solids[122:])):
        builder = BRep_Builder()
        group = TopoDS_Compound()
        builder.MakeCompound(group)
        for part in parts:
            builder.Add(group, part)
        BRepMesh_IncrementalMesh(group, 0.06, False, 0.34, True)
        writer = StlAPI_Writer()
        writer.ASCIIMode = False
        if not writer.Write(group, str(MESHES / f"{name}.stl")):
            raise ValueError(f"Cannot export {name}")


def read_mesh(name):
    return np.fromfile(MESHES / f"{name}.stl", dtype="(3,)f4,(3,3)f4,u2", offset=84)["f1"].astype(
        float
    )


def surface(triangles, x, y, side):
    x, y = np.broadcast_arrays(x, y)
    mask = (
        (triangles[:, :, 0].min(axis=1) <= x.max())
        & (triangles[:, :, 0].max(axis=1) >= x.min())
        & (triangles[:, :, 1].min(axis=1) <= y.max())
        & (triangles[:, :, 1].max(axis=1) >= y.min())
    )
    depth = np.full(x.shape, -np.inf)
    for a, b, c in triangles[mask]:
        dx, dy, dz = b - a
        ex, ey, ez = c - a
        det = dx * ey - dy * ex
        if abs(det) < 1e-10:
            continue
        u = ((x - a[0]) * ey - (y - a[1]) * ex) / det
        v = ((y - a[1]) * dx - (x - a[0]) * dy) / det
        inside = (u >= -1e-8) & (v >= -1e-8) & (u + v <= 1 + 1e-8)
        np.maximum(depth, side * (a[2] + u * dz + v * ez), out=depth, where=inside)
    return depth * side


WIDTH_MM = 63.5
CLEARANCE_MM = 0.18
GRID = 41
LIFT_MM = 236
# STEP cross-section center in mm and outward direction along the projection axis.
MOUNTS = {
    # The payload mounts on CAD +Z, opposite the wheels. From there CAD +X is left.
    20: (362, 113, 1),
    21: (0, 149.225, 1),
    22: (-315, 113, 1),
    23: (-315, 113, -1),
    24: (0, 149.225, -1),
    25: (315, 113, -1),
    26: (48, 182, 1),
    27: (48, 182, -1),
}


def sticker_points(tag_id, frame, film):
    cx, cy, sign = MOUNTS[tag_id]
    fin = tag_id in (26, 27)
    faces = frame[:, :, [2, 1, 0]] if fin else film
    direction = sign if fin else -sign
    axis = np.linspace(-WIDTH_MM / 2, WIDTH_MM / 2, GRID)
    u, v = np.meshgrid(axis, axis)

    def project(u, v):
        x, y = cx + direction * u, cy + v
        depth = sign * surface(faces, x, y, sign)
        if not np.isfinite(depth).all():
            raise ValueError(f"Tag {tag_id} crosses a surface boundary")
        if tag_id == 24:
            # Bridge the small rib/film intersection with a smooth shoulder.
            rib = -surface(frame, np.zeros_like(y), y, -1)
            spar = -surface(frame, x, np.full_like(x, 146.1), -1)
            depth = np.maximum(depth, rib - np.maximum(np.abs(x) - 3.2, 0) ** 2 / 12)
            depth = np.maximum(depth, spar - np.maximum(np.abs(y - 149.225) - 3.2, 0) ** 2 / 15)
        depth = sign * (depth + CLEARANCE_MM)
        # The SDF applies roll -90 and yaw +90, mapping CAD (X,Y,Z) to (-Z,X,-Y).
        xyz = (-x, depth, LIFT_MM - y) if fin else (-depth, x, LIFT_MM - y)
        return np.stack(xyz, axis=2)

    points = project(u, v)
    for coord in (u, v):
        dim = 1 if coord is u else 0
        length = np.linalg.norm(np.diff(points, axis=dim), axis=2).sum(axis=dim)
        coord *= np.expand_dims(WIDTH_MM / length, dim)
        points = project(u, v)
    hardware = surface(frame[:, :, [2, 1, 0]] if fin else frame, cx + direction * u, cy + v, sign)
    depth = points[:, :, 1] if fin else -points[:, :, 0]
    if (sign * (depth - hardware)).min() < 0.05:
        raise ValueError(f"Tag {tag_id} intersects the frame")
    return points


def write_tag(tag_id, points):
    # Fit the detector frame to the black square, omitting the quiet zone.
    edge = (GRID - 1) // 10
    black = points[edge:-edge, edge:-edge]
    center = black.mean(axis=(0, 1))
    right = (black[:, -1] - black[:, 0]).mean(axis=0)
    down = (black[-1] - black[0]).mean(axis=0)
    right /= np.linalg.norm(right)
    inward = np.cross(right, down)
    inward /= np.linalg.norm(inward)
    rotation = np.column_stack((right, np.cross(inward, right), inward))
    local = (points - center) @ rotation
    texture = MODEL.parent / "AprilTag36h11" / f"tag36h11_{tag_id:05d}.png"
    with Image.open(texture) as image:
        cells = np.asarray(image.convert("L"))[20::40, 20::40] < 128
    if cells.shape != (10, 10):
        raise ValueError(f"Expected a 10-cell tag texture for {tag_id}")
    # Source textures are rotated 180 degrees in the native AprilTag detector frame.
    cells = cells[::-1, ::-1]
    subdivisions = (GRID - 1) // 10
    for ink, suffix in [(False, ""), (True, "_ink")]:
        rows, cols = np.indices((GRID - 1, GRID - 1))
        r, c = np.where(cells[rows // subdivisions, cols // subdivisions] == ink)
        vertices = local[r, c], local[r + 1, c], local[r, c + 1], local[r + 1, c + 1]
        a, b, c, d = vertices
        faces = np.concatenate([np.stack((a, b, c), axis=1), np.stack((c, b, d), axis=1)])
        normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
        facets = np.zeros(len(faces), dtype="(3,)<f4,(3,3)<f4,<u2")
        facets["f0"] = normals / np.linalg.norm(normals, axis=1, keepdims=True)
        facets["f1"] = faces / 1000
        with (MESHES / f"tag_{tag_id}{suffix}.stl").open("wb") as f:
            f.write(bytes(80))
            f.write(len(faces).to_bytes(4, "little"))
            f.write(facets.tobytes())
    print(f"Tag {tag_id} depth range {np.ptp(local[:, :, 2]):.3f} mm")
    return center / 1000, Rotation.from_matrix(rotation).as_quat()


def fit_tags():
    frame, film = read_mesh("wrapped_frame"), read_mesh("wrapped_film")
    model = ET.parse(MODEL / "model.sdf")
    world = ET.parse(MODEL.parents[1] / "worlds/payload_aircraft.sdf")
    pose = np.fromstring(world.findtext("world/include/pose"), sep=" ")
    if np.any(pose[3:]):
        raise ValueError("Expected unrotated aircraft")
    lines = ["family: tag36h11", f"size_m: {WIDTH_MM * 0.8 / 1000:g}", "tags:"]
    for visual in model.findall("model/link/visual"):
        name = visual.get("name")
        if not name.startswith("tag_"):
            continue
        tag_id = int(name.split("_")[1])
        origin, quat = write_tag(tag_id, sticker_points(tag_id, frame, film))
        p = visual.find("pose")
        p.set("rotation_format", "quat_xyzw")
        p.text = " ".join(f"{v:.9f}" for v in [*origin, *quat])
        ink = model.find(f"model/link/visual[@name='ink_{tag_id}']/pose")
        ink.set("rotation_format", "quat_xyzw")
        ink.text = p.text
        x, y, z = pose[:3] + origin
        q = ", ".join(f"{v:.9f}" for v in quat)
        lines.append(
            f"  - {{id: {tag_id}, x: {x:.9f}, y: {y:.9f}, z: {z:.9f}, orientation_xyzw: [{q}]}}"
        )
    ET.indent(model, space="  ")
    (MODEL / "model.sdf").write_text(
        ET.tostring(model.getroot(), encoding="unicode") + "\n", encoding="utf8"
    )
    config = MODEL.parents[2] / "ros_ws/src/sae/payload/config/aircraft_apriltag_map.yaml"
    config.write_text("\n".join(lines) + "\n", encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    export_aircraft(args.source)
    fit_tags()
