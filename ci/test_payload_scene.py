import math
import struct
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
GAZEBO = ROOT / "gz-models"
MODELS = GAZEBO / "models"
CONFIG = ROOT / "ros_ws/src/sae/payload/config"
AIRCRAFT = MODELS / "advanced_aircraft"


def numbers(element, path):
    return tuple(map(float, element.findtext(path).split()))


class PayloadScene(unittest.TestCase):
    def check_tags(self, tags, filename, expected_ids):
        config = yaml.safe_load((CONFIG / filename).read_text())
        self.assertEqual(config["family"], "tag36h11")
        self.assertEqual(len(config["tags"]), len(expected_ids))
        self.assertEqual({t["id"] for t in config["tags"]}, expected_ids)
        self.assertEqual(set(tags), expected_ids)
        for entry in config["tags"]:
            tag_id = entry["id"]
            visual, (x, y, z, roll, pitch, yaw) = tags[tag_id]
            with self.subTest(tag=tag_id):
                for axis, position in zip("xyz", (x, y, z)):
                    self.assertAlmostEqual(position, entry[axis], places=6)
                self.assertAlmostEqual(roll, -math.pi / 2, places=4)
                self.assertEqual(pitch, 0)
                angle = math.remainder(yaw + math.pi / 2 - entry["yaw"], 2 * math.pi)
                self.assertAlmostEqual(angle, 0, delta=0.0001)
                self.assertEqual(numbers(visual, "geometry/plane/normal"), (0, 0, 1))
                width, height = numbers(visual, "geometry/plane/size")
                self.assertEqual(width, height)
                self.assertGreater(z, height / 2)
                self.assertAlmostEqual(width * 8 / 10, config["size_m"])
                texture = f"AprilTag36h11/tag36h11_{tag_id:05d}.png"
                self.assertEqual(visual.findtext(".//albedo_map"), "model://" + texture)
                self.assertTrue((MODELS / texture).is_file())

    def test_ring(self):
        world = ET.parse(GAZEBO / "worlds/payload_apriltags.sdf").find("world")
        tags = {
            int(model.get("name").removeprefix("apriltag_")): (
                model.find("link/visual"),
                numbers(model, "pose"),
            )
            for model in world.findall("model")
            if model.get("name").startswith("apriltag_")
        }
        self.check_tags(tags, "apriltag_map.yaml", set(range(10, 18)))

    def test_aircraft(self):
        world = ET.parse(GAZEBO / "worlds/payload_aircraft.sdf").find("world")
        self.assertEqual(world.get("name"), "payload_aircraft")
        include = world.find("include")
        self.assertEqual(include.findtext("uri"), "model://advanced_aircraft")
        x0, y0, z0, *rotation = numbers(include, "pose")
        self.assertEqual(rotation, [0, 0, 0])
        sdf = ET.parse(AIRCRAFT / "model.config").findtext("sdf")
        model = ET.parse(AIRCRAFT / sdf).find("model")
        self.assertEqual(model.findtext("static"), "true")
        config = yaml.safe_load((CONFIG / "aircraft_apriltag_map.yaml").read_text())
        self.assertEqual(config["family"], "tag36h11")
        self.assertEqual(config["size_m"], 0.0508)
        entries = {tag["id"]: tag for tag in config["tags"]}
        self.assertEqual(len(config["tags"]), 8)
        self.assertEqual(set(entries), set(range(20, 28)))
        found = set()
        for visual in model.findall("link/visual"):
            name = visual.get("name")
            if not name.startswith("tag_"):
                continue
            tag_id = int(name.split("_")[1])
            self.assertNotIn(tag_id, found)
            found.add(tag_id)
            entry = entries[tag_id]
            pose = numbers(visual, "pose")
            x, y, z, qx, qy, qz, qw = pose
            for axis, position in zip("xyz", (x + x0, y + y0, z + z0)):
                self.assertAlmostEqual(position, entry[axis])
            self.assertEqual(tuple(entry["orientation_xyzw"]), pose[3:])
            self.assertAlmostEqual(math.hypot(*pose[3:]), 1)
            outward_x = -2 * (qx * qz + qw * qy)
            outward_y = -2 * (qy * qz - qw * qx)
            if tag_id in (26, 27):
                self.assertGreater(y * outward_y, 0.4)
            else:
                self.assertGreater(outward_x * (-1 if tag_id in (20, 21, 22) else 1), 0.95)
            if tag_id in (21, 24):
                self.assertAlmostEqual(y, 0)
            elif tag_id in (20, 25, 26):
                self.assertGreater(y, 0)
            else:
                self.assertLess(y, 0)
            ink = model.find(f"link/visual[@name='ink_{tag_id}']")
            for layer, suffix in ((visual, ""), (ink, "_ink")):
                self.assertEqual(layer.find("pose").get("rotation_format"), "quat_xyzw")
                self.assertEqual(numbers(layer, "pose"), pose)
                self.assertEqual(
                    layer.findtext("geometry/mesh/uri"),
                    f"model://advanced_aircraft/meshes/tag_{tag_id}{suffix}.stl",
                )
        self.assertEqual(found, set(entries))
        # The offset fitting is on the dock face, to the left of a viewer facing tag 21.
        self.assertAlmostEqual(entries[20]["y"] - y0, 0.362)
        self.assertAlmostEqual(entries[22]["y"] - y0, -0.315)
        for tag_id in (26, 27):
            self.assertAlmostEqual(entries[tag_id]["x"] - x0, -0.048)

    def test_mesh(self):
        link = ET.parse(AIRCRAFT / "model.sdf").find("model/link")
        for kind in ["visual", "collision"]:
            for name, mesh_name in (("airframe", "frame"), ("film", "film")):
                item = link.find(f"{kind}[@name='{name}_{kind}']")
                mesh = item.find("geometry/mesh")
                self.assertEqual(
                    mesh.findtext("uri"),
                    f"model://advanced_aircraft/meshes/wrapped_{mesh_name}.stl",
                )
                self.assertEqual(numbers(mesh, "scale"), (0.001,) * 3)
                x, y, z, roll, pitch, yaw = numbers(item, "pose")
                self.assertEqual((x, y, z, pitch), (0, 0, 0.236, 0))
                self.assertAlmostEqual(roll, -math.pi / 2)
                # CAD +Z (payload) faces -X. CAD -Z (landing gear) faces +X.
                self.assertAlmostEqual(yaw, math.pi / 2)

    def test_local_export(self):
        meshes = AIRCRAFT / "meshes"
        if not (meshes / "wrapped_frame.stl").exists():
            self.skipTest("STEP export is local to the simulation machine")
        for i in range(20, 28):
            vertices = []
            for suffix in ("", "_ink"):
                data = (meshes / f"tag_{i}{suffix}.stl").read_bytes()
                count = struct.unpack_from("<I", data, 80)[0]
                self.assertGreater(count, 0)
                self.assertEqual(len(data), 84 + count * 50)
                for facet in struct.iter_unpack("<12fH", data[84:]):
                    self.assertLess(facet[2], 0)
                    vertices.extend(facet[5:12:3])
            self.assertEqual(len(vertices), 40 * 40 * 2 * 3)
            if i in (26, 27):
                self.assertAlmostEqual(max(vertices) - min(vertices), 0)
            else:
                self.assertGreater(max(vertices) - min(vertices), 0.0001)


if __name__ == "__main__":
    unittest.main()
