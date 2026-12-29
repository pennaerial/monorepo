"""Write lossless Foxglove images, overlays, measurements and a standalone player."""

import base64
import json
from pathlib import Path

from foxglove_schemas_protobuf.CompressedImage_pb2 import CompressedImage
from foxglove_schemas_protobuf.ImageAnnotations_pb2 import ImageAnnotations
from mcap.reader import make_reader
from mcap.writer import Writer
from mcap_protobuf.writer import register_schema
from parking import overview


def annotations(frame):
    msg = ImageAnnotations()
    msg.timestamp.FromNanoseconds(frame["sim_ns"])
    for name, points in frame["boxes"].items():
        poly = msg.points.add(type=2, thickness=3)
        poly.timestamp.CopyFrom(msg.timestamp)
        poly.outline_color.r, poly.outline_color.g, poly.outline_color.b, poly.outline_color.a = (
            0.1,
            1,
            0.85,
            1,
        )
        for x, y in points:
            poly.points.add(x=x, y=y)
        label = msg.texts.add(text=name, font_size=26)
        label.timestamp.CopyFrom(msg.timestamp)
        label.position.x = min(p[0] for p in points)
        label.position.y = min(p[1] for p in points) - 34
        label.text_color.r = label.text_color.g = label.text_color.b = label.text_color.a = 1
        label.background_color.a = 0.85
    return msg


def mcap(path, frames, *, exchange=False):
    with path.open("wb") as stream:
        writer = Writer(stream, enable_data_crcs=True)
        writer.start()
        schema_id = register_schema(writer, CompressedImage)
        camera = writer.register_channel("/rover/camera", "protobuf", schema_id)
        pad = writer.register_channel("/dlz/overview", "protobuf", schema_id)
        overlay = writer.register_channel(
            "/rover/tags", "protobuf", register_schema(writer, ImageAnnotations)
        )
        props = {
            k: {
                "type": (
                    "boolean"
                    if isinstance(v, bool)
                    else "string"
                    if isinstance(v, str)
                    else "number"
                )
            }
            for k, v in frames[-1].items()
            if k not in ("png", "boxes", "overview")
        }
        schema = writer.register_schema(
            "ExchangeSample" if exchange else "DeliverySample",
            "jsonschema",
            json.dumps({"type": "object", "properties": props}).encode(),
        )
        channel = writer.register_channel("/exchange" if exchange else "/delivery", "json", schema)
        for i, f in enumerate(frames):
            ns = f["sim_ns"]
            image = CompressedImage(
                frame_id="camera_optical_frame", format="png", data=base64.b64decode(f["png"])
            )
            image.timestamp.FromNanoseconds(ns)
            diagram = CompressedImage(
                frame_id="dlz_overhead", format="png", data=base64.b64decode(f["overview"])
            )
            diagram.timestamp.FromNanoseconds(ns)
            sample = {k: v for k, v in f.items() if k in props and v is not None}
            for ch, data in [
                (camera, image.SerializeToString()),
                (pad, diagram.SerializeToString()),
                (overlay, annotations(f).SerializeToString()),
                (channel, json.dumps(sample, allow_nan=False).encode()),
            ]:
                writer.add_message(ch, ns, data, ns, sequence=i)
        writer.finish()

    # Verify every serialized frame and the final saved event against the input.
    with path.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        seen = set()
        for schema, ch, msg in reader.iter_messages():
            f = frames[msg.sequence]
            assert msg.log_time == f["sim_ns"]
            seen.add((ch.topic, msg.sequence))
            if ch.topic in ("/rover/camera", "/dlz/overview"):
                image = CompressedImage.FromString(msg.data)
                assert image.timestamp.ToNanoseconds() == msg.log_time
                key = "png" if ch.topic == "/rover/camera" else "overview"
                assert image.data == base64.b64decode(f[key])
            elif ch.topic == "/rover/tags":
                assert ImageAnnotations.FromString(msg.data) == annotations(f)
            else:
                assert json.loads(msg.data) == {
                    k: v for k, v in f.items() if k in props and v is not None
                }
        assert len(seen) == len(frames) * 4


def write_replays(output, frames, stats):
    for i, frame in enumerate(frames):
        frame["overview"] = base64.b64encode(overview(frames, i)).decode()
    path = output / "delivery.mcap"
    mcap(path, frames)
    print("Verified", path)
    write_player(output, frames, stats)


def write_player(output, frames, stats):
    template = Path(__file__).with_name("player.html").read_text(encoding="utf-8")
    assets = Path(__file__).resolve().parents[2] / "records/assets"
    for view in ("mountedangle", "gear"):
        png = (assets / f"dock-{view}.png").read_bytes()
        template = template.replace(f"__{view}__", base64.b64encode(png).decode())
    data = json.dumps(dict(frames=frames, stats=stats), separators=(",", ":"), allow_nan=False)
    (output / "delivery.html").write_text(
        template.replace("/*REPLAY*/null", data), encoding="utf-8"
    )
