"""Corner-parking geometry in the simulated DLZ frame, +X east and +Y north."""

import math

import cv2
import numpy as np

HALF_PAD = 2.4384 / 2
GOAL = np.array([-0.95, 0.95])
# Rounded out from plan-view bounds of the wrapped frame and film.
HALF_PLANE = np.array([0.145, 0.425])
# Covers the camera housing, treads and spherical rear wheels at any yaw.
ROVER_RADIUS = 0.10
EDGE_RESERVE = 0.12
GOAL_TOLERANCE = 0.09
PARK_GAP = 0.80


def margins(xy):
    """Distance from the conservative rover disk to the airframe box and outer boundary."""
    d = np.abs(xy)
    gap = float(np.linalg.norm(np.maximum(0.0, d - HALF_PLANE))) - ROVER_RADIUS
    return gap, HALF_PAD - float(np.max(d)) - ROVER_RADIUS


def validate_route(centered_poses):
    """Check recorded physics poses rather than sampling only the camera frames."""
    for xy in centered_poses:
        gap, edge = margins(xy)
        if gap <= 0 or edge < EDGE_RESERVE:
            raise ValueError("Route violates the airframe envelope or DLZ edge reserve")
    check_stop(centered_poses[-1])


def check_stop(xy):
    gap, edge = margins(xy)
    if gap < PARK_GAP or edge < EDGE_RESERVE or np.linalg.norm(xy - GOAL) > GOAL_TOLERANCE:
        raise ValueError("Final position outside the corner parking constraints")


def overview(frames, i, stats=None):
    """Render a north-up telemetry diagram for the Foxglove Image panel and web player."""
    image = np.full((800, 800, 3), 255, dtype=np.uint8)
    scale = 300
    ink = (57, 39, 24)
    muted = (128, 106, 87)
    blue = (214, 120, 42)
    green = (100, 123, 11)
    orange = (52, 104, 235)
    light = (236, 229, 221)
    aa = cv2.LINE_AA

    def px(x, y):
        return round(400 + x * scale), round(400 - y * scale)

    if stats:
        scale = 340 / max(
            1.25, np.max(np.abs(stats["corners"])), np.max(np.abs(stats["aircraft"])) + 0.45
        )
        border = np.int32([px(*p) for p in stats["corners"]])
        cv2.fillConvexPoly(image, border, (249, 247, 245), aa)
        cv2.polylines(image, [border], True, muted, 3, aa)
        cv2.circle(image, px(*stats["target"]), round(scale * 0.075), green, 4, aa)
        c, s = math.cos(stats["yaw"]), math.sin(stats["yaw"])

        def body(x, y):
            a, b = stats["aircraft"]
            return px(a + c * x - s * y, b + s * x + c * y)

        outline = np.int32(
            [
                body(x, y)
                for x, y in [(-0.145, -0.425), (0.145, -0.425), (0.145, 0.425), (-0.145, 0.425)]
            ]
        )
        cv2.fillConvexPoly(image, outline, (235, 221, 203), aa)
        cv2.polylines(image, [outline], True, muted, 2, aa)
        cv2.line(image, body(0, -0.41), body(0, 0.41), ink, 13, aa)
        for y in (-0.4, 0.4):
            cv2.line(image, body(-0.12, y), body(0.04, y), ink, 8, aa)
        cv2.circle(image, body(-0.04, 0), 9, ink, -1, aa)
        f = frames[i]
        current = frames[: i + 1]
        title_text = f["phase"].upper()
        if "leg" in f:
            title_text = f"{f['leg']}  /  {f['phase']}".upper()
            cv2.circle(image, px(*stats["dock"]), round(scale * 0.02), green, 3, aa)
            if f["leg"] == "delivery":
                peer = px(*stats["waiting"])
            else:
                trail = [px(p["dlz_x_m"], p["dlz_y_m"]) for p in current if p["leg"] == "delivery"]
                cv2.polylines(image, [np.int32(trail)], False, muted, 4, aa)
                peer = trail[-1]
                current = [p for p in current if p["leg"] == "capture"]
            cv2.circle(image, peer, round(scale * ROVER_RADIUS), muted, -1, aa)
            cv2.putText(
                image,
                "P",
                (peer[0] - 8, peer[1] + 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 255),
                2,
                aa,
            )
        route = [px(p["dlz_x_m"], p["dlz_y_m"]) for p in current]
        cv2.polylines(image, [np.int32(route)], False, blue, 6, aa)
        for p in current[::4]:
            cv2.circle(image, px(p["estimated_dlz_x_m"], p["estimated_dlz_y_m"]), 5, orange, -1, aa)
        x, y = f["dlz_x_m"], f["dlz_y_m"]
        h = f["yaw_rad"]
        cv2.circle(image, px(x, y), round(scale * ROVER_RADIUS), blue, 3, aa)
        cv2.arrowedLine(
            image,
            px(x, y),
            px(x + 0.18 * math.cos(h), y + 0.18 * math.sin(h)),
            ink,
            5,
            aa,
            tipLength=0.3,
        )
        for x, title, color in [
            (25, "Gazebo", blue),
            (235, "Fused position", orange),
            (566, "Target", green),
        ]:
            cv2.putText(image, title, (x, 780), cv2.FONT_HERSHEY_SIMPLEX, 0.85, color, 2, aa)
        cv2.putText(image, title_text, (25, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9, ink, 2, aa)
        cv2.putText(image, "NORTH", (660, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, ink, 2, aa)
        return cv2.imencode(".png", image)[1].tobytes()

    def label(x, y, text, color=ink):
        cv2.putText(image, text, px(x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, aa)

    def box(dx, dy, color, width=-1):
        cv2.rectangle(image, px(-dx, dy), px(dx, -dy), color, width, aa)

    box(HALF_PAD, HALF_PAD, (247, 244, 241))
    box(HALF_PAD - EDGE_RESERVE, HALF_PAD - EDGE_RESERVE, (253, 252, 250))
    for val in (-1, -0.5, 0, 0.5, 1):
        cv2.line(image, px(-HALF_PAD, val), px(HALF_PAD, val), light, 1, aa)
        cv2.line(image, px(val, -HALF_PAD), px(val, HALF_PAD), light, 1, aa)
    box(HALF_PAD, HALF_PAD, muted, 3)
    cv2.circle(image, px(*GOAL), round(scale * GOAL_TOLERANCE), green, 4, aa)
    label(-0.78, 0.93, "Corner target", green)
    label(0.74, 0.96, "N")
    cv2.arrowedLine(image, px(0.65, 0.88), px(0.65, 1.11), ink, 3, aa, tipLength=0.23)
    box(*HALF_PLANE, (236, 220, 201))
    box(*HALF_PLANE, muted, 2)
    box(0.02, 0.408, ink)
    box(0.105, 0.087, ink)
    for sign in (-1, 1):
        cv2.line(image, px(-0.12, 0.403 * sign), px(0.043, 0.403 * sign), ink, 8, aa)
    label(-0.36, -0.18, "21")
    label(0.05, -0.18, "24")
    label(0.23, -0.025, "Aircraft")
    label(0.23, -0.14, "envelope", muted)
    # Reference endpoint of the original straight run in this same scene.
    cv2.circle(image, px(-0.85, 0.018), round(scale * ROVER_RADIUS), muted, 2, aa)
    label(-1.03, -0.18, "Old stop", muted)
    route = [px(f["dlz_x_m"], f["dlz_y_m"]) for f in frames]
    for a, b in zip(route[::4], route[2::4]):
        cv2.line(image, a, b, muted, 4, aa)
    if i:
        cv2.polylines(image, [np.int32(route[: i + 1])], False, blue, 6, aa)
    for f in frames[: i + 1 : 3]:
        if f["valid"]:
            cv2.circle(image, px(f["estimated_dlz_x_m"], f["estimated_dlz_y_m"]), 5, orange, -1, aa)

    f = frames[i]
    x, y = f["dlz_x_m"], f["dlz_y_m"]
    yaw = f["yaw_rad"]
    cv2.circle(image, px(x, y), round(scale * ROVER_RADIUS), blue, 3, aa)

    def local(u, v):
        return px(
            x + u * math.cos(yaw) - v * math.sin(yaw), y + u * math.sin(yaw) + v * math.cos(yaw)
        )

    rover = np.int32(
        [local(u, v) for u, v in [(-0.06, 0.067), (0.06, 0.067), (0.06, -0.067), (-0.06, -0.067)]]
    )
    cv2.fillConvexPoly(image, rover, blue, aa)
    cv2.arrowedLine(image, local(0, 0), local(0.18, 0), ink, 4, aa, tipLength=0.32)
    label(-1.04, -0.83, "Rover path", blue)
    label(-1.04, -0.96, "Tag estimate", orange)
    label(0.34, -0.96, "2.44 m DLZ", muted)
    ok, png = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 5])
    if not ok:
        raise ValueError("Could not render DLZ view")
    return png.tobytes()
