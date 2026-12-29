"""Aircraft-relative, level-camera pose fit used while returning to the spar."""

import math

import cv2
import numpy as np

from payload.delivery import BACK, FINS, FRONT, SPAR, vector
from payload.dlz import SPAR_OFFSET, planar_rotation


def capture_pose(camera, detections, intrinsics, distortion, estimate, heading, *, delivery=False):
    """Fit x, y and heading from the same corner order used for delivery.

    The previous fused pose supplies an initial guess and limits ambiguity of
    small single markers. It never supplies an observation when tags are lost.
    """
    pixels = {}
    for tag in detections:
        if (
            tag.id not in camera.all_points
            or tag.family != camera.family
            or tag.hamming != 0
            or not tag.decision_margin >= 30
        ):
            continue
        if tag.id in pixels or len(tag.corners) != 4:
            raise ValueError("Duplicate or malformed aircraft detection")
        pixels[tag.id] = [(p.x, p.y) for p in tag.corners]
    ids = sorted(pixels)
    if delivery and (FRONT.isdisjoint(ids) or not set(ids) <= (FRONT | FINS)):
        raise ValueError("Delivery requires dock-side markers")
    if not ids or (not delivery and len(ids) == 1 and ids[0] not in FINS | {SPAR}):
        raise ValueError("Need mapped face pair, visible fin or near spar")
    if FRONT.intersection(ids) and BACK.intersection(ids) or FINS.issubset(ids):
        raise ValueError("Contradictory aircraft faces")

    k = vector(intrinsics, 9).reshape(3, 3)
    f = k.diagonal()[:2]
    d = np.asarray(distortion, dtype=float)
    img = np.concatenate([pixels[i] for i in ids]).astype(float)
    if (
        min(f) <= 0
        or not np.isfinite(img).all()
        or d.size not in (0, 4, 5, 8, 12, 14)
        or not np.isfinite(d).all()
    ):
        raise ValueError("Invalid camera calibration or pixels")
    if (
        min(abs(cv2.contourArea(img[j : j + 4].astype(np.float32))) for j in range(0, len(img), 4))
        < 40
    ):
        raise ValueError("Tag too small for alignment")
    image = cv2.undistortPoints(img, k, d).reshape(-1, 2)
    if delivery and len(ids) == 1:
        span = np.linalg.norm((image - np.roll(image, 1, axis=0)) * f, axis=1)
        if min(span) < 18.0:
            raise ValueError("Too few pixels for single-tag tracking")
    image = camera.level_rays(image)
    prior = vector([*(np.asarray(estimate) - SPAR_OFFSET), heading + camera.yaw_rad], 3)
    try:
        return fit(camera, ids, image, f, prior, delivery=delivery)
    except ValueError as exc:
        if len(ids) < 3:
            raise
        # A grazing view of the curved wing can distort an entire tag. Drop
        # at most one tag and only accept a mutually consistent consensus.
        fits = []
        for j in range(len(ids)):
            keep = ids[:j] + ids[j + 1 :]
            try:
                fits.append(
                    fit(
                        camera,
                        keep,
                        np.delete(image, slice(4 * j, 4 * j + 4), axis=0),
                        f,
                        prior,
                        delivery=delivery,
                    )
                )
            except ValueError:
                continue
        if not fits or any(
            math.dist(p, fits[0][0]) > 0.035
            or abs(math.remainder(h - fits[0][1], math.tau)) > 0.065
            for p, h, _ in fits
        ):
            raise ValueError("No consistent tag subset") from exc
        return min(fits, key=lambda t: (SPAR not in t[2], math.dist(t[0][:2], prior[:2])))


def fit(camera, ids, image, f, prior, *, delivery=False):
    obj = np.concatenate([camera.all_points[i] for i in ids])
    state = prior.copy()
    # The gyro is the stronger heading reference for a single almost
    # head-on tag. Pixel residuals still have to pass independently.
    weights = np.array([10.0, 10.0, 6.0]) if len(ids) > 1 else np.array([22.0, 22.0, 30.0])
    # Looking along the span, only a single fin may be visible. At long
    # range prefer its bearing and keep the parked/odometric position.
    far_fin = (
        len(ids) == 1 and ids[0] in FINS and math.dist(obj[:, :2].mean(axis=0), prior[:2]) > 0.9
    )
    if far_fin:
        spans = np.linalg.norm((image - np.roll(image, 1, axis=0)) * f, axis=1)
        if min(spans) < 14.0:
            raise ValueError("Distant fin too small for a reliable bearing")
        weights = np.array([100.0, 100.0, 12.0])
    for _ in range(7):
        rot = planar_rotation(state[2])
        cam = state[:2] + rot @ camera.offset[:2]
        forward, left = ((obj[:, :2] - cam) @ rot).T
        if min(forward) < 0.065 or max(forward) > 4.0:
            raise ValueError("Tag not in front of camera")
        optical = (
            np.column_stack([-left, camera.expected_z + camera.offset[2] - obj[:, 2]])
            / forward[:, None]
        )
        error = (optical - image) * f
        if np.max(np.linalg.norm(error, axis=1)) < 0.10:
            break
        df = np.column_stack([np.tile(-rot[:, 0], (len(obj), 1)), left + camera.offset[1]])
        dl = np.column_stack([np.tile(-rot[:, 1], (len(obj), 1)), -forward - camera.offset[0]])
        jac = -optical[:, :, None] * df[:, None, :]
        jac[:, 0] -= dl
        jac *= (f / forward[:, None])[:, :, None]
        jac = jac.reshape(-1, 3)
        delta = np.linalg.solve(
            jac.T @ jac + np.diag(weights**2), jac.T @ error.ravel() + weights**2 * (state - prior)
        )
        if not np.isfinite(delta).all():
            raise ValueError("Invalid tag fit")
        if np.linalg.norm(delta) < 1e-6 or _ == 6:
            break
        state -= delta

    if not np.max(np.linalg.norm(error, axis=1)) <= 3.0:
        raise ValueError("Inconsistent aircraft corner fit")
    if np.linalg.norm(state[:2] - prior[:2]) > 0.15 or abs(state[2] - prior[2]) > 0.35:
        raise ValueError("Tag pose disagrees with odometry")
    lens = np.r_[cam, camera.expected_z + camera.offset[2]]
    for i in ids:
        ray = camera.all_points[i].mean(axis=0) - lens
        distance = np.linalg.norm(ray)
        if camera.normals[i] @ ray < 0.06 * distance:
            raise ValueError("Camera behind printed face")
        if len(ids) == 1 and distance > (1.55 if delivery else (0.57 if i == SPAR else 1.9)):
            raise ValueError("Single marker outside usable range")
    if far_fin and np.linalg.norm(state[:2] - prior[:2]) > 0.025:
        raise ValueError("Distant fin bearing disagrees with estimated position")
    return np.r_[state[:2], camera.expected_z], camera.rover_yaw(state[2]), ids
