"""Build the offline mission worksheet from measured legs and labeled sensitivity cases."""

import argparse
import csv
import json
import math
from pathlib import Path

from mission import BONUS_LIMITS_S, MISSION_S, UNLOAD_S

HERE = Path(__file__).resolve().parent
DIST = HERE / "dist"
DATA = HERE / "data"
GAZEBO = ("cpu", "rates", "straight", "hardware", "budget", "clocks", "next")
# A distinct series per set of assumptions. Each row identifies its generating seed.
SERIES = (
    "preferred",
    "whole-flight",
    "whole-v2",
    "rtk-default",
    "rtk-flight",
    "rtk-small",
    "rtk-near",
    "rtk-wide",
    "inset315",
    "inset335",
    "inset355",
    "near335",
    "chain",
    "chain-near",
    "chain-v2",
    "unmeasured-tracks",
    "measured-tracks",
)


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def write(name, rows):
    rows = list(rows)
    if not rows:
        raise ValueError(f"No data for {name}")
    with (DATA / name).open("w", encoding="utf8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def csv_rows(path):
    with path.open(encoding="utf8", newline="") as source:
        return list(csv.DictReader(source))


def flights(source):
    keys = (
        "id plan mode wind_kn from_deg contact_s reason registered_pose landed_s "
        "rest_s disarmed_s gps_fix eph_m tilt_deg down_m_s speed_m_s miss_m along_m "
        "cross_m upright_deg dock_deg dx_east_m dy_north_m last_3m_s at_3m_deg at_1m_deg "
        "final_turn_deg heading_range_last_3m_deg"
    ).split()
    for raw in read(source):
        item = raw["flight"]
        row = {k: item.get(k) for k in keys}
        row["firmware"] = raw["review"]["firmware"]
        yield row


def trials():
    for group in GAZEBO:
        for result in sorted((DIST / group).glob("*/result.json")):
            r = read(result)
            if "legs" not in r:
                continue
            name = result.parent.relative_to(DIST).as_posix()
            if "corner" not in r:
                start = next(
                    row
                    for row in csv_rows(result.with_name("trace.csv"))
                    if row["leg"] == "capture"
                )
                if (
                    math.dist([float(start["east_m"]), float(start["north_m"])], [-0.9144, 0.9144])
                    > 1e-5
                ):
                    raise ValueError(f"Check the unrecorded waiting corner for {name}")
            if "camera" not in r:
                raise ValueError(f"Include the plan rejection and its input in {name}")
            for leg in r["legs"]:
                yield dict(
                    trial=name,
                    leg=leg["leg"],
                    outcome=leg["result"],
                    reason=leg["reason"],
                    seconds=leg["elapsed_s"],
                    camera=r["camera"],
                    width=r["image_size"][0],
                    height=r["image_size"][1],
                    fps=r["fps"],
                    phase_ms=r["phase_ms"],
                    delay_ms=r["delay_ms"],
                    mips=r["mips"],
                    workload=r["workload"],
                    processed=leg["processed"],
                    overwritten=leg["overwritten"],
                    max_age_ms=leg["max_age_ms"],
                    service_p95_ms=leg["service_p95_ms"],
                    fixes=leg["accepted"],
                    goal_error_mm=leg["goal_error_mm"],
                    saved_mm=leg.get("saved_error_mm"),
                    heading_deg=leg.get("yaw_error_deg"),
                    east_m=r["landing_enu_deg"][0],
                    north_m=r["landing_enu_deg"][1],
                    yaw_enu_deg=r["landing_enu_deg"][2],
                    corner=r.get("corner", "nw"),
                    previous=r.get("previous"),
                    target_east_m=r.get("target_enu_m", (None, None))[0],
                    target_north_m=r.get("target_enu_m", (None, None))[1],
                    support_m=r["support_clearance_m"],
                    camera_stress_only=bool(r.get("camera_stress_only"))
                    or (leg["leg"] != "plan" and r["support_clearance_m"] < 0.035),
                    tracked=r["tracked"],
                    fallback_m=r.get("fallback_gap_m", 0.8),
                    gap_m=r.get("required_gap_m", 0.8),
                    camera_z_m=r["camera_z"],
                    pitch_deg=r.get("camera_pitch_deg", 0),
                    roll_deg=r.get("camera_roll_deg", 0),
                    yaw_deg=r["camera_yaw_deg"],
                    mu=r["rear_mu"],
                    gyro_rad_s=r["gyro_bias"],
                    scale_l=r["encoder_scale"][0],
                    scale_r=r["encoder_scale"][1],
                    outage_s=r.get("drop"),
                    outage_leg=r.get("drop_leg"),
                    wait_error=r.get("wait_error"),
                    min_edge_m=r["checks"].get(leg["leg"] + "_min_edge_m"),
                    min_plane_m=r["checks"].get(leg["leg"] + "_min_airframe_m"),
                    min_peer_m=r["checks"].get("min_peer_gap_m"),
                )


def processors():
    for path in sorted((DIST / "cpu").glob("*-arm/result.json")):
        name = path.parent.name.removesuffix("-arm")
        run = read(path.parent.with_name(name) / "result.json")
        host = read(path.parent.with_name(name + "-host") / "result.json")
        arm = read(path)
        if host["frames"] != arm["frames"] or host["ticks"] != arm["ticks"]:
            raise ValueError(f"Different input recordings in {name}")
        cost = arm["instructions"]
        yield dict(
            trial=name,
            camera=run["camera"],
            width=run["image_size"][0],
            height=run["image_size"][1],
            band_px=arm["image_height"],
            frames=arm["frames"],
            poses=arm["poses"],
            arm_phases=arm["phase_mismatches"],
            host_phases=host["phase_mismatches"],
            max_delta_rad_s=arm["max_command_error_rad_s"],
            delivery=arm["terminal_phases"]["delivery"],
            capture=arm["terminal_phases"]["capture"],
            avg_mips=cost["average_million_per_s"],
            image_p95_m=cost["image_tick_million"]["p95"],
            image_max_m=cost["image_tick_million"]["max"],
            pilot_p95_m=cost["pilot_million"]["p95"],
            host_p95_ms=host["image_tick_ms"]["p95"],
            host_cpu_ms_per_s=host["cpu_ms_per_s_at_replay_rate"],
        )


def projections():
    for name in SERIES:
        folder = DIST / "projected" / name
        r = read(folder / "result.json")
        values = r["settings"]
        cases = csv_rows(folder / "cases.csv")
        if len(cases) != sum(r["results"].values()):
            raise ValueError(f"Incomplete run {name}")
        for row in cases:
            for key in ("prior_s", "prior_mm", "prior_margin_m", "prior_east_m", "prior_north_m"):
                row.setdefault(key, None)
            if "heading_error" not in values:
                row["yaw_error_deg"] = 0
            yield dict(
                series=name,
                flight=int(row["seed"]) // 10 if values["flight_metrics"] else None,
                width=values["width"],
                fps=values["fps"],
                delay_ms=values["delay_ms"],
                bias_m=values.get("position_bias", 0),
                max_yaw_deg=values.get("heading_error", 0),
                allowed_gap_m=values["fallback_gap"],
                inset_m=None if values.get("chain") else values.get("waiting_inset", 0.3048),
                extent_m=None if values["flight_metrics"] else values["extent"],
                **row,
            )


def typed(row):
    def parse(value):
        if not value:
            return None
        if value in ("True", "False"):
            return value == "True"
        try:
            x = float(value)
        except ValueError:
            return value
        if not math.isfinite(x):
            raise ValueError("Nonfinite time or measurement")
        return round(x, 7)

    return {k: parse(v) for k, v in row.items()}


def dashboard():
    def table(name):
        return list(map(typed, csv_rows(DATA / (name + ".csv"))))

    air = table("aircraft")
    ground = table("gazebo")
    cases = table("projections")
    by_run = {int(p["id"].split("-")[-1]): p for p in air if p["dock_deg"] is not None}
    for row in cases:
        if row["flight"] is not None:
            pose = by_run[row["flight"]]
            if (
                abs(row["x_m"] - pose["dx_east_m"]) > 1e-5
                or abs(row["y_m"] - pose["dy_north_m"]) > 1e-5
                or abs(row["yaw_deg"] + pose["upright_deg"] - 90) > 1e-3
            ):
                raise ValueError("Aircraft and rover case disagree about landing pose")
    baseline = [r for r in ground if r["trial"] == "cpu/v2-replay"]
    if [r["leg"] for r in baseline if r["outcome"] == "pass"] != ["delivery", "capture"]:
        raise ValueError("No measured baseline exchange")
    p = by_run[3]
    if (
        any(
            abs(baseline[0][a] - p[b]) > 1e-4
            for a, b in (("east_m", "dx_east_m"), ("north_m", "dy_north_m"))
        )
        or abs(baseline[0]["yaw_enu_deg"] + p["upright_deg"] - 90) > 1e-3
    ):
        raise ValueError("Replay pose differs from the selected landing")
    selected = (
        "preferred",
        "rtk-default",
        "whole-flight",
        "rtk-flight",
        "inset335",
        "unmeasured-tracks",
        "measured-tracks",
    )
    return dict(
        air=air,
        base=baseline,
        rates=[r for r in ground if r["trial"].startswith("rates/")],
        scenarios=[r for r in cases if r["series"] in selected],
        cpu=table("processor"),
        clocks=[
            r for r in table("schedule") if r["recorded"].endswith("-mid") and r["fps"] in (10, 15)
        ],
        limits=[*BONUS_LIMITS_S, MISSION_S],
        unload=UNLOAD_S,
        replay=(DIST / "apollo/exchange.html").exists(),
        mcap=(DIST / "apollo/exchange.mcap").exists(),
        followups=[
            dict(
                folder=folder,
                title=title,
                mcap=(DIST / folder / "exchange.mcap").is_file(),
                legs=[r for r in ground if r["trial"] == trial],
            )
            for folder, title, trial in (
                ("return", "Next landing · V2", "next/v2-7"),
                ("angled", "Dock rotated 33° · V3", "next/v3-22"),
            )
            if (DIST / folder / "exchange.html").is_file()
        ],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--collect", type=Path, metavar="FLIGHT_METRICS_JSON", help="Refresh CSVs from local runs"
    )
    args = parser.parse_args()
    if args.collect:
        DATA.mkdir(exist_ok=True)
        write("aircraft.csv", flights(args.collect))
        write("gazebo.csv", trials())
        write("processor.csv", processors())
        write("projections.csv", projections())
    packet = json.dumps(dashboard(), separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    html = (HERE / "mission.html").read_text(encoding="utf8")
    if html.count("__STUDY__") != 1:
        raise ValueError("Expected exactly one worksheet data block")
    DIST.mkdir(exist_ok=True)
    (DIST / "mission.html").write_text(html.replace("__STUDY__", packet), encoding="utf8")
    print(DIST / "mission.html")


if __name__ == "__main__":
    main()
