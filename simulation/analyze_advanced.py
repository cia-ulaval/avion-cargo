"""Measure the Paradise Advanced delivery from a Gazebo integration-test trace."""

import argparse
import csv
import gzip
import json
import math
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

SIMULATION = Path(__file__).resolve().parent
RUNWAY_WIDTH_M = 15
RUNWAY_END_M = 195
TURN_BOUNDARY_M = 121.92
DLZ_HALF_WIDTH_M = 8 * 0.3048 / 2
# Allow for contact-solver clearance and pose sampling around touchdown.
CONTACT_CLEARANCE_M = 0.025


def wheel_geometry():
    model = ET.parse(SIMULATION / "models/vtol/model.sdf").getroot().find("model")
    steer_frame = np.fromstring(model.findtext("link[@name='steer_frame']/pose"), sep=" ")[:3]
    for end in ("front", "back"):
        for side in ("left", "right"):
            link = model.find(f"link[@name='{end}_{side}_wheel']")
            offset = np.fromstring(link.findtext("pose"), sep=" ")[:3]
            if end == "front":
                offset += steer_frame
            radius = float(link.findtext("collision/geometry/cylinder/radius"))
            yield offset, radius


def first_sustained(t, condition, after, seconds=0):
    start = None
    for i in range(after, len(t)):
        if not condition[i]:
            start = None
            continue
        if start is None:
            start = i
        if t[i] - t[start] >= seconds:
            return start
    raise ValueError("Required mission event missing from trace")


def analyze(trace_path):
    contents = trace_path.read_bytes()
    if trace_path.suffix == ".gz":
        contents = gzip.decompress(contents)
    data = json.loads(contents)
    samples = {}
    for row in data["trace"]:
        pose, telemetry = row["pose"], row["telemetry"]
        if pose and "GLOBAL_POSITION_INT" in telemetry and "HEARTBEAT" in telemetry:
            time_s = pose.get("sim_time_s", telemetry["GLOBAL_POSITION_INT"]["time_boot_ms"] / 1000)
            samples[time_s] = row
    t = np.array(sorted(samples))
    if len(t) < 10:
        raise ValueError("Too few Gazebo poses")
    rows = [samples[time_s] for time_s in t] "pitch", "yaw")}

    def mav(message, field, missing=-1):
    pose = {field: np.array([row["pose"][field] for row in rows]) for field in ("x", "y", "z", "roll",
        return np.array([row["telemetry"].get(message, {}).get(field, missing) for row in rows])

    world = ET.parse(SIMULATION / "worlds/paradise_vtol_payload_faruco.sdf").getroot().find("world")
    start_pose = world.findtext("include[name='vtol']/pose").split()
    runway_yaw = float(start_pose[-1])
    east, north, height = (pose[axis] for axis in ("x", "y", "z"))
    along = east * math.cos(runway_yaw) + north * math.sin(runway_yaw)
    across = -east * math.sin(runway_yaw) + north * math.cos(runway_yaw)
    dlz_east, dlz_north = map(float, world.findtext("include[name='faruco_dlz']/pose").split()[:2])

    # Estimate support height and lateral clearance using the simulated tyres.
    yaw = pose["yaw"] - runway_yaw
    roll, pitch = pose["roll"], pose["pitch"]
    sin_r, cos_r = np.sin(roll), np.cos(roll)
    sin_p, cos_p = np.sin(pitch), np.cos(pitch)
    sin_y, cos_y = np.sin(yaw), np.cos(yaw)
    gear_along, gear_across, gear_bottom = [], [], []
    for (wx, wy, wz), radius in wheel_geometry():
        body_x = cos_p * wx + sin_p * (sin_r * wy + cos_r * wz)
        body_y = cos_r * wy - sin_r * wz
        gear_along.append(along + cos_y * body_x - sin_y * body_y)
        gear_across.append(across + sin_y * body_x + cos_y * body_y)
        gear_bottom.append(height - sin_p * wx + cos_p * (sin_r * wy + cos_r * wz) - radius)
    gear_along, gear_across = np.array(gear_along), np.array(gear_across)
    grounded = np.min(gear_bottom, axis=0) <= CONTACT_CLEARANCE_M

    # Centered velocity over 0.5 s, from ground truth and without GPS jitter.
    def velocity(coordinate):
        return (np.interp(t + 0.25, t, coordinate) - np.interp(t - 0.25, t, coordinate)) / 0.5

    v_along, v_across, v_up = map(velocity, (along, across, height))
    speed = np.hypot(v_along, v_across)
    dlz_error = np.hypot(east - dlz_east, north - dlz_north)
    mode = mav("HEARTBEAT", "custom_mode")
    armed = mav("HEARTBEAT", "base_mode", missing=0) & 128 != 0
    seq = mav("MISSION_CURRENT", "seq")
    vtol_state = mav("EXTENDED_SYS_STATE", "vtol_state")
    start = first_sustained(t, (mode == 10) & armed & grounded & (v_along >= 0.2), 0, 0.35)
    lift = first_sustained(t, ~grounded, start, 0.4)
    boundary = first_sustained(t, along >= TURN_BOUNDARY_M, lift)
    loiter = first_sustained(t, seq == 15, boundary)
    qloiter = first_sustained(t, mode == 19, loiter)
    qland = first_sustained(t, mode == 20, qloiter)
    center_turn = first_sustained(t, (speed > 8) & (np.abs(np.arctan2(v_across, v_along)) > math.radians(6)), lift, 0.6)
    dlz_touch = first_sustained(t, grounded & (dlz_error < 2), qland, 0.3)
    dlz_stop = first_sustained(t, grounded & (speed < 0.15), dlz_touch, 0.8)
    depart = first_sustained(t, ~grounded & (dlz_error < 3), dlz_stop, 0.5)
    fixed_wing = first_sustained(t, (vtol_state == 4) & (seq > 16), depart, 0.5)
    touchdown = first_sustained(t, grounded, fixed_wing, 0.15)
    finish = first_sustained(t, grounded & (speed < 0.15), touchdown, 3)
    disarmed = np.flatnonzero(~armed[finish:])
    final_waypoint = first_sustained(t, seq == max(seq), fixed_wing)

    # The 2025 SAE drawing shows entry over the north runway edge extended
    # westward from the orange line. Match the eastbound practice layout.
    north_edge = RUNWAY_WIDTH_M / 2
    southbound_crossings = np.flatnonzero((across[:-1] > north_edge) & (across[1:] <= north_edge) & (along[1:] < 0)) + 1
    crossings = southbound_crossings[(southbound_crossings >= fixed_wing) & (southbound_crossings < touchdown)]
    if not len(crossings):
        raise ValueError("No north-to-south RTB entry over the practice boundary")
    rtb_entry = crossings[-1]
    orange = first_sustained(t, along >= 0, rtb_entry)

    def event(name):
        stamp = next((item["sim_time_s"] for item in data.get("events", []) if item["name"] == name), None)
        return None if stamp is None else stamp - t[start]

    horizontal = np.r_[0, np.cumsum(np.hypot(np.diff(east), np.diff(north)))]
    distance_3d = np.r_[0, np.cumsum(np.sqrt(np.diff(east) ** 2 + np.diff(north) ** 2 + np.diff(height) ** 2))]
    sections = []

    def add_section(label, first, last):
        sections.append(
            dict(
                section=label,
                debut_s=float(t[first] - t[start]),
                fin_s=float(t[last] - t[start]),
                duree_s=float(t[last] - t[first]),
                horizontal_m=float(horizontal[last] - horizontal[first]),
                distance_3d_m=float(distance_3d[last] - distance_3d[first]),
            )
        )

    for label, first, last in (
        ("Roulage avant envol", start, lift),
        ("Envol → 400 pi", lift, boundary),
        ("400 pi → approche DLZ", boundary, loiter),
        ("Transition et approche DLZ", loiter, qloiter),
        ("Centrage QLOITER", qloiter, qland),
        ("Descente QLAND", qland, dlz_touch),
        ("Contact → arrêt DLZ", dlz_touch, dlz_stop),
        ("Arrêt DLZ → redécollage", dlz_stop, depart),
        ("Redécollage VTOL → vol avion", depart, fixed_wing),
        ("Retour avion → entrée RTB", fixed_wing, rtb_entry),
        ("Entrée RTB → toucher piste", rtb_entry, touchdown),
        ("Roulage → arrêt sur piste", touchdown, finish),
    ):
        add_section(label, first, last)

    request, confirmation = event("Payload deposit requested"), event("Payload deposit acknowledged")
    takeoff_roll = slice(start, lift + 1)
    final_roll = slice(touchdown, finish + 1)
    rtb = slice(rtb_entry, finish + 1)
    conventional = np.zeros(len(t), dtype=bool)
    conventional[takeoff_roll] = conventional[rtb] = True
    takeoff_angles, rtb_angles = [], []
    for side, channel in (("left", 6), ("right", 5)):
        tilted = np.array([row["joints"].get(f"{side}_tilt_joint", {}).get("position", np.nan) for row in rows])
        # Both tilt joints use the negative body-Y axis; apply body pitch and roll.
        angle = np.arcsin(np.clip(np.sin(tilted) * cos_r * cos_p - np.cos(tilted) * sin_p, -1, 1))
        powered = (mav("SERVO_OUTPUT_RAW", f"servo{channel}_raw") > 1000) & np.isfinite(angle)
        for interval, values in ((takeoff_roll, takeoff_angles), (rtb, rtb_angles)):
            samples = np.abs(angle[interval][powered[interval]])
            if len(samples):
                values.append(float(np.degrees(np.max(samples))))

    # Preserve the plane coordinates so the measured flight can be inspected.
    path = np.column_stack(
        (
            t[start : finish + 1] - t[start],
            along[start : finish + 1],
            across[start : finish + 1],
            height[start : finish + 1],
        )
    )
    runway_margin = RUNWAY_WIDTH_M / 2 - np.max(np.abs(gear_across[:, final_roll]))
    outbound_margin = RUNWAY_WIDTH_M / 2 - np.max(np.abs(gear_across[:, takeoff_roll]))
    ground_yaw_error = np.degrees(np.abs((yaw[final_roll] + np.pi) % (2 * np.pi) - np.pi))
    contact_groundspeed = float(speed[touchdown])
    wheel_east = gear_along[:, dlz_stop] * math.cos(runway_yaw) - gear_across[:, dlz_stop] * math.sin(runway_yaw)
    wheel_north = gear_along[:, dlz_stop] * math.sin(runway_yaw) + gear_across[:, dlz_stop] * math.cos(runway_yaw)
    dlz_wheel_margin = DLZ_HALF_WIDTH_M - max(
        np.max(np.abs(wheel_east - dlz_east)), np.max(np.abs(wheel_north - dlz_north))
    )
    metrics = dict(
        temps_s=float(t[finish] - t[start]),
        distance_horizontale_m=float(horizontal[finish] - horizontal[start]),
        distance_3d_m=float(distance_3d[finish] - distance_3d[start]),
        envol_station_m=float(along[lift]),
        virage_station_m=float(along[center_turn]),
        passage_400pi_en_vol=bool(not grounded[boundary]),
        pente_400pi_deg=float(math.degrees(math.atan2(v_up[boundary], speed[boundary]))),
        marge_roulage_aller_m=float(outbound_margin),
        roulage_aller_dans_piste=bool(
            outbound_margin > 0
            and np.min(gear_along[:, takeoff_roll]) > -20
            and np.max(gear_along[:, takeoff_roll]) < RUNWAY_END_M
        ),
        cap_roulage_retour_ecart_max_deg=float(max(ground_yaw_error)),
        poussée_décollage_max_deg=max(takeoff_angles, default=None),
        poussée_rtb_max_deg=max(rtb_angles, default=None),
        moteur_vertical_pwm_max=int(max(mav("SERVO_OUTPUT_RAW", "servo8_raw")[conventional])),
        dlz_ecart_centre_m=float(dlz_error[dlz_stop]),
        dlz_marge_roues_m=float(dlz_wheel_margin),
        dlz_posé_vitesse_verticale_m_s=float(abs(v_up[dlz_touch])),
        cap_dlz_deg=float((90 - math.degrees(pose["yaw"][dlz_stop])) % 360),
        retours_qloiter=int(np.sum((mode[qland:dlz_touch] == 20) & (mode[qland + 1 : dlz_touch + 1] == 19))),
        demande_dépôt_s=request,
        confirmation_dépôt_s=confirmation,
        délai_dépôt_s=confirmation - request if confirmation is not None and request is not None else None,
        arrêt_dlz_à_confirmation_s=confirmation - (t[dlz_stop] - t[start]) if confirmation is not None else None,
        décollage_vtol_s=float(t[depart] - t[start]),
        entrée_rtb_station_m=float(along[rtb_entry]),
        entrée_rtb_déjà_en_mode_avion=bool(vtol_state[rtb_entry] == 4),
        entrée_rtb_pente_deg=float(math.degrees(math.atan2(v_up[rtb_entry], speed[rtb_entry]))),
        nav_land_s=float(t[final_waypoint] - t[start]),
        orange_passé_en_vol=bool(orange < touchdown and not grounded[orange]),
        toucher_piste_station_m=float(along[touchdown]),
        toucher_piste_vitesse_sol_m_s=contact_groundspeed,
        toucher_piste_cap_ecart_deg=float(ground_yaw_error[0]),
        arrêt_piste_station_m=float(along[finish]),
        roulage_retour_marge_m=float(runway_margin),
        roulage_retour_dans_piste=bool(
            runway_margin > 0
            and np.min(gear_along[:, final_roll]) > 0
            and np.max(gear_along[:, final_roll]) < RUNWAY_END_M
        ),
        arrêt_à_désarmement_s=float(t[finish + disarmed[0]] - t[finish]) if len(disarmed) else None,
        perte_poussée_vtol=any("Potential VTOL Thrust Loss" in line for line in data["messages"]),
        vol_max_4_min=bool(t[finish] - t[start] < 240),
    )
    return sections, metrics, path


def plot_results(results, destination):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, (times, map_view) = plt.subplots(1, 2, figsize=(14, 6), layout="constrained")
    groups = (
        ("Décollage → 400 pi", 0, 2, "#2563eb"),
        ("400 pi → approche DLZ", 2, 3, "#65a30d"),
        ("Approche, centrage et posé", 3, 7, "#0e7490"),
        ("Arrêt DLZ et dépôt", 7, 8, "#d97706"),
        ("Redécollage et retour en vol", 8, 10, "#9333ea"),
        ("RTB et roulage", 10, 12, "#64748b"),
    )
    for row, (label, (sections, metrics, path)) in enumerate(results.items()):
        offset = 0
        for group, first, last, color in groups:
            duration = sum(section["duree_s"] for section in sections[first:last])
            times.barh(row, duration, left=offset, color=color, label=group if row == 0 else None)
            offset += duration
        times.text(offset + 2, row, f"{metrics['temps_s']:.1f} s", va="center", fontsize=9)
        map_view.plot(path[:, 1], path[:, 2], lw=1.5, label=label)
    for limit in (120, 180, 240):
        times.axvline(limit, color="#475569", ls="--", alpha=0.65, lw=0.9)
    times.set_xlim(0, max(240, *(metrics["temps_s"] for _, metrics, _ in results.values())) + 30)
    times.set_yticks(range(len(results)), list(results))
    times.invert_yaxis()
    times.set(xlabel="Temps simulé (s)", title="Du premier roulage à l’arrêt sur piste")
    times.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=2, frameon=False, fontsize=8)
    map_view.add_patch(
        Rectangle((-20, -RUNWAY_WIDTH_M / 2), RUNWAY_END_M + 20, RUNWAY_WIDTH_M, color="#94a3b8", zorder=-1)
    )
    map_view.axvline(TURN_BOUNDARY_M, color="#ba363a", ls=":", lw=1)
    map_view.plot((0, 0), (-RUNWAY_WIDTH_M / 2, RUNWAY_WIDTH_M / 2), color="#d97706", lw=1.4)
    map_view.set(
        xlabel="Station piste (m, positif vers l’est)",
        ylabel="Écart latéral (m)",
        title="Trajectoires mesurées dans Gazebo",
    )
    map_view.set_aspect("equal", adjustable="datalim")
    map_view.grid(alpha=0.2)
    map_view.legend(fontsize=8)
    fig.savefig(destination, dpi=170)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", metavar="NOM=TRACE", nargs="+")
    parser.add_argument("--output", type=Path, required=True, help="Répertoire de sortie")
    parser.add_argument("--skip-incomplete", action="store_true", help="Continuer avec les traces complètes")
    arguments = parser.parse_args()
    output = arguments.output
    output.mkdir(parents=True, exist_ok=True)
    results = {}
    for argument in arguments.traces:
        if "=" not in argument:
            parser.error("Utiliser NOM=TRACE pour identifier un vol")
        name, trace = argument.split("=", 1)
        try:
            results[name] = analyze(Path(trace))
        except ValueError as error:
            if not arguments.skip_incomplete:
                parser.error(f"{name}: {error}")
            print(f"Trace incomplète pour {name} ({error})", file=sys.stderr)
    if not results:
        return
    with (output / "sections.csv").open("w", newline="") as csv_file:
        fieldnames = ["mission", *next(iter(results.values()))[0][0]]
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for name, (sections, _, _) in results.items():
            writer.writerows(dict(mission=name, **section) for section in sections)
    summaries = {name: metrics for name, (_, metrics, _) in results.items()}
    (output / "mesures.json").write_text(json.dumps(summaries, ensure_ascii=False, indent=2) + "\n")
    for i, (name, (_, _, path)) in enumerate(results.items(), start=1):
        np.savetxt(
            output / f"trajectoire_{i}.csv",
            path,
            fmt="%.3f",
            delimiter=",",
            header=f"t_s,station_m,lateral_m,z_m\n{name}",
        )
    plot_results(results, output / "comparatif.png")


if __name__ == "__main__":
    main()
