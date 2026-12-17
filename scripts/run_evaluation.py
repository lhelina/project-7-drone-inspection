#!/usr/bin/env python3
"""Evaluation: score a flight, run test campaigns, make plots (Member 1, M1.3/M1.4).

Three sub-commands (workspace sourced, run from the repository root):

  live      Watch one flight and score it. Start it next to a running
            simulation + controller. Ends on /mission_complete, on the time
            limit, or on Ctrl+C (partial results are still saved).
              python3 scripts/run_evaluation.py live --world inspection_world --label baseline

  campaign  Run every test scenario one after the other with a launch file,
            score each run, then make the plots.
              python3 scripts/run_evaluation.py campaign --launch launch/baseline.launch.py --label baseline
              python3 scripts/run_evaluation.py campaign --launch launch/inspection.launch.py --label full

  plot      Make the plots from results/logs and results/metrics.csv.
              python3 scripts/run_evaluation.py plot

Measured (the same rules for the baseline and the team's system):
  points captured   a tag counts once ALL of these hold for 1.5 s in a row
                    (sim time): its 36h11 id is detected in /camera/image_raw,
                    the tag centre is within +-40 px of the image centre on
                    both axes, base_link is within 0.25 m of the tag's
                    standoff point, and the clearance is at least 3.0 m
  tracking error    |position - /reference| while a reference is published
  minimum distance  smallest clearance from the structure surface, plus the
                    time spent closer than the 3.0 m safety distance
  flight time       take-off (0.3 m above spawn) to /mission_complete,
                    or to the last capture if the controller never sends it

Outputs:
  results/metrics.csv                     one row per run
  results/logs/<run_id>/trajectory.csv    20 Hz flight log
  results/logs/<run_id>/tags.csv          per-tag capture details
  results/logs/<run_id>/summary.json      the metrics row plus settings
  results/logs/<run_id>/captures/         the image that captured each tag
  results/plots/                          figures (plot sub-command)
  bags/<run_id>/                          rosbag2 (with --bag)
"""
import argparse
import csv
import datetime
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = os.path.join(ROOT, "results")
LOGS = os.path.join(RESULTS, "logs")
PLOTS = os.path.join(RESULTS, "plots")
METRICS = os.path.join(RESULTS, "metrics.csv")
BAGS = os.path.join(ROOT, "bags")

METRIC_FIELDS = [
    "run_id", "date", "scenario", "world", "wind", "controller",
    "tags_captured", "tags_total", "captured_ids", "missed_ids",
    "rms_tracking_error_m", "max_tracking_error_m",
    "min_clearance_m", "time_inside_safety_s", "safety_ok",
    "flight_time_s", "mission_complete", "end_reason", "success",
]
BAG_TOPICS = ["/clock", "/odom", "/imu", "/reference", "/mission_complete", "/tf",
              "/tf_static", "/x500/command/motor_speed", "/camera/camera_info",
              "/wind/force", "/wind/velocity", "/baseline/phase",
              "/inspection_status", "/tag_detections"]


def load_world_spec():
    from inspection_world import world_spec
    return world_spec


def scenario_of(cfg, world):
    for name, s in cfg.get("scenarios", {}).items():
        if s["world"] == world:
            return name
    return world


# =========================================================================
# AprilTag detection (pupil-apriltags if installed, otherwise OpenCV)
# =========================================================================
class TagDetector:
    def __init__(self):
        try:
            from pupil_apriltags import Detector
            self._pupil = Detector(families="tag36h11")
            self.backend = "pupil-apriltags"
        except ImportError:
            import cv2
            self._pupil = None
            self._cv2 = cv2
            d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            # Without AprilTag corner refinement OpenCV 4.6 rejects the
            # simulated tags (tested); with it they decode reliably.
            if hasattr(cv2.aruco, "ArucoDetector"):              # OpenCV >= 4.7
                params = cv2.aruco.DetectorParameters()
                params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
                det = cv2.aruco.ArucoDetector(d, params)
                self._detect = lambda g: det.detectMarkers(g)
            else:                                                # OpenCV 4.6
                params = cv2.aruco.DetectorParameters_create()
                params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
                self._detect = lambda g: cv2.aruco.detectMarkers(g, d, parameters=params)
            self.backend = "opencv-aruco"

    def detect(self, gray):
        """List of (tag_id, centre_u, centre_v) in pixels."""
        if self._pupil is not None:
            return [(int(d.tag_id), float(d.center[0]), float(d.center[1]))
                    for d in self._pupil.detect(gray)]
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return []
        return [(int(i), float(c[0][:, 0].mean()), float(c[0][:, 1].mean()))
                for c, i in zip(corners, ids.flatten())]


def image_to_rgb(msg):
    data = np.frombuffer(bytes(msg.data), np.uint8)
    if msg.encoding in ("rgb8", "bgr8"):
        img = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
            msg.height, msg.width, 3)
        return img if msg.encoding == "rgb8" else img[:, :, ::-1]
    if msg.encoding == "mono8":
        g = data.reshape(msg.height, msg.step)[:, :msg.width]
        return np.stack([g, g, g], axis=2)
    raise ValueError(f"unsupported image encoding {msg.encoding}")


# =========================================================================
# live: score one flight
# =========================================================================
def run_live(args):
    import cv2
    import rclpy
    from geometry_msgs.msg import PoseStamped, Vector3Stamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool

    ws = load_world_spec()
    from inspection_world.wind_disturbance import odom_velocity_world

    cfg = ws.load_config()
    world_name = ws.resolve_world(cfg, args.world)
    world = cfg["worlds"][world_name]
    wind = world["wind"] if args.wind == "auto" else args.wind == "true"
    rules = cfg["common"]
    points = ws.tag_points(cfg, world)
    spawn, _ = ws.spawn_pose(cfg)
    run_id = (datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
              + f"_{scenario_of(cfg, world_name)}_{args.label}")
    run_dir = os.path.join(LOGS, run_id)
    os.makedirs(os.path.join(run_dir, "captures"), exist_ok=True)

    detector = TagDetector()
    tags = {p["id"]: dict(p, captured=False, t_capture=None, streak_start=None,
                          best_streak=0.0, best_px=math.inf, best_dist=math.inf, seen=0)
            for p in points}

    s = dict(t=None, pos=None, vel=None, clear=math.inf, t_takeoff=None, t_done=None,
             ref=None, t_ref=-1.0, wind_force=(0.0, 0.0, 0.0), last_log=-1.0,
             min_clear=math.inf, unsafe=0.0, errors=[], rows=[], last_odom_wall=time.time())

    rclpy.init()
    node = Node("evaluator", parameter_overrides=[Parameter("use_sim_time", value=True)])
    log = node.get_logger()

    def on_odom(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        pos = np.array([p.x, p.y, p.z])
        o = msg.pose.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        dt = 0.0 if s["t"] is None else max(t - s["t"], 0.0)
        s.update(t=t, pos=pos, vel=odom_velocity_world(msg), last_odom_wall=time.time())
        s["clear"] = ws.clearance(world, pos)
        if s["t_takeoff"] is None:
            if pos[2] > spawn[2] + 0.3:
                s["t_takeoff"] = t
                log.info("take-off detected, scoring started")
            return
        if s["t_done"] is not None:
            return
        s["min_clear"] = min(s["min_clear"], s["clear"])
        if s["clear"] < rules["safety_distance"]:
            s["unsafe"] += dt
        err = math.nan
        if s["ref"] is not None and t - s["t_ref"] < 0.25:
            err = float(np.linalg.norm(pos - s["ref"]))
            s["errors"].append(err)
        if t - s["last_log"] >= 0.05:
            s["last_log"] = t
            ref = s["ref"] if s["ref"] is not None else (math.nan,) * 3
            s["rows"].append([round(t - s["t_takeoff"], 3), *np.round(pos, 3),
                              round(yaw, 3), *np.round(s["vel"], 3), *np.round(ref, 3),
                              round(err, 3), round(s["clear"], 3),
                              *np.round(s["wind_force"], 3)])

    def on_ref(msg):
        p = msg.pose.position
        s["ref"] = np.array([p.x, p.y, p.z])
        s["t_ref"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_wind(msg):
        s["wind_force"] = (msg.vector.x, msg.vector.y, msg.vector.z)

    def on_done(msg):
        if msg.data and s["t_takeoff"] is not None and s["t_done"] is None:
            s["t_done"] = s["t"]
            log.info("/mission_complete received")

    def on_image(msg):
        if s["t_takeoff"] is None or s["t_done"] is not None or s["pos"] is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rgb = image_to_rgb(msg)
        found = {i: (u, v) for i, u, v in
                 detector.detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))}
        cu, cv = msg.width / 2.0, msg.height / 2.0
        for tid, tag in tags.items():
            if tag["captured"]:
                continue
            dist = float(np.linalg.norm(s["pos"] - tag["standoff"]))
            px = math.inf
            if tid in found:
                tag["seen"] += 1
                du, dv = found[tid][0] - cu, found[tid][1] - cv
                px = max(abs(du), abs(dv))
                if dist <= rules["hold_tolerance"]:
                    tag["best_px"] = min(tag["best_px"], px)
            tag["best_dist"] = min(tag["best_dist"], dist)
            ok = (px <= rules["centre_tolerance_px"] and dist <= rules["hold_tolerance"]
                  and s["clear"] >= rules["safety_distance"])
            if not ok:
                tag["streak_start"] = None
                continue
            if tag["streak_start"] is None:
                tag["streak_start"] = t
            held = t - tag["streak_start"]
            tag["best_streak"] = max(tag["best_streak"], held)
            if held >= rules["hold_time"]:
                tag.update(captured=True, t_capture=t, capture_dist=dist, capture_px=px,
                           capture_clear=s["clear"])
                cv2.imwrite(os.path.join(run_dir, "captures", f"tag_{tid}.png"),
                            cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                n = sum(x["captured"] for x in tags.values())
                log.info(f"captured tag {tid}  ({n}/{len(tags)})  "
                         f"hold {dist:.2f} m, centre {px:.0f} px")

    node.create_subscription(Odometry, "/odom", on_odom, 50)
    node.create_subscription(PoseStamped, "/reference", on_ref, 10)
    node.create_subscription(Vector3Stamped, "/wind/force", on_wind, 10)
    node.create_subscription(Bool, "/mission_complete", on_done, 10)
    node.create_subscription(Image, "/camera/image_raw", on_image, qos_profile_sensor_data)

    bag = None
    if args.bag:
        topics = BAG_TOPICS + (["/camera/image_raw"] if args.bag_images else [])
        os.makedirs(BAGS, exist_ok=True)
        bag = subprocess.Popen(["ros2", "bag", "record", "-o", os.path.join(BAGS, run_id),
                                "--use-sim-time", *topics],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               start_new_session=True)
        log.info(f"recording bag to bags/{run_id}")

    log.info(f"scoring world '{world_name}' (wind {'on' if wind else 'off'}), "
             f"label '{args.label}', detector {detector.backend}; waiting for take-off")
    # Callbacks run in a background executor so no camera frame is starved by
    # the 100 Hz odometry; this loop only checks the end conditions.
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin_quietly():
        try:
            executor.spin()
        except Exception:       # Ctrl+C shut the ROS context down: nothing to report
            pass

    threading.Thread(target=spin_quietly, daemon=True).start()
    end_reason = "interrupted"
    next_report = 15.0
    try:
        while rclpy.ok():
            time.sleep(0.1)
            if s["t_takeoff"] is not None and s["t"] - s["t_takeoff"] >= next_report:
                n = sum(x["captured"] for x in tags.values())
                log.info(f"flying {next_report:4.0f} s   z = {s['pos'][2]:5.1f} m   "
                         f"clearance {s['clear']:4.1f} m   captured {n}/{len(tags)}")
                next_report += 15.0
            if s["t_done"] is not None:
                end_reason = "mission_complete"
                break
            if s["t_takeoff"] is not None and s["t"] - s["t_takeoff"] > args.timeout:
                end_reason = "timeout"
                log.warn(f"time limit of {args.timeout:.0f} s reached")
                break
            if s["t"] is not None and time.time() - s["last_odom_wall"] > 20.0:
                end_reason = "simulation stopped"
                log.warn("no /odom for 20 s, stopping")
                break
            if args.stop_when_captured and all(x["captured"] for x in tags.values()):
                end_reason = "all captured"
                break
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(timeout_sec=1.0)
        if bag is not None:
            os.killpg(bag.pid, signal.SIGINT)
            bag.wait(timeout=15)

    if s["t_takeoff"] is None:
        print("No take-off seen: nothing to score.")
        shutil.rmtree(run_dir, ignore_errors=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return 1

    captured = sorted(i for i, x in tags.items() if x["captured"])
    missed = sorted(i for i, x in tags.items() if not x["captured"])
    if s["t_done"] is not None:
        t_end = s["t_done"]
    elif captured:
        t_end = max(tags[i]["t_capture"] for i in captured)
    else:
        t_end = s["t"]
    err = np.array(s["errors"]) if s["errors"] else np.array([math.nan])
    safety_ok = s["min_clear"] >= rules["safety_distance"]
    row = {
        "run_id": run_id,
        "date": datetime.datetime.now().isoformat(timespec="seconds"),
        "scenario": scenario_of(cfg, world_name),
        "world": world_name,
        "wind": wind,
        "controller": args.label,
        "tags_captured": len(captured),
        "tags_total": len(tags),
        "captured_ids": " ".join(map(str, captured)),
        "missed_ids": " ".join(map(str, missed)),
        "rms_tracking_error_m": round(float(np.sqrt(np.nanmean(err ** 2))), 3),
        "max_tracking_error_m": round(float(np.nanmax(err)), 3),
        "min_clearance_m": round(s["min_clear"], 3),
        "time_inside_safety_s": round(s["unsafe"], 2),
        "safety_ok": safety_ok,
        "flight_time_s": round(t_end - s["t_takeoff"], 1),
        "mission_complete": s["t_done"] is not None,
        "end_reason": end_reason,
        "success": len(missed) == 0 and safety_ok,
    }

    with open(os.path.join(run_dir, "trajectory.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "yaw", "vx", "vy", "vz", "ref_x", "ref_y", "ref_z",
                    "tracking_error", "clearance", "wind_fx", "wind_fy", "wind_fz"])
        w.writerows(s["rows"])
    with open(os.path.join(run_dir, "tags.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "captured", "t_capture", "standoff_x", "standoff_y", "standoff_z",
                    "capture_hold_dist_m", "capture_centre_px", "frames_seen",
                    "best_hold_dist_m", "best_centre_px_within_hold", "longest_hold_s"])
        for tid, x in tags.items():
            w.writerow([tid, x["captured"],
                        "" if x["t_capture"] is None else round(x["t_capture"] - s["t_takeoff"], 2),
                        *np.round(x["standoff"], 3),
                        round(x.get("capture_dist", math.nan), 3),
                        round(x.get("capture_px", math.nan), 1), x["seen"],
                        round(x["best_dist"], 3), round(x["best_px"], 1),
                        round(x["best_streak"], 2)])
    with open(os.path.join(run_dir, "summary.json"), "w") as f:
        json.dump({"metrics": row, "rules": {k: rules[k] for k in (
            "safety_distance", "standoff_distance", "hold_tolerance",
            "centre_tolerance_px", "hold_time")}, "detector": detector.backend}, f, indent=2)
    # A flight stopped half-way with Ctrl+C is not a result: keep its logs
    # for debugging but leave it out of metrics.csv and the comparison plot.
    if end_reason != "interrupted" or args.keep_partial:
        new = not os.path.exists(METRICS) or os.path.getsize(METRICS) == 0
        with open(METRICS, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=METRIC_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)

    print("\n=========== RESULTS ===========")
    for k, v in row.items():
        print(f"{k:22s} {v}")
    print(f"logs: results/logs/{run_id}/")
    if end_reason == "interrupted" and not args.keep_partial:
        print("(stopped before the end: NOT added to results/metrics.csv)")
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


# =========================================================================
# campaign: every scenario in a row
# =========================================================================
def run_campaign(args):
    ws = load_world_spec()
    cfg = ws.load_config()
    scenarios = args.scenarios or list(cfg["scenarios"])
    launch = os.path.abspath(args.launch)
    print(f"Running {len(scenarios)} scenarios, about 3 minutes each. Progress is "
          "printed every 15 s of flight. Ctrl+C stops the campaign.", flush=True)
    try:
        for name in scenarios:
            run_scenario(name, args, cfg, ws, launch)
    except KeyboardInterrupt:
        print("\nCampaign stopped. Scenarios that finished are in results/metrics.csv.")
        return
    run_plot(argparse.Namespace(runs=None))


def run_scenario(name, args, cfg, ws, launch):
    """One scenario: start the launch file, score the flight, stop everything."""
    world = ws.resolve_world(cfg, name)
    wind = "true" if cfg["worlds"][world]["wind"] else "false"
    print(f"\n######## scenario '{name}': world {world}, wind {wind}, "
          f"controller '{args.label}' ########", flush=True)
    sim = subprocess.Popen(
        ["ros2", "launch", launch, f"world:={world}", f"wind:={wind}",
         f"gui:={str(args.gui).lower()}", "evaluate:=false"],
        start_new_session=True,
        stdout=None if args.verbose else subprocess.DEVNULL,
        stderr=None if args.verbose else subprocess.DEVNULL)
    try:
        cmd = [sys.executable, os.path.abspath(__file__), "live", "--world", world,
               "--wind", wind, "--label", args.label, "--timeout", str(args.timeout)]
        if args.bag:
            cmd.append("--bag")
        subprocess.run(cmd, check=False)
    finally:
        # a second Ctrl+C here must not leave Gazebo running
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            os.killpg(sim.pid, signal.SIGINT)
            try:
                sim.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGKILL)
            time.sleep(3)
        finally:
            signal.signal(signal.SIGINT, previous)


# =========================================================================
# plot: figures from the logs
# =========================================================================
INK, INK_2, GRID = "#191919", "#666666", "#e6e6e6"
SERIES = {"baseline": "#257de0", "full": "#f47230"}   # categorical slots 1 and 2
CAPTURED = "#00b894"                                  # categorical slot 3
STRUCTURE = "#c9c9c9"


def style_axes(ax, title):
    ax.set_title(title, loc="left", fontsize=11, color=INK)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(INK_2)
    ax.tick_params(colors=INK_2, labelsize=9)
    ax.xaxis.label.set_color(INK_2)
    ax.yaxis.label.set_color(INK_2)


def colour_for(label):
    return SERIES.get(label, SERIES["full"] if label != "baseline" else SERIES["baseline"])


def plot_run(run_dir, cfg, ws, plt):
    with open(os.path.join(run_dir, "summary.json")) as f:
        summary = json.load(f)
    m = summary["metrics"]
    world = cfg["worlds"][m["world"]]
    tr = np.genfromtxt(os.path.join(run_dir, "trajectory.csv"), delimiter=",", names=True)
    if tr.size < 2:
        return None
    tags = list(csv.DictReader(open(os.path.join(run_dir, "tags.csv"))))
    points = {p["id"]: p for p in ws.tag_points(cfg, world)}
    safety = summary["rules"]["safety_distance"]
    c = colour_for(m["controller"])

    fig, axs = plt.subplots(2, 2, figsize=(12, 9), constrained_layout=True)
    fig.suptitle(f"{m['scenario']} ({m['world']}, wind {'on' if m['wind'] in (True, 'True') else 'off'})"
                 f" - {m['controller']}:  {m['tags_captured']}/{m['tags_total']} tags, "
                 f"min clearance {m['min_clearance_m']} m, flight {m['flight_time_s']} s",
                 x=0.01, ha="left", fontsize=12, color=INK)

    ax = axs[0, 0]
    fx, fy = ws.footprint(world)
    ax.fill(fx, fy, color=STRUCTURE, zorder=1)
    sx, sy = ws.safety_outline(world, safety)
    ax.plot(sx, sy, color=INK_2, linestyle="--", linewidth=1)
    ax.annotate(f"{safety:.0f} m safety distance", (sx[len(sx) // 8], sy[len(sy) // 8]),
                xytext=(6, 6), textcoords="offset points", fontsize=8, color=INK_2)
    ax.plot(tr["ref_x"], tr["ref_y"], color=INK_2, linewidth=1, linestyle=":", label="reference")
    ax.plot(tr["x"], tr["y"], color=c, linewidth=2, label="flown path")
    for t in tags:
        p = points[int(t["id"])]["standoff"]
        got = t["captured"] == "True"
        ax.plot(p[0], p[1], "o", markersize=9, markeredgewidth=2,
                markeredgecolor=CAPTURED if got else INK_2,
                markerfacecolor=CAPTURED if got else "white", zorder=5)
        ax.annotate(f"tag {t['id']}", (p[0], p[1]), xytext=(7, -12),
                    textcoords="offset points", fontsize=8, color=INK)
    ax.plot([], [], "o", color=CAPTURED, label="standoff, captured")
    ax.plot([], [], "o", markerfacecolor="white", markeredgecolor=INK_2, label="standoff, missed")
    ax.set_aspect("equal")
    ax.set_xlabel("x east [m]")
    ax.set_ylabel("y north [m]")
    ax.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.12),
              ncol=4)
    style_axes(ax, "Top view")

    ax = axs[0, 1]
    ax.plot(tr["t"], tr["ref_z"], color=INK_2, linewidth=1, linestyle=":", label="reference")
    ax.plot(tr["t"], tr["z"], color=c, linewidth=2, label="altitude")
    for t in tags:
        if t["t_capture"]:
            ax.axvline(float(t["t_capture"]), color=CAPTURED, linewidth=1)
    ax.plot([], [], color=CAPTURED, linewidth=1, label="capture")
    ax.set_xlabel("time since take-off [s]")
    ax.set_ylabel("z [m]")
    ax.legend(fontsize=8, frameon=False)
    style_axes(ax, "Altitude")

    ax = axs[1, 0]
    ax.plot(tr["t"], tr["clearance"], color=c, linewidth=2)
    ax.axhline(safety, color=INK_2, linestyle="--", linewidth=1)
    ax.annotate(f"{safety:.0f} m safety distance", (tr["t"][0], safety), xytext=(2, 4),
                textcoords="offset points", fontsize=8, color=INK_2)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("time since take-off [s]")
    ax.set_ylabel("clearance [m]")
    style_axes(ax, f"Distance to the structure (min {m['min_clearance_m']} m)")

    ax = axs[1, 1]
    ax.plot(tr["t"], tr["tracking_error"], color=c, linewidth=2)
    ax.axhline(0.25, color=INK_2, linestyle="--", linewidth=1)
    ax.annotate("0.25 m hold tolerance", (tr["t"][0], 0.25), xytext=(2, 4),
                textcoords="offset points", fontsize=8, color=INK_2)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("time since take-off [s]")
    ax.set_ylabel("|position - reference| [m]")
    style_axes(ax, f"Tracking error (RMS {m['rms_tracking_error_m']} m)")

    out = os.path.join(PLOTS, f"{os.path.basename(run_dir)}.png")
    fig.savefig(out, dpi=110, facecolor="white")
    plt.close(fig)
    return out


def plot_comparison(plt):
    rows = list(csv.DictReader(open(METRICS)))
    latest = {}
    for r in rows:                                  # last complete run wins
        if r.get("end_reason") != "interrupted":
            latest[(r["scenario"], r["controller"])] = r
    scenarios = list(dict.fromkeys(k[0] for k in latest))
    controllers = sorted({k[1] for k in latest}, key=lambda c: (c != "baseline", c))
    panels = [("tags_captured", "Tags captured", None),
              ("rms_tracking_error_m", "RMS tracking error [m]", None),
              ("min_clearance_m", "Minimum clearance [m], dashed = 3 m safety", 3.0),
              ("flight_time_s", "Flight time [s]", None)]
    fig, axs = plt.subplots(1, 4, figsize=(16, 4.2), constrained_layout=True)
    width = 0.8 / max(len(controllers), 1)
    x = np.arange(len(scenarios))
    for ax, (key, title, limit) in zip(axs, panels):
        for k, ctrl in enumerate(controllers):
            vals = [float(latest[(s, ctrl)][key]) if (s, ctrl) in latest else np.nan
                    for s in scenarios]
            bars = ax.bar(x + (k - (len(controllers) - 1) / 2) * width, vals, width * 0.92,
                          color=colour_for(ctrl), label=ctrl)
            ax.bar_label(bars, fmt="%.3g", fontsize=8, color=INK, padding=2)
        if limit is not None:
            ax.axhline(limit, color=INK_2, linestyle="--", linewidth=1)
            ax.set_ylim(0, limit * 1.15)
        if key == "tags_captured":
            total = max(int(r["tags_total"]) for r in latest.values())
            ax.set_ylim(0, total + 2.0)          # headroom for the legend
        ax.set_xticks(x, scenarios)
        style_axes(ax, title)
    axs[0].legend(fontsize=9, frameon=False, loc="upper center", ncol=len(controllers))
    out = os.path.join(PLOTS, "comparison.png")
    fig.savefig(out, dpi=110, facecolor="white")
    plt.close(fig)
    return out


def run_plot(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ws = load_world_spec()
    cfg = ws.load_config()
    os.makedirs(PLOTS, exist_ok=True)
    runs = args.runs or sorted(d for d in os.listdir(LOGS)
                               if os.path.isfile(os.path.join(LOGS, d, "summary.json")))
    for r in runs:
        out = plot_run(os.path.join(LOGS, r), cfg, ws, plt)
        if out:
            print("wrote", os.path.relpath(out, ROOT))
    if os.path.exists(METRICS) and os.path.getsize(METRICS) > 0:
        print("wrote", os.path.relpath(plot_comparison(plt), ROOT))


def main():
    ap = argparse.ArgumentParser(description="Score flights, run campaigns, make plots.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("live", help="score one flight")
    p.add_argument("--world", default="inspection_world", help="world or scenario name")
    p.add_argument("--wind", default="auto", choices=["auto", "true", "false"],
                   help="only recorded in the results (the simulation sets the wind)")
    p.add_argument("--label", default="baseline", help="controller name, e.g. baseline or full")
    p.add_argument("--timeout", type=float, default=600.0, help="sim seconds after take-off")
    p.add_argument("--stop-when-captured", action="store_true",
                   help="end as soon as every tag is captured")
    p.add_argument("--bag", action="store_true", help="record a rosbag2 in bags/")
    p.add_argument("--bag-images", action="store_true", help="also record camera images")
    p.add_argument("--keep-partial", action="store_true",
                   help="also add a run stopped with Ctrl+C to metrics.csv")

    p = sub.add_parser("campaign", help="run all scenarios with a launch file")
    p.add_argument("--launch", default=os.path.join(ROOT, "launch", "baseline.launch.py"))
    p.add_argument("--label", default="baseline")
    p.add_argument("--scenarios", nargs="*", help="default: all (dev wind pier moved)")
    p.add_argument("--timeout", type=float, default=600.0)
    p.add_argument("--gui", action="store_true")
    p.add_argument("--bag", action="store_true")
    p.add_argument("--verbose", action="store_true", help="show the launch output")

    p = sub.add_parser("plot", help="figures from results/logs and results/metrics.csv")
    p.add_argument("--runs", nargs="*", help="run ids (default: all)")

    args = ap.parse_args()
    os.makedirs(LOGS, exist_ok=True)
    if args.cmd == "live":
        sys.exit(run_live(args))
    if args.cmd == "campaign":
        run_campaign(args)
    else:
        run_plot(args)


if __name__ == "__main__":
    main()
