#!/usr/bin/env python3
"""Offline planar Husky calibration for Gazebo Fortress and MuJoCo.

No ROS node, motion commands, TF broadcasts or edits to an existing file.
Examples (see also --help):
  python3 husky_calibrate.py demo
  python3 husky_calibrate.py gazebo gz_train --check gz_heldout --out fit_gz
  python3 husky_calibrate.py mujoco mj_train --check mj_heldout --out fit_mj

Bag inputs need ROS 2 Humble, rosbag2_py, message packages and a storage plugin.
CSV input needs NumPy only. Use seconds, radians and meters. CSV header:
t_s,left_rad,right_rad,x_m,y_m,yaw_rad
Angles are cumulative controller-side means. Pose is base_forward_link in a
fixed frame at matching times. Each input must belong to one configuration.
Use independent reference poses. Do not equate wheel-based localization to truth.
"""
import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

BASE = "base_forward_link"
LEFT = ("front_right_wheel_joint", "rear_right_wheel_joint")
RIGHT = ("front_left_wheel_joint", "rear_left_wheel_joint")
KEYS = ("left_wheel_radius_multiplier", "right_wheel_radius_multiplier",
        "wheel_separation_multiplier")
CSV_KEYS = ("t_s", "left_rad", "right_rad", "x_m", "y_m", "yaw_rad")
ODOM = "nav_msgs/msg/Odometry"
DYNAMIC = "control_msgs/msg/DynamicJointState"
JOINT = "sensor_msgs/msg/JointState"
TYPES = {"dynamic": DYNAMIC, "joint": JOINT, "odom": ODOM}
POSES = (ODOM, "geometry_msgs/msg/PoseStamped",
         "geometry_msgs/msg/PoseWithCovarianceStamped", "geometry_msgs/msg/TransformStamped")
KINDS = ("forward", "reverse", "ccw", "cw", "arc_ccw", "arc_cw")
# Per window: start and end seconds, wheel radians, SE(2) log x/y and yaw,
# relative variation in the two half-window wheel rates.
T0, T1, L, R, X, Y, A, VAR = range(8)


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def read_config(args):
    """Use the precise controller convention. Never silently guess old gains for odom inversion."""
    if args.config is None:
        require(args.source != "odom", "--source odom needs --config with the values used to RECORD the bag.")
        require(not args.write_yaml, "Supply the full original controller YAML with --config for --write-yaml.")
        return np.array([.1651, .1651, .555]), np.ones(3), LEFT + RIGHT, None
    import yaml
    raw = args.config.read_text(encoding="utf-8")
    doc = yaml.safe_load(raw)
    nodes = [v for k, v in doc.items() if k.split("/")[-1] == "platform_velocity_controller"]
    require(len(nodes) == 1, "Expected one platform_velocity_controller block in the original full YAML.")
    p = nodes[0]["ros__parameters"]
    require(p.get("base_frame_id") == BASE and not p.get("open_loop", False),
            "Need base_forward_link and closed-loop wheel feedback.")
    left, right = tuple(p["left_wheel_names"]), tuple(p["right_wheel_names"])
    require(len(left) == len(right) == 2 and len(set(left + right)) == 4,
            "Expected two distinct wheels per controller side.")
    r, b = float(p["wheel_radius"]), float(p["wheel_separation"])
    old = np.array([float(p[k]) for k in KEYS])
    require(all(math.isfinite(z) and z > 0 for z in [r, b, *old]), "Non-positive or invalid geometry.")
    if args.write_yaml:
        require(any(k.split("/")[-1] == "controller_manager" for k in doc),
                "Use the full controller file, not a parameter dump, to produce a launchable copy.")
        require(p.get("use_sim_time") is True,
                "A simulator controller YAML must enable use_sim_time.")
    return np.array([r, r, b]), old, left + right, raw


def candidate_text(raw, multipliers):
    """Replace three scalar values only. Verify the parsed result preserves every other setting."""
    import yaml
    expected = yaml.safe_load(raw)
    params = next(v for k, v in expected.items() if k.split("/")[-1] == "platform_velocity_controller")
    for key, value in zip(KEYS, multipliers):
        token = f"{value:.10f}"
        pattern = rf"^([ \t]*{key}:[ \t]*)[^#\s]+([ \t]*(?:#.*)?)$"
        raw, n = re.subn(pattern, lambda m: m[1]+token+m[2], raw, flags=re.MULTILINE)
        require(n == 1, f"Could not uniquely replace {key} in the supplied YAML.")
        params["ros__parameters"][key] = float(token)
    require(expected == yaml.safe_load(raw), "YAML verification failed.")
    return raw


def wheel_pair(msg, names, dynamic=True):
    if dynamic:
        pos = {}
        for name, iface in zip(msg.joint_names, msg.interface_values):
            if name in names:
                pos[name] = dict(zip(iface.interface_names, iface.values)).get("position", np.nan)
    else:
        pos = dict(zip(msg.name, msg.position))
    if not all(name in pos for name in names):
        return None  # some launch profiles also publish arm-only messages
    q = [float(pos[n]) for n in names]
    if not all(map(math.isfinite, q)):
        return None
    return ((q[0]+q[1])/2, (q[2]+q[3])/2)


def pose_row(msg, typ, args, is_ref):
    """Planar T_WB = T_WS inv(T_BS) for a known, level sensor transform."""
    parent = msg.header.frame_id.strip("/")
    child = getattr(msg, "child_frame_id", "").strip("/")
    if not child and typ in POSES[1:3] and is_ref:
        child = (args.ref_child or "").strip("/")
    expected = (args.ref_child or BASE).strip("/") if is_ref else BASE
    require(parent and child and child == expected and parent != child,
            f"Bad pose frames {parent!r} -> {child!r}, expected child {expected!r}. "
            "PoseStamped/PoseWithCovarianceStamped need --ref-child. Check the extrinsic.")
    if typ == POSES[3]:
        p, q = msg.transform.translation, msg.transform.rotation
    else:
        pose = msg.pose if typ == POSES[1] else msg.pose.pose
        p, q = pose.position, pose.orientation
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    require(.95 < norm < 1.05, "Invalid reference or wheel pose quaternion.")
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), norm*norm - 2*(q.y*q.y + q.z*q.z))
    x, y = float(p.x), float(p.y)
    if is_ref and args.base_to_ref is not None:
        dx, dy, da = args.base_to_ref
        yaw -= da
        x -= math.cos(yaw)*dx - math.sin(yaw)*dy
        y -= math.sin(yaw)*dx + math.cos(yaw)*dy
    return (parent, child), (x, y, yaw)


def clean(a, label):
    a = np.asarray(a, float)
    require(len(a) >= 3, f"Too few {label} samples. Inspect topic, messages and four wheel positions.")
    require(np.isfinite(a).all(), f"Nonfinite {label} values.")
    dt = np.diff(a[:, 0])
    require(np.all(dt >= 0), f"{label} time ran backwards. Split at resets or reorder stamps first.")
    same = dt == 0
    if np.any(same):
        require(np.all(np.abs(np.diff(a[:, 1:], axis=0)[same]) < 1.e-7),
                f"Inconsistent {label} samples at one stamp. Check publishers or resets.")
        a = a[np.r_[True, ~same]]
    require(len(a) >= 3, f"Too few distinct {label} stamps.")
    return a


def logstep(x, y, yaw):
    """Body-frame log(T_i^-1 T_j), evaluated stably near zero yaw."""
    theta = np.diff(yaw)
    mid = yaw[:-1] + theta/2
    dx, dy = np.diff(x), np.diff(y)
    scale = np.sinc(theta/(2*np.pi))  # sin(theta/2)/(theta/2)
    return ((np.cos(mid)*dx + np.sin(mid)*dy)/scale,
            (-np.sin(mid)*dx + np.cos(mid)*dy)/scale, theta)


def undo_odom(odom, old_geom):
    """Approximate equivalent wheel rotations from many short wheel-pose intervals."""
    rl, rr, b = old_geom
    x, y, a = logstep(odom[:, 1], odom[:, 2], np.unwrap(odom[:, 3]))
    require(np.max(np.abs(a)) < 1.5, "Large wheel-odom yaw jump, split the recording.")
    require(np.max(np.abs(y)) < .015, "Unexpected wheel-odom lateral step. Check resets and source.")
    return np.column_stack((odom[:, 0], np.r_[0., np.cumsum((x-b*a/2)/rl)],
                            np.r_[0., np.cumsum((x+b*a/2)/rr)]))


def topics(args):
    ns = "/" + args.ns.strip("/") if args.ns.strip("/") else ""
    suffix = {"dynamic": "dynamic_joint_states", "joint": "joint_states", "odom": "odom"}
    w = args.wheels or ns + "/platform/" + suffix[args.source]
    ref = args.ref or ns + "/localization/odometry"
    require(w.startswith("/") and ref.startswith("/"), "Use absolute topic names.")
    require(ref != w and not ref.endswith("/platform/odom"), "The wheel source cannot be its own reference.")
    if args.source == "odom":
        require(not w.endswith("/localization/odometry"), "Only raw controller odometry can be inverted.")
    return w, ref


def read_bag(path, args, names, old_geom):
    w, ref = topics(args)
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    storage = args.storage
    if not storage:
        meta = path/"metadata.yaml"
        if meta.is_file():
            import yaml
            storage = yaml.safe_load(meta.read_text())["rosbag2_bagfile_information"]["storage_identifier"]
        else:
            storage = "mcap" if path.suffix == ".mcap" else "sqlite3"
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(path), storage_id=storage), rb.ConverterOptions("cdr", "cdr"))
    typ = {i.name:i.type for i in reader.get_all_topics_and_types()}
    for t in (w, ref):
        require(t in typ, f"{t} missing from {path}. Inspect ros2 bag info.")
    require(typ[w] == TYPES[args.source] and typ[ref] in POSES,
            f"Unexpected types {typ[w]}, {typ[ref]}. Wheel type must be {TYPES[args.source]}.")
    cls = {t:get_message(typ[t]) for t in (w, ref)}
    if hasattr(rb, "StorageFilter") and hasattr(reader, "set_filter"):
        reader.set_filter(rb.StorageFilter(topics=[w, ref]))
    rows, frames, skipped = {w:[], ref:[]}, {}, 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in cls:
            continue
        msg = deserialize_message(data, cls[topic])
        stamp = msg.header.stamp
        ns = int(stamp.sec)*10**9 + int(stamp.nanosec)
        if topic == w and args.source != "odom":
            row = wheel_pair(msg, names, args.source == "dynamic")
            if row is None:
                skipped += 1
                continue
        else:
            pair, row = pose_row(msg, typ[topic], args, topic == ref)
            require(frames.setdefault(topic, pair) == pair, "Pose frames changed within a bag.")
        rows[topic].append((ns, *row))
    require(rows[w] and rows[ref], f"No usable data on {w} or {ref}. Check all four wheel joints.")
    zero = min(rows[w][0][0], rows[ref][0][0])
    def seconds(t):
        return clean([((r[0]-zero)*1e-9, *r[1:]) for r in rows[t]], t)
    wh, pose = seconds(w), seconds(ref)
    if args.source == "odom":
        wh = undo_odom(wh, old_geom)
    pose[:, 0] += args.ref_shift
    return wh, pose, dict(wheels=w, reference=ref, frames=frames, skipped_joint_messages=skipped)


def read_input(path, args, names, old_geom):
    if path.suffix.lower() != ".csv":
        return read_bag(path, args, names, old_geom)
    require(args.source == "dynamic" and not any([args.ref, args.wheels, args.ref_child,
                                                 args.base_to_ref, args.ref_shift]),
            "For CSV provide already aligned base poses and wheel radians without bag options.")
    with path.open(newline="") as f:
        rd = csv.DictReader(f)
        require(all(k in (rd.fieldnames or []) for k in CSV_KEYS), "Expected " + ",".join(CSV_KEYS))
        a = clean([[float(row[k]) for k in CSV_KEYS] for row in rd], str(path))
    a[:, 0] -= a[0, 0]
    return a[:, :3], a[:, [0, 3, 4, 5]], dict(reference="aligned CSV, base_forward_link")


def sample(table, t):
    return np.column_stack([np.interp(t, table[:, 0], col) for col in table[:, 1:].T])


def scan_lag(w, p, old_geom, max_gap):
    """Diagnostic only. A timing error and a physical yaw response delay can look alike."""
    lo, hi = max(w[0, 0], p[0, 0])+.7, min(w[-1, 0], p[-1, 0])-.7
    if hi-lo < 6:
        return {"warning": "Not enough overlap for timing check"}
    t = np.arange(lo, hi, .04)
    def rates(stamps, signal, grid):
        x0, x1 = grid-.12, grid+.12
        out = (np.interp(x1, stamps, signal)-np.interp(x0, stamps, signal))/.24
        bad = np.r_[0, np.cumsum(np.diff(stamps) > max_gap)]
        out[bad[np.searchsorted(stamps, x1)] != bad[np.searchsorted(stamps, x0, side="right")-1]] = np.nan
        return out
    yaw_w = (old_geom[1]*w[:, 2]-old_geom[0]*w[:, 1])/old_geom[2]
    dw = rates(w[:, 0], yaw_w, t)
    yaw = np.unwrap(p[:, 3])
    shifts = np.arange(-50, 51)*.01
    scores = []
    for shift in shifts:
        dp = rates(p[:, 0], yaw, t-shift)
        mask = np.isfinite(dw+dp) & (np.abs(dp) <= 2.)
        if mask.sum() < 100 or min(dw[mask].std(), dp[mask].std()) < .02:
            return {"warning": "Need varied turns, stops and reversals for a timing check"}
        scores.append(float(np.corrcoef(dw[mask], dp[mask])[0, 1]))
    best = int(np.argmax(scores))
    near = shifts[np.array(scores) > scores[best]-.005]
    return dict(extra_shift_s=float(shifts[best]), peak_correlation=scores[best],
                zero_correlation=scores[50], near_peak_span_s=float(near[-1]-near[0]),
                ambiguous=bool(best in (0, 100) or scores[best] < .8 or near[-1]-near[0] > .15))


def windows(w, p, args):
    """Non-overlapping windows. Exclude every interval touched by gaps or sharp pose steps."""
    p = p.copy()
    p[:, 3] = np.unwrap(p[:, 3])
    lo, hi = max(w[0, 0], p[0, 0]), min(w[-1, 0], p[-1, 0])
    require(hi-lo >= args.window, "No usable stamp overlap. Check clocks and --ref-shift.")
    size = int(np.floor((hi-lo)/args.window + 1e-8))
    edges = lo + np.arange(size+1)*args.window
    keep = np.ones(size, dtype=bool)
    def veto(t, bad):
        # A bad step may span several windows. Do not interpolate across it.
        starts = np.searchsorted(edges[1:], t[:-1][bad], side="right")
        ends = np.searchsorted(edges[:-1], t[1:][bad], side="left")
        mask = np.zeros(size+1, dtype=int)
        np.add.at(mask, starts, 1)
        np.add.at(mask, ends, -1)
        keep[:] &= np.cumsum(mask[:-1]) == 0
    dt = np.diff(w[:, 0])
    veto(w[:, 0], (dt > args.max_gap) |
         (np.max(np.abs(np.diff(w[:, 1:], axis=0)), axis=1) > .50 + 14*dt))
    dt = np.diff(p[:, 0])
    veto(p[:, 0], (dt > args.max_gap) |
         (np.linalg.norm(np.diff(p[:, 1:3], axis=0), axis=1) > .035 + 1.5*dt) |
         (np.abs(np.diff(p[:, 3])) > .055 + 2.0*dt))
    qe = sample(w, edges)
    qm = sample(w, edges[:-1]+args.window/2)
    q = np.diff(qe, axis=0)
    variation = np.linalg.norm(qe[:-1]+qe[1:]-2*qm, axis=1) / np.maximum(.001, np.linalg.norm(q, axis=1))
    pose = sample(p, edges)
    x, y, a = logstep(*pose.T)
    keep &= np.abs(a) < 1.5
    require(keep.any(), "All windows rejected. Inspect gaps, pose jumps and clocks.")
    return np.column_stack((edges[:-1], edges[1:], q, x, y, a, variation))[keep], int((~keep).sum())


def classify(z, old_geom):
    """Classify by encoder pattern, never by desired commands or the reference motion."""
    dl, dr = z[:, L]*old_geom[0], z[:, R]*old_geom[1]
    total = np.abs(dl)+np.abs(dr)
    moving = total >= .045*(z[:, T1]-z[:, T0])
    straight = moving & (np.abs(dr-dl) <= .12*total)
    spin = moving & (np.abs(dr+dl) <= .12*total)
    arc = moving & ~straight & ~spin
    kinds = np.full(len(z), "idle", dtype="U10")
    for group, sign, positive, negative in ((straight, dr+dl, "forward", "reverse"),
                                            (spin, dr-dl, "ccw", "cw"),
                                            (arc, dr-dl, "arc_ccw", "arc_cw")):
        kinds[group & (sign > 0)] = positive
        kinds[group & (sign < 0)] = negative
    return kinds


def regress(x, y):
    """Huber IRLS through the origin. Each row is one equal-duration window."""
    x = np.asarray(x).reshape(len(y), -1)
    require(len(y) >= x.shape[1] and np.linalg.cond(x) < 100., "Insufficiently varied motion.")
    beta = np.linalg.lstsq(x, y, rcond=None)[0]
    for _ in range(20):
        e = y-x@beta
        sigma = max(1.e-7, 1.4826*np.median(np.abs(e-np.median(e))))
        w = np.sqrt(np.minimum(1., 1.5*sigma/np.maximum(np.abs(e), 1.e-12)))
        update = np.linalg.lstsq(x*w[:, None], y*w, rcond=None)[0]
        if np.linalg.norm(update-beta) < 1.e-10:
            beta = update
            break
        beta = update
    return beta


def slope(x, y):
    return float(regress(x, y)[0])


def pivot(z, k, steady):
    """The center c satisfies (I - R(dyaw)) c = body-frame displacement.
    Equivalently, relative-pose log translation = (cy, -cx) * dyaw.
    """
    result = {}
    for kind in ("cw", "ccw", "both"):
        sel = steady & (np.isin(k, ["cw", "ccw"]) if kind == "both" else k == kind)
        sel &= np.abs(z[:, A]) >= .035
        d = z[sel]
        if len(d) < 3 or np.sum(np.abs(d[:, A])) < .35:
            result[kind] = None
            continue
        cx = slope(d[:, A], -d[:, Y])
        cy = slope(d[:, A], d[:, X])
        rx, ry = -d[:, Y]/d[:, A], d[:, X]/d[:, A]
        result[kind] = dict(n=len(d), x_forward_m=cx, y_left_m=cy,
                            x_mad_m=float(np.median(np.abs(rx-np.median(rx)))),
                            y_mad_m=float(np.median(np.abs(ry-np.median(ry)))))
    return result


def fit(z, k, args):
    steady = z[:, VAR] <= args.steady
    s, h = (z[:, R]+z[:, L])/2, (z[:, R]-z[:, L])/2
    straight = steady & np.isin(k, KINDS[:2])
    spin = steady & np.isin(k, KINDS[2:4])
    directions = KINDS[2:4] if args.turns == "spin" else KINDS[4:]
    turn = steady & np.isin(k, directions)
    notes = []
    for kind in KINDS[:2] + directions:
        mask = steady & (k == kind)
        dist = float(np.sum(np.abs(z[mask, X])))
        angle = float(np.sum(np.abs(z[mask, A])))
        is_line = kind in KINDS[:2]
        require(mask.sum() >= 3 and (dist >= .3 if is_line else angle >= .35),
                f"Insufficient steady {kind} motion. Need >=3 windows plus 0.3 m or 0.35 rad per direction. "
                "Record longer, in both directions. Check wheel names, pose and clocks.")
        if (is_line and dist < 2.) or (not is_line and angle < 1.5):
            notes.append(f"Short {kind} sample. Collect more repetitions before use.")
        if is_line:
            require(slope(s[mask], z[mask, X]) > 0, "Wrong forward sign. Check base frame and joints.")
        else:
            require(slope(h[mask], z[mask, A]) > 0, "Wrong yaw sign. Check reference and wheel groups.")
    # Let r_R = rbar*(1+eps), r_L = rbar*(1-eps). Fit eps only on request.
    eps = 0.
    if args.split_radii:
        both = straight | turn
        kh, ks = regress(np.column_stack((h[both], s[both])), z[both, A])
        require(kh > 0, "Yaw response has the wrong sign.")
        eps = float(ks/kh)
        require(abs(eps) < .20, "Excessive inferred asymmetry. Check timing, traction and axes.")
        notes.append("Split radii inferred from heading. Validate repeatable steering bias on separate runs.")
    mean_angle, diff_angle = s+eps*h, h+eps*s
    rbar = slope(mean_angle[straight], z[straight, X])
    gain = slope(diff_angle[turn], z[turn, A])
    require(rbar > 0 and gain > 0, "Non-positive radius or turn gain. Check units, frame and wheel signs.")
    geom = np.array([rbar*(1-eps), rbar*(1+eps), 2*rbar/gain])
    lines, widths = {}, {}
    for kind in KINDS:
        mask = steady & (k == kind)
        if mask.sum() < 3:
            continue
        if kind in KINDS[:2]:
            lines[kind] = slope(mean_angle[mask], z[mask, X])
        elif np.sum(np.abs(z[mask, A])) > .35 and np.linalg.norm(diff_angle[mask]) > .01:
            g = slope(diff_angle[mask], z[mask, A])
            if g > .001:
                widths[kind] = 2*rbar/g
    if abs(lines["forward"]-lines["reverse"]) > .03*rbar:
        notes.append("Forward and reverse radii differ by over 3%. Check scale, timing, slope and traction.")
    if any(abs(v/geom[2]-1) > .10 for v in widths.values()):
        notes.append("Effective widths differ by over 10%. Compare maneuvers and surface before choosing one value.")
    icr = pivot(z, k, steady)
    if not all(icr.values()):
        notes.append("Limited pivot evidence. Use longer steady spins in both directions.")
    elif abs(icr["cw"]["x_forward_m"]-icr["ccw"]["x_forward_m"]) > .04:
        notes.append("CW and CCW pivot x differ by over 4 cm. Avoid treating this as a fixed offset.")
    if spin.any() and np.mean(np.abs(z[spin, A])) < .035:
        notes.append("Small yaw increments. Increase window duration if motion stays steady.")
    return geom, dict(steady_windows={g:int((steady & (k == g)).sum()) for g in KINDS},
                      radius_by_direction_m=lines, width_by_maneuver_m=widths, epsilon=eps,
                      spin_center=icr, warnings=notes)


def predict(z, geom):
    dl, dr = geom[0]*z[:, L], geom[1]*z[:, R]
    return (dl+dr)/2, (dr-dl)/geom[2]


def errors(z, k, geom):
    dx, da = predict(z, geom)
    def rms(arr):
        return float(np.sqrt(np.mean(arr*arr)))
    result = {}
    for key in ("moving", *KINDS):
        sel = k != "idle" if key == "moving" else k == key
        if sel.any():
            dt = z[sel, T1]-z[sel, T0]
            vx = (dx[sel]-z[sel, X])/dt
            wz = np.rad2deg((da[sel]-z[sel, A])/dt)
            result[key] = dict(n=int(sel.sum()), vx_rmse_m_s=rms(vx),
                               yaw_rate_rmse_deg_s=rms(wz), vx_bias_m_s=float(vx.mean()),
                               yaw_rate_bias_deg_s=float(wz.mean()),
                               unmodeled_vy_rms_m_s=rms(z[sel, Y]/dt))
    return result


def collect(paths, args, names, old_geom):
    data, labels, info = [], [], []
    for path in paths:
        wh, pose, meta = read_input(path, args, names, old_geom)
        if args.scan_lag:
            meta["timing_check"] = scan_lag(wh, pose, old_geom, args.max_gap)
            print(f"{path} timing diagnostic (extra shift NOT applied):", meta["timing_check"])
        z, skipped = windows(wh, pose, args)
        kind = classify(z, old_geom)
        meta.update(path=str(path), wheel_samples=len(wh), pose_samples=len(pose),
                    windows=len(z), discarded_windows=skipped)
        data.append(z)
        labels.append(kind)
        info.append(meta)
    return np.vstack(data), np.concatenate(labels), info


def analyze(args):
    nominal, old, names, raw = read_config(args)
    before = nominal*old
    z, k, info = collect(args.inputs, args, names, before)
    geom, details = fit(z, k, args)
    mult = geom/nominal
    notes = details["warnings"]
    if args.config is None:
        notes.append("Assuming nominal simulation geometry and unit multipliers. Pass --config for the recording baseline.")
    if args.source == "odom":
        notes.append("Reconstructed equivalent wheel angles from measured controller pose. Prefer joint positions.")
    if args.ref and "/mola/lidar_odometry/pose" in args.ref:
        notes.append("MOLA uses the local odometry transform. Use independent simulator ground truth as the reference.")
    if np.max(np.abs(mult/old-1)) > .2:
        notes.append("At least one multiplier changes by over 20%. Review the resulting wheel commands at low speed.")
    ex, ea = predict(z, before)
    if (np.max(np.abs(ex-z[:, X])) < 1e-5 and np.max(np.abs(ea-z[:, A])) < 1e-5
            and np.max(np.abs(z[:, Y])) < 1e-5):
        notes.append("Nearly identical reference and wheel motion. Check for forwarded wheel odometry.")
    report = dict(platform=args.platform, config=str(args.config) if args.config else None,
                  wheel_order=list(names), nominal_m=nominal.tolist(), baseline=dict(zip(KEYS, old.tolist())),
                  candidate=dict(zip(KEYS, mult.tolist())), effective_m=dict(left=geom[0], right=geom[1],
                  separation=geom[2]), method=dict(turns=args.turns, window_s=args.window,
                  steady_limit=args.steady, max_gap_s=args.max_gap, ref_shift_s=args.ref_shift,
                  base_to_ref=args.base_to_ref), fit=details)
    batches = [("training", z, k, info)]
    if args.check:
        batches.append(("held_out", *collect(args.check, args, names, before)))
    else:
        notes.append("No held-out validation. Supply a separate recording with --check.")
    for label, rows, kinds, records in batches:
        require((kinds != "idle").any(), f"No motion in {label}.")
        metrics = dict(inputs=records, before=errors(rows, kinds, before), after=errors(rows, kinds, geom))
        report[label] = metrics
        if any(m["discarded_windows"] for m in records):
            notes.append(f"{label} has gaps, angle outliers or jumps. Check discarded_windows and inspect data.")
        if label == "held_out":
            metrics["spin_center"] = pivot(rows, kinds, rows[:, VAR] <= args.steady)
            for group in metrics["before"]:
                for unit, margin in (("yaw_rate_rmse_deg_s", .05), ("vx_rmse_m_s", .001)):
                    if metrics["after"][group][unit] > metrics["before"][group][unit]*1.05+margin:
                        notes.append(f"Holdout regression in {group} {unit}. Review before use.")
            if not any(g.startswith("arc") for g in metrics["before"]):
                notes.append("Include held-out driving arcs to check the spin-derived model.")
    print("Candidate multipliers (absolute values, replace once):")
    for name, value in report["candidate"].items():
        print(f"  {name}: {value:.8f}")
    print(f"Effective L, R, track [m]: {geom[0]:.6f}, {geom[1]:.6f}, {geom[2]:.6f}")
    print("Steady windows:", details["steady_windows"])
    print("Effective track [m]:", {key:round(v, 4) for key,v in details["width_by_maneuver_m"].items()})
    for key, d in details["spin_center"].items():
        if d:
            print(f"Spin {key:4} x forward {d['x_forward_m']:+.4f} m, y left {d['y_left_m']:+.4f} m"
                  f"  (MAD {d['x_mad_m']:.4f}, {d['y_mad_m']:.4f} m, n={d['n']})")
    for label, *_ in batches:
        print(f"{label} moving-window RMSE, baseline -> candidate")
        for u in ("vx_rmse_m_s", "yaw_rate_rmse_deg_s"):
            print(f"  {u}: {report[label]['before']['moving'][u]:.5f} -> {report[label]['after']['moving'][u]:.5f}")
    for note in notes:
        print("Review:", note)
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
        with (args.out/"windows.csv").open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["set","file","kind","t0_s","t1_s","left_rad","right_rad","log_x_m",
                             "log_y_m","yaw_rad","variation","steady","old_x_m","old_yaw_rad",
                             "new_x_m","new_yaw_rad"])
            for lab, rows, kinds, records in batches:
                files = [rec["path"] for rec in records for _ in range(rec["windows"])]
                for file, kind, row, *pred in zip(files, kinds, rows, *predict(rows, before), *predict(rows, geom)):
                    writer.writerow([lab,file,kind,*row,int(row[VAR]<=args.steady),*pred])
        with (args.out/"report.json").open("x") as f:
            json.dump(report, f, indent=2, allow_nan=False)
            f.write("\n")
        print("Saved diagnostics in", args.out)
    if args.write_yaml:
        text = candidate_text(raw, mult)
        with args.write_yaml.open("x", encoding="utf-8") as f:
            f.write(text)
        print("New, inactive controller copy:", args.write_yaml)
    return report


def synth(rl=.16, rr=.16, b=1.08, cx=.16, cy=.012):
    """Known planar trajectories with a nonzero spawn, yaw wrapping and a displaced pivot."""
    t, l, r, x, y, a = 0., 0., 0., 4.5, -2.0, 3.09
    rows = [(t,l,r,x,y,a)]
    for wl, wr in [(1.,1.), (0.,0.), (-1.,-1.), (-1.5,1.5), (1.5,-1.5),
                   (.35,1.5), (1.5,.35)]:
        for _ in range(500):
            dt = .02
            t += dt
            l, r = l+wl*dt, r+wr*dt
            da = (rr*wr-rl*wl)*dt/b
            dx = (rr*wr+rl*wl)*dt/2 + (cy*da if wl*wr < 0 else 0.)
            dy = -cx*da
            c, s = math.cos(a+da/2), math.sin(a+da/2)
            scale = math.sin(da/2)/(da/2) if da else 1.
            x, y = x+scale*(c*dx-s*dy), y+scale*(s*dx+c*dy)
            a += da
            rows.append((t,l,r,x,y,math.atan2(math.sin(a),math.cos(a))))
    return np.array(rows)


def demo():
    from types import SimpleNamespace
    args = SimpleNamespace(steady=.25, window=1., max_gap=.25, split_radii=False, turns="spin")
    for rl, rr in [(.16,.16), (.158,.162)]:
        args.split_radii = rl != rr
        a = synth(rl, rr)
        z, skipped = windows(a[:, :3], a[:, [0,3,4,5]], args)
        k = classify(z, np.array([.1651,.1651,.555]))
        geom, detail = fit(z,k,args)
        icr = detail["spin_center"]["both"]
        np.testing.assert_allclose(geom, [rl,rr,1.08], atol=1e-8)
        np.testing.assert_allclose(icr["x_forward_m"], .16, atol=1e-8)
        if rl == rr:
            np.testing.assert_allclose(icr["y_left_m"], .012, atol=1e-8)
        a0 = synth(.16,.16,.90,0.,0.)
        q = undo_odom(a0[:, [0,3,4,5]], [.16,.16,.90])
        np.testing.assert_allclose(q, a0[:, :3], atol=1e-8)
        print(f"PASS synthetic L={rl}, R={rr}, b=1.08, pivot x=0.16 m, wheel-odom inversion.")
    print("Synthetic self-test only. No robot measurements or files written.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("platform", choices=("gazebo", "mujoco", "demo"))
    p.add_argument("inputs", nargs="*", type=Path, help="training bag directories or aligned CSVs")
    p.add_argument("--check", nargs="+", type=Path, help="held-out bag directories or CSVs, same settings")
    p.add_argument("--config", type=Path, help="full controllers_config YAML in effect at recording")
    p.add_argument("--out", type=Path, help="NEW directory for report.json and windows.csv")
    p.add_argument("--write-yaml", type=Path, help="NEW full candidate YAML from --config. No automatic application")
    p.add_argument("--ns", default="husky", help="simulator namespace (default: husky)")
    p.add_argument("--source", choices=tuple(TYPES), default="dynamic",
                   help="dynamic = dynamic_joint_states, joint = joint_states, odom = platform/odom")
    p.add_argument("--wheels", help="absolute override for the selected wheel input topic")
    p.add_argument("--ref", help="absolute reference pose topic, defaults to sim GT localization/odometry")
    p.add_argument("--ref-child", help="actual reference child. Explicitly specify for messages without a child")
    p.add_argument("--base-to-ref", nargs=3, type=float, metavar=("X_M","Y_M","YAW_RAD"),
                   help="known planar pose of reference child in base_forward_link")
    p.add_argument("--ref-shift", type=float, default=0., help="seconds added to reference header stamps")
    p.add_argument("--scan-lag", action="store_true",
                   help="diagnose relative yaw timing over +/-0.5 s, with no automatic correction")
    p.add_argument("--storage", choices=("sqlite3","mcap"), help="bag storage plugin override")
    p.add_argument("--window", type=float, default=1., help="non-overlapping interval in seconds (default 1)")
    p.add_argument("--max-gap", type=float, default=.25, help="largest acceptable time gap in seconds")
    p.add_argument("--steady", type=float, default=.25,
                   help="max difference between half-window wheel increments divided by full increment norm")
    p.add_argument("--turns", choices=("spin","arc"), default="spin", help="maneuver for fitting width")
    p.add_argument("--split-radii", action="store_true", help="fit optional side asymmetry from yaw")
    args = p.parse_args()
    if args.platform == "demo":
        return demo()
    require(args.inputs, "Supply at least one training bag or aligned CSV.")
    files = args.inputs + (args.check or [])
    require(all(path.exists() for path in files), "Missing input. Check bag or CSV paths.")
    require(len({v.resolve() for v in files}) == len(files), "Use distinct recordings for fit and holdout.")
    require(.1 <= args.window <= 5 and 0 < args.max_gap <= args.window and 0 < args.steady <= 1,
            "Check --window (0.1 to 5), --max-gap (positive, <= window), --steady (0 to 1).")
    require(math.isfinite(args.ref_shift), "Invalid reference shift.")
    require((args.base_to_ref is not None) == bool(args.ref_child and args.ref_child.strip("/") != BASE),
            "For another child give both --ref-child NAME and --base-to-ref X Y YAW. "
            "For base_forward_link omit --base-to-ref.")
    if args.write_yaml:
        require(not args.write_yaml.exists(), "Use a NEW --write-yaml path.")
    if args.out:
        require(not args.out.exists(), "Use a NEW --out directory.")
    return analyze(args)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, RuntimeError, ImportError, np.linalg.LinAlgError) as e:
        sys.exit(f"Calibration stopped: {e}")
