"""分析流动站 JSONL 的 ORB-SLAM3 快照。按连续坐标系分别统计，纯视觉 XZ 投影仅供显示。"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def valid(r):
    for k in ("elapsed_ns", "camera_ns", "session_ns"):
        if type(r.get(k)) is not int or not 0 < r[k] < 2**63:
            return False
    for k in ("segment", "map_id", "revision", "keyframes", "points", "features", "tracking_state"):
        if type(r.get(k)) is not int or not -(k == "tracking_state") <= r[k] < 2**31:
            return False
    for k in ("imu_initialized", "metric", "measured", "registered", "calibrated"):
        if type(r.get(k)) is not bool:
            return False
    if (r["session_ns"] > r["elapsed_ns"] or r.get("mode") not in ("mono", "imu_mono")
            or r.get("state") not in ("INIT", "VERIFY", "TRACK", "LOST")):
        return False
    imu = r["mode"] == "imu_mono"
    if not r["measured"]:
        return r["state"] != "TRACK" and "twc" not in r and not r["registered"]
    pose = r.get("twc")
    return (r["state"] == "TRACK" and r["tracking_state"] == 2
            and r["metric"] == r["imu_initialized"] == imu and (imu or not r["registered"])
            and 15 <= r["points"] <= r["features"] and r["keyframes"] >= 2
            and isinstance(pose, list) and len(pose) == 7
            and all(type(v) in (int, float) and abs(v) <= 10000 for v in pose)
            and abs(sum(v*v for v in pose[3:]) - 1) < .001)


def evaluate(lines):
    counts, parts = Counter(), []
    invalid = stale = aligned = last = session = camera = 0
    previous = None
    for line in lines:
        if not line.strip():
            continue
        try:
            r = json.loads(line)
            if not isinstance(r, dict):
                raise ValueError()
            if r.get("role") != "orb_slam3":
                continue
            if not valid(r):
                raise ValueError()
        except (ValueError, RecursionError):
            invalid += 1
            previous = None
            continue
        t, s, c = r["elapsed_ns"], r["session_ns"], r["camera_ns"]
        if t <= last or s < session or (s == session and c <= camera):
            stale += 1
            previous = None
            continue
        dt, dc = t - last, c - camera
        last, session, camera = t, s, c
        counts[r["state"]] += 1
        if not r["measured"]:
            previous = None
            continue
        aligned += r["registered"]
        xyz = r["twc"][:3]
        plane = xyz[:2] if r["metric"] else xyz[::2]
        key = {k: r[k] for k in ("session_ns", "mode", "segment", "map_id", "revision", "calibrated")}
        if (previous is None or key != old_key or max(dt, dc) > 400_000_000
                or (r["metric"] and math.dist(previous, xyz) > .12 + 4e-9 * dt)):
            part = dict(key, unit="m" if r["metric"] else "relative",
                        plane="XY" if r["metric"] else "XZ", start_ns=t, samples=0,
                        path_2d=0., path_3d=0., registered=0)
            parts.append(part)
            first, first_plane = xyz, plane
        else:
            part["path_2d"] += math.dist(prev_plane, plane)
            part["path_3d"] += math.dist(previous, xyz)
        part["samples"] += 1
        part["registered"] += r["registered"]
        part.update(end_ns=t, direct_2d=math.dist(first_plane, plane), direct_3d=math.dist(first, xyz))
        previous, prev_plane, old_key = xyz, plane, key
    n = sum(counts.values())
    if not n:
        raise ValueError("没有有效的 ORB-SLAM3 快照")
    return dict(samples=n, states=dict(counts), measured_fraction=counts["TRACK"]/n,
                lost_fraction=counts["LOST"]/n, registered_count=aligned, invalid_rows=invalid,
                nonincreasing_rows=stale, segments=parts)


def self_test():
    def row(i, x=0, **fields):
        d = dict(role="orb_slam3", elapsed_ns=100_000_000*i, camera_ns=100_000_000*i,
                 session_ns=1, mode="imu_mono", state="TRACK", tracking_state=2,
                 imu_initialized=True, calibrated=True, registered=True, metric=True,
                 measured=True, segment=0, map_id=0, revision=0, keyframes=2, points=16,
                 features=30, twc=[x, .1*i, 0, 0, 0, 0, 1])
        d.update(fields)
        if not d["measured"]:
            del d["twc"]
        return json.dumps(d)

    mono = dict(mode="mono", metric=False, imu_initialized=False, registered=False, session_ns=2)
    data = [row(1), row(2, .2), row(3), row(4, segment=1), row(5, map_id=2, segment=1),
            row(6, map_id=2, segment=1, revision=1), row(7), row(8, 7), row(14, 7),
            row(15, state="LOST", measured=False, registered=False, metric=False),
            row(16), row(17, float("nan")), row(18), row(17), row(19), row(20, session_ns=2),
            row(21, **mono), '{"role":"fusion"}', row(22, 5, **mono),
            row(23, twc=[0]*7), row(24, imu_initialized=False), row(25, mode="mono")]
    r = evaluate(data)
    a, *middle, b = r["segments"]
    assert a["unit"] == "m" and a["path_2d"] > a["direct_3d"] and a["samples"] == 3
    assert len(middle) == 10 and all(p["samples"] == 1 for p in middle)
    assert b["unit"] == "relative" and b["path_2d"] == 5 < b["path_3d"]
    assert r["invalid_rows"] == 4 and r["nonincreasing_rows"] == 1
    assert r["states"]["LOST"] == 1 and r["registered_count"] == 13
    print("PASS  ORB-SLAM3 分段、单位、失跟、对齐、异常位姿和时间顺序")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
    elif args.log:
        try:
            with args.log.open(encoding="utf-8-sig") as f:
                print(json.dumps(evaluate(f), indent=2, allow_nan=False))
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    else:
        parser.error("请指定流动站 JSONL 文件")
