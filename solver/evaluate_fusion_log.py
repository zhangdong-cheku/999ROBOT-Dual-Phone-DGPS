"""Evaluate a stationary interval of Rover fusion JSONL with only the Python standard library.

python -B solver/evaluate_fusion_log.py rover.jsonl --true-dist 2 --start 10 --end 40
python -B solver/evaluate_fusion_log.py rover.jsonl --true-enu=-1,2,0 --json
python -B solver/evaluate_fusion_log.py --self-test

Times are seconds since the first timestamped fusion row. Select a fixed point,
excluding setup, calibration and moves between marks. Distances are in metres.
With a truth value, map corrections are compared to raw EN on the same anchors.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics
import sys


def percentile(values, fraction):
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lo = int(index)
    return ordered[lo] + (ordered[math.ceil(index)] - ordered[lo]) * (index - lo)


def error_stats(errors, bias):
    absolute = [abs(x) for x in errors]
    return dict(bias_m=bias, rmse_m=math.sqrt(statistics.fmean(x * x for x in errors)),
                p50_m=percentile(absolute, .50), p95_m=percentile(absolute, .95))


def valid_number(x):
    return type(x) in (int, float) and -1e100 < x < 1e100


def timestamp(x):
    return type(x) is int and 0 < x < 2**63


def map_summary(points, rows, true_dist, true_enu):
    """Validate the optional correction on the exact row retained for each raw anchor."""
    corrected, routes = [], Counter()
    invalid = 0
    for (x, y, _, _), (mx, my, delta, route) in zip(points, rows):
        if mx is None and my is None and (delta is None or (valid_number(delta) and delta == 0)):
            continue
        if not all(valid_number(v) for v in (mx, my, delta)) or delta < 0:
            invalid += 1
            continue
        displacement = math.hypot(mx - x, my - y)
        # Independent five-decimal rounding on four coordinates and one distance.
        if abs(displacement - delta) > 2e-5:
            invalid += 1
            continue
        if delta == 0 or displacement == 0:
            continue
        corrected.append((x, y, mx, my, delta))
        routes[route.strip() if isinstance(route, str) and route.strip() else "未命名"] += 1
    summary = dict(corrected_count=len(corrected), corrected_fraction=len(corrected) / len(points),
                   invalid_count=invalid, routes=dict(routes))
    if not corrected:
        return summary
    summary["median_delta_m"] = statistics.median(p[4] for p in corrected)
    if true_enu is None and true_dist is None:
        return summary

    def errors(offset):
        xy = [(p[offset], p[offset + 1]) for p in corrected]
        if true_enu is None:
            dr = [math.hypot(x, y) - true_dist for x, y in xy]
            return error_stats(dr, statistics.fmean(dr))
        te, tn, _ = true_enu
        distance = [math.hypot(x - te, y - tn) for x, y in xy]
        bias = math.hypot(statistics.fmean(x for x, _ in xy) - te,
                          statistics.fmean(y for _, y in xy) - tn)
        return error_stats(distance, bias)

    summary["position_2d" if true_enu is not None else "horizontal_distance"] = dict(
        raw=errors(0), mapped=errors(2))
    return summary


def evaluate(lines, true_dist=None, true_enu=None, start=0., end=None):
    """Keep the first measured output for each anchor, including across a window boundary."""
    t0 = None
    ticks = measured = predicted = missing = invalid = bad_lines = 0
    seen = set()
    points = []
    map_rows = []
    map_fields = ("map_east", "map_north", "map_delta", "map_route")
    has_map_log = False
    modes, sources = Counter(), Counter()
    for line in lines:
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except (ValueError, RecursionError):
            bad_lines += 1
            continue
        if not isinstance(row, dict):
            bad_lines += 1
            continue
        if row.get("role") != "fusion":
            continue
        ns = row.get("elapsed_ns")
        if not timestamp(ns):
            bad_lines += 1
            continue
        if t0 is None:
            t0 = ns
        t = (ns - t0) / 1e9
        if end is not None and t >= end:
            continue
        inside = t >= start
        ticks += inside
        mode = row.get("mode")
        if mode == "等待定位" or not any(k in row for k in ("east", "north", "up")):
            missing += inside
            continue
        if mode == "短时推算" or row.get("measured") is False:
            predicted += inside
            continue
        anchor = row.get("anchor_ns")
        xyz = tuple(row.get(k) for k in ("east", "north", "up"))
        if (row.get("measured") is not True or not timestamp(anchor) or anchor > ns
                or not all(valid_number(v) for v in xyz[:2])
                or (xyz[2] is not None and not valid_number(xyz[2]))):
            invalid += inside
            continue
        # The display refreshes faster than the anchor. Do not turn predictions
        # from the same anchor into extra samples or choose the best-looking one.
        measured += inside
        if anchor in seen:
            continue
        seen.add(anchor)
        if not inside:
            continue
        r95 = row.get("r95")
        points.append((*xyz, r95 if valid_number(r95) and r95 > 0 else None))
        if "map_status" in row or any(k in row for k in map_fields):
            has_map_log = True
        map_rows.append(tuple(row.get(k) for k in map_fields))
        modes[mode if isinstance(mode, str) and mode else "未知"] += 1
        used = row.get("sources")
        if isinstance(used, str):
            for name in {s.strip() for s in used.split("·")} - {"", "等待有效观测"}:
                sources[name] += 1

    report = dict(start_s=start, end_s=end, frames=ticks, measured_frames=measured,
                  measured_fraction=measured / ticks if ticks else None,
                  predicted_frames=predicted, missing_frames=missing, invalid_frames=invalid,
                  bad_lines_in_file=bad_lines, duplicate_frames=measured-len(points),
                  unique_anchors=len(points), modes=dict(modes), sources=dict(sources))
    if not points:
        return report

    if has_map_log:
        report["map"] = map_summary(points, map_rows, true_dist, true_enu)
    e, n, u, r95s = zip(*points)
    heights = [h for h in u if h is not None]
    report["height_count"] = len(heights)
    center = [statistics.fmean(e), statistics.fmean(n), statistics.fmean(heights) if heights else None]
    report["mean_enu_m"] = center
    report["horizontal_jitter_rms_m"] = math.sqrt(statistics.fmean(
        (x - center[0]) ** 2 + (y - center[1]) ** 2 for x, y in zip(e, n)))
    radii = [r for r in r95s if r is not None]
    if radii:
        report["model_r95_median_m"] = statistics.median(radii)
        report["model_r95_count"] = len(radii)
    if true_dist is not None:
        # A correct radius can hide a very large tangential position error.
        report["true_dist_m"] = true_dist
        dr = [math.hypot(x, y) - true_dist for x, y in zip(e, n)]
        report["horizontal_distance"] = error_stats(dr, statistics.fmean(dr))
    if true_enu is not None:
        report["true_enu_m"] = true_enu
        te, tn, tu = true_enu
        bias = [m - truth if m is not None else None for m, truth in zip(center, true_enu)]
        report["bias_enu_m"] = bias
        horizontal = [math.hypot(x - te, y - tn) for x, y in zip(e, n)]
        report["position_2d"] = error_stats(horizontal, math.hypot(*bias[:2]))
        if heights:
            report["vertical"] = error_stats([z - tu for z in heights], bias[2])
        if radii:
            report["model_r95_coverage_2d"] = sum(
                err <= radius for err, radius in zip(horizontal, r95s) if radius is not None
            ) / len(radii)
    return report


def display(r):
    end = r["end_s"] if r["end_s"] is not None else "末尾"
    rate = f"{r['measured_fraction']:.1%}" if r["frames"] else "无数据"
    print(f"相对首条融合记录 [{r['start_s']}, {end}) 秒，单位 m")
    print(f"有效帧 {r['measured_frames']}/{r['frames']} ({rate})，"
          f"推算 {r['predicted_frames']}，无解 {r['missing_frames']}，异常 {r['invalid_frames']}")
    print(f"剔除重复帧 {r['duplicate_frames']}，唯一定位锚点 {r['unique_anchors']}，"
          f"全文件损坏或缺时间行 {r['bad_lines_in_file']}")
    print("有效率按已记录的融合帧计算，不含断录时段。精度统计每个 anchor_ns 仅取首个有效输出。")
    if not r["unique_anchors"]:
        print("窗口内没有新的有效定位锚点，无法评估精度。")
        return
    print("融合模式", r["modes"])
    print("近期活跃观测源（同一锚点可多选）", r["sources"])
    print("平均 ENU", ", ".join(f"{v:+.4f}" if v is not None else "未观测" for v in r["mean_enu_m"]))
    print(f"相对均值的水平抖动 RMS {r['horizontal_jitter_rms_m']:.4f} m")
    if "model_r95_median_m" in r:
        print(f"模型 R95 中位数 {r['model_r95_median_m']:.4f} m，仅为内部估计，不等同于实测 P95。")
    if "true_dist_m" in r:
        print(f"水平距离真值 {r['true_dist_m']:.4f} m，仅核验半径，无法判断二维位置误差。")
    elif "true_enu_m" in r:
        print("真值 ENU", ", ".join(f"{v:+.4f}" for v in r["true_enu_m"]))
        print("偏差 ENU", ", ".join(f"{v:+.4f}" if v is not None else "未观测" for v in r["bias_enu_m"]))
        if "model_r95_coverage_2d" in r:
            print(f"二维实测误差落入模型 R95 的比例 {r['model_r95_coverage_2d']:.1%}"
                  f"（{r['model_r95_count']} 个有 R95 的样本）")
    else:
        print("未给固定点真值，只能评估重复性。")
    for key, title in (("horizontal_distance", "水平距离"), ("position_2d", "二维位置"),
                       ("vertical", "高程")):
        if key in r:
            s = r[key]
            label = "偏差向量长度" if key == "position_2d" else "有符号偏差"
            print(f"{title}误差  {label} {s['bias_m']:.4f}  RMSE {s['rmse_m']:.4f}"
                  f"  绝对误差 P50 {s['p50_m']:.4f}  P95 {s['p95_m']:.4f} m")
    if "map" in r:
        m = r["map"]
        print(f"地图实际修正 {m['corrected_count']}/{r['unique_anchors']} 个唯一定位锚点"
              f"（{m['corrected_fraction']:.1%}），字段异常 {m['invalid_count']} 个")
        if m["corrected_count"]:
            print(f"修正量中位数 {m['median_delta_m']:.5f} m，路线分布", m["routes"])
        for key, title in (("position_2d", "二维位置"), ("horizontal_distance", "水平距离")):
            if key in m:
                raw, mapped = m[key]["raw"], m[key]["mapped"]
                print(f"地图同点对照（{title}，修正前 → 修正后）"
                      f" RMSE {raw['rmse_m']:.4f} → {mapped['rmse_m']:.4f} m，"
                      f"P95 {raw['p95_m']:.4f} → {mapped['p95_m']:.4f} m")
                if m["corrected_count"] < 20:
                    print("地图同点样本少于 20 个，尾部分位数不稳定。")
    if r["unique_anchors"] < 20:
        print("样本少于 20 个，尾部分位数不稳定，建议延长静止采样。")


def self_test():
    def sample(t, anchor, east, north, **extra):
        row = dict(role="fusion", elapsed_ns=10**10 + t * 10**9, anchor_ns=anchor,
                   measured=True, mode="双差融合", sources="双差 · 惯导", east=east,
                   north=north, up=1, r95=.5)
        return json.dumps({**row, **extra})

    lines = ['{"role":"rover"}', sample(0, 5, 3, 4), sample(1, 5, 80, 80),
             sample(2, 5, 9, 9, measured=False, mode="短时推算"),
             '{"role":"fusion","elapsed_ns":13000000000,"measured":false,"mode":"等待定位"}',
             sample(4, 6, -3, 4, up=3, sources="视觉方位", mode="视觉融合"),
             sample(5, 7, float("nan"), 0), "{truncated"]
    r = evaluate(lines, true_enu=(3, 4, 1))
    assert (r["frames"], r["unique_anchors"], r["duplicate_frames"]) == (6, 2, 1)
    assert r["measured_fraction"] == .5 and r["predicted_frames"] == r["missing_frames"] == 1
    assert r["invalid_frames"] == r["bad_lines_in_file"] == 1
    assert r["sources"] == {"双差": 1, "惯导": 1, "视觉方位": 1}
    assert r["bias_enu_m"] == [-3, 0, 1] and r["model_r95_coverage_2d"] == .5
    assert math.isclose(r["position_2d"]["rmse_m"], math.sqrt(18))
    assert math.isclose(r["position_2d"]["p95_m"], 5.7)
    assert r["position_2d"]["p50_m"] == 3 and r["vertical"]["bias_m"] == 1
    assert evaluate(lines, true_dist=5)["horizontal_distance"]["rmse_m"] == 0
    assert evaluate(lines, true_dist=6)["horizontal_distance"]["bias_m"] == -1
    assert evaluate(lines, start=1, end=4)["unique_anchors"] == 0
    assert evaluate(lines, start=4, end=5)["unique_anchors"] == 1
    assert evaluate(lines, start=9)["measured_fraction"] is None
    horizontal = evaluate([sample(0, 6, 1, 2, up=None)], true_enu=(1, 2, 3))
    assert horizontal["position_2d"]["rmse_m"] == 0 and "vertical" not in horizontal
    assert "map" not in horizontal
    route = dict(map_route="甲线", map_status="横向约束")
    mapped = [
        sample(0, 1, .3, .4, map_east=0, map_north=0, map_delta=.5, **route),
        sample(1, 1, 8, 6, map_east=0, map_north=0, map_delta=10, **route),  # duplicate
        sample(2, 2, 100, 0, map_status="未匹配"),
        sample(3, 2, 100, 0, map_east=0, map_north=0, map_delta=100, **route),  # late correction
        sample(4, 3, 0, 0, map_east=0, map_north=.2, map_delta=.2, up=None, **route),
        sample(5, 4, 1, 1, map_east=1, map_north=1, map_delta=0, **route),
        sample(6, 5, 2, 0, map_east=0, map_north=0, map_delta=2, measured=False, **route),
        sample(7, 6, 0, 0, map_east=float("nan"), map_north=0, map_delta=1),
        sample(8, 7, 0, 0, map_east=1, map_north=0, map_delta=3),
        sample(9, 8, 0, 0, map_east=1, map_delta=1)]
    paired = evaluate(mapped, true_enu=(0, 0, 0))
    m = paired["map"]
    assert m["corrected_count"] == 2 and m["corrected_fraction"] == 2 / 7
    assert m["routes"] == {"甲线": 2} and m["invalid_count"] == 3 and m["median_delta_m"] == .35
    raw, fixed = m["position_2d"]["raw"], m["position_2d"]["mapped"]
    assert raw["p95_m"] == .475 and fixed["p95_m"] == .19
    assert raw["rmse_m"] == math.sqrt(.125) and math.isclose(fixed["rmse_m"], math.sqrt(.02))
    assert paired["position_2d"]["rmse_m"] > 30  # uncorrected points stay in the full report
    radial = evaluate(mapped, true_dist=.1)["map"]
    assert radial["horizontal_distance"]["mapped"]["rmse_m"] == .1 and "position_2d" not in radial
    assert "position_2d" not in evaluate(mapped)["map"]
    empty = evaluate(mapped, start=1, end=4, true_enu=(0, 0, 0))["map"]
    assert empty["corrected_count"] == 0 and "position_2d" not in empty
    rounded = sample(0, 1, 0, 0, map_east=.00001, map_north=.00001, map_delta=.00003)
    assert evaluate([rounded])["map"]["corrected_count"] == 1
    print("PASS  时间筛选、去重、推算/无解/异常排除、观测源、距离与二维误差、模型覆盖率")
    print("PASS  地图同点对照、修正覆盖率、无修正/异常/重复样本排除、旧日志兼容")


def main():
    parser = argparse.ArgumentParser(description="评估 Rover JSONL 中固定点的融合定位结果。",
                                     epilog=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("jsonl", nargs="?", type=Path, help="Rover 记录的 UTF-8 JSONL")
    truth = parser.add_mutually_exclusive_group()
    truth.add_argument("--true-dist", type=float, help="固定点到基站的水平距离，米")
    truth.add_argument("--true-enu", metavar="E,N,U", help="相对基站的固定点真值，米，如 --true-enu=-1,2,0")
    parser.add_argument("--start", type=float, default=0., help="相对首条融合记录的起始秒，包含")
    parser.add_argument("--end", type=float, help="相对首条融合记录的结束秒，不包含")
    parser.add_argument("--json", action="store_true", help="输出机器可读统计量")
    parser.add_argument("--self-test", action="store_true", help="执行内置合成数据回归测试")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    if not args.jsonl:
        parser.error("请指定日志文件，或使用 --self-test")
    if not math.isfinite(args.start) or args.start < 0 or (
            args.end is not None and not (args.start < args.end < math.inf)):
        parser.error("时间窗口须满足 0 <= start < end，单位为秒")
    if args.true_dist is not None and (not valid_number(args.true_dist) or args.true_dist < 0):
        parser.error("水平距离必须是非负有限数")
    enu = None
    if args.true_enu is not None:
        try:
            enu = tuple(float(v) for v in args.true_enu.split(","))
        except ValueError:
            parser.error("请以 E,N,U 三个数输入真值")
        if len(enu) != 3 or not all(valid_number(v) for v in enu):
            parser.error("真值必须是三个有限数")
    try:
        with args.jsonl.open(encoding="utf-8-sig") as lines:
            report = evaluate(lines, args.true_dist, enu, args.start, args.end)
    except (OSError, UnicodeError) as exc:
        parser.error(str(exc))
    if args.json:
        print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    else:
        display(report)
    return 0 if report["unique_anchors"] else 1


if __name__ == "__main__":
    sys.exit(main())
