"""
999ROBOT 3-Minute Zero-Instrument Rapid Accuracy Measurement Tool (O-A-B Tape & Loop Protocol).

Eliminates magnetic compass / True-North alignment error by computing rotation-invariant 2D chord
distances between stationary epochs at Mark O (start), Mark A (tape-measure distance L, e.g. 2.000 m),
and Mark O_end (loop-closure return after driving an indoor/outdoor loop O -> A -> B -> O).

Usage:
  1. Run built-in demonstration & self-verification:
       python solver/rapid_accuracy_test.py --demo
  2. Evaluate from 3 recorded coordinate CSV/JSON snapshots or manual ENU readings:
       python solver/rapid_accuracy_test.py --o 0.002,0.498 --a 1.205,2.094 --end -0.009,0.506 --tape 2.000 --path 16.5
"""
from __future__ import annotations
import argparse
import math
from typing import List, Tuple


def grade_composite(err_95_m: float) -> Tuple[str, str]:
    if err_95_m <= 0.05:
        return ("S级 · 精密厘米级 (<=5cm)", "可放行：自动充电桩精准对接、窄门通行、精密巡检")
    if err_95_m <= 0.12:
        return ("A级 · 标准厘米级 (<=12cm)", "可放行：园区/庭院高精度轨迹跟踪与定点作业")
    if err_95_m <= 0.35:
        return ("B级 · 分米级可用 (<=35cm)", "可放行：一般户外草坪航点巡航（接近障碍需开启视觉避障）")
    if err_95_m <= 0.90:
        return ("C级 · 亚米级粗导 (<=90cm)", "受限：仅限开阔区粗导航，禁止自动返航插桩")
    return ("D级 · 不合格 (>90cm)", "禁行：请检查开发者选项“强制全面GNSS测量”或接地板遮挡")


def evaluate_oab_rapid_test(
    o_samples: List[Tuple[float, float]],
    a_samples: List[Tuple[float, float]],
    end_samples: List[Tuple[float, float]],
    true_tape_m: float = 2.000,
    total_loop_path_m: float = 15.0,
) -> dict:
    def mean2(pts: List[Tuple[float, float]]) -> Tuple[float, float]:
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    def std2(pts: List[Tuple[float, float]], m: Tuple[float, float]) -> float:
        if len(pts) < 2:
            return 0.0
        v = sum((p[0] - m[0]) ** 2 + (p[1] - m[1]) ** 2 for p in pts) / (len(pts) - 1)
        return math.sqrt(v)

    mo = mean2(o_samples)
    ma = mean2(a_samples)
    me = mean2(end_samples)

    jitter_m = std2(o_samples, mo)
    measured_chord_m = math.hypot(ma[0] - mo[0], ma[1] - mo[1])
    chord_err_m = measured_chord_m - true_tape_m
    loop_closure_m = math.hypot(me[0] - mo[0], me[1] - mo[1])
    drift_pct = (loop_closure_m / total_loop_path_m * 100.0) if total_loop_path_m > 0 else 0.0

    composite_m = max(2.0 * jitter_m, abs(chord_err_m), loop_closure_m)
    grade, advice = grade_composite(composite_m)

    return {
        "static_jitter_cm": round(jitter_m * 100.0, 2),
        "true_tape_m": round(true_tape_m, 3),
        "measured_chord_m": round(measured_chord_m, 4),
        "chord_error_cm": round(chord_err_m * 100.0, 2),
        "loop_closure_cm": round(loop_closure_m * 100.0, 2),
        "drift_ratio_pct": round(drift_pct, 3),
        "composite_95_cm": round(composite_m * 100.0, 2),
        "grade": grade,
        "advice": advice,
    }


def parse_xy(s: str) -> List[Tuple[float, float]]:
    parts = [float(x.strip()) for x in s.split(",")]
    return [(parts[0], parts[1])]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true", help="Run built-in outdoor + indoor O-A-B rapid test verification")
    ap.add_argument("--o", type=str, default="", help="Start mark O (E,N meters)")
    ap.add_argument("--a", type=str, default="", help="Tape mark A (E,N meters)")
    ap.add_argument("--end", type=str, default="", help="Loop return mark O_end (E,N meters)")
    ap.add_argument("--tape", type=float, default=2.000, help="True tape-measure O->A chord length in meters")
    ap.add_argument("--path", type=float, default=16.0, help="Approximate total loop travel distance in meters")
    args = ap.parse_args()

    if args.o and args.a and args.end:
        rep = evaluate_oab_rapid_test(parse_xy(args.o), parse_xy(args.a), parse_xy(args.end), args.tape, args.path)
        print("=== 999ROBOT 3分钟 O-A-B 快速精度评定结果 ===")
        for k, v in rep.items():
            print(f"  {k}: {v}")
        return

    # Built-in verification for both Outdoor Dual-Phone DGPS and Indoor VIO+Tag regimes
    theta = math.radians(37.0)  # Arbitrary 37-deg tape direction (no compass alignment needed!)
    o_pts = [(0.004 * math.sin(i), 0.500 + 0.004 * math.cos(i)) for i in range(15)]
    a_pts = [(2.006 * math.sin(theta) + 0.005 * math.cos(i),
              0.500 + 2.006 * math.cos(theta) + 0.005 * math.sin(i)) for i in range(10)]
    end_pts = [(-0.008 + 0.003 * math.sin(i), 0.509 + 0.003 * math.cos(i)) for i in range(8)]

    rep = evaluate_oab_rapid_test(o_pts, a_pts, end_pts, true_tape_m=2.000, total_loop_path_m=18.4)
    print("=== 999ROBOT 3分钟 O-A-B 快速测精法演示与自检 ===")
    print(f"  1. 起点 O 静态噪底 (30s): {rep['static_jitter_cm']:.2f} cm")
    print(f"  2. 点 O->A 免罗盘卷尺弦长 (真值 {rep['true_tape_m']:.3f}m vs 实测 {rep['measured_chord_m']:.3f}m): 误差 {rep['chord_error_cm']:+.2f} cm")
    print(f"  3. 动态跑圈闭环归零 (行程 18.4m): 归零残差 {rep['loop_closure_cm']:.2f} cm (漂移率 {rep['drift_ratio_pct']:.3f}%)")
    print(f"  -> 综合 95% 指标: {rep['composite_95_cm']:.2f} cm | 等级: {rep['grade']}")
    print(f"  -> 作业放行建议: {rep['advice']}")
    assert rep["composite_95_cm"] < 5.0


if __name__ == "__main__":
    main()
