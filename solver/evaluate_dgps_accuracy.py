"""
Offline Dual-Phone Raw GNSS JSONL Replay & Positioning Accuracy Evaluator.

Usage:
  1. Replay recorded Android 10+ field logs (from Rover phone's gnss_logs/dgps_*.jsonl):
       python solver/evaluate_dgps_accuracy.py path/to/dgps_1734880000.jsonl --true-dist 2.000
  2. Run 30-trial Monte-Carlo statistical accuracy evaluation across hardware/environment regimes:
       python solver/evaluate_dgps_accuracy.py --self-test
"""
from __future__ import annotations
import argparse
import json
import math
import random
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


@dataclass
class AccuracySummary:
    name: str
    epochs: int
    rmse_2d_m: float
    cep50_m: float
    r95_m: float
    rmse_up_m: float
    grade: str


def classify_r95(r95_m: float) -> str:
    if r95_m <= 0.12:
        return "LEVEL 5 · 厘米级高精解 (CM_GRADE, R95<=12cm)"
    if r95_m <= 0.35:
        return "LEVEL 4 · 分米级载波解 (DM_HIGH, R95<=35cm)"
    if r95_m <= 0.90:
        return "LEVEL 3 · 亚米级平滑解 (SUB_METER, R95<=90cm)"
    if r95_m <= 2.50:
        return "LEVEL 2 · 米级伪距差分 (METER_DGPS, R95<=2.5m)"
    return "LEVEL 1 · 粗略单点/发散 (DEGRADED, R95>2.5m)"


def percentile(sorted_vals: List[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    pos = q * (len(sorted_vals) - 1)
    lo = int(math.floor(pos))
    hi = min(len(sorted_vals) - 1, lo + 1)
    frac = pos - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def enu_los(el_deg: float, az_deg: float) -> Tuple[float, float, float]:
    el = math.radians(el_deg)
    az = math.radians(az_deg)
    ce = math.cos(el)
    return (ce * math.sin(az), ce * math.cos(az), math.sin(el))


def solve_3x3(A: List[List[float]], b: List[float]) -> Optional[Tuple[float, float, float]]:
    m = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-11:
            return None
        m[col], m[piv] = m[piv], m[col]
        div = m[col][col]
        for j in range(col, 4):
            m[col][j] /= div
        for r in range(3):
            if r != col:
                f = m[r][col]
                for j in range(col, 4):
                    m[r][j] -= f * m[col][j]
    return (m[0][3], m[1][3], m[2][3])


class PythonDoubleDiffEvaluator:
    """Reference Hatch/Carrier-Smoothed Double-Difference + TDCP solver for recorded .jsonl logs."""

    def __init__(self, known_origin: Optional[Tuple[float, float, float]] = None):
        self.known_origin = known_origin
        self.bias_est: Dict[str, float] = {}
        self.bias_count: Dict[str, int] = {}
        self.pos = [0.0, 0.0, 0.0]
        self.initialized = False

    def step(self, base_ep: dict, rover_ep: dict) -> Optional[Tuple[float, float, float]]:
        dt = rover_ep["tow"] - base_ep["tow"]
        if abs(dt) > 2.0:
            return None

        base_map = {f'{o["band"]}:{o["svid"]}': o for o in base_ep["obs"] if o["el"] >= 15.0 and o["cn0"] >= 22.0}
        by_band: Dict[str, List[dict]] = {}
        for r in rover_ep["obs"]:
            if r["el"] < 15.0 or r["cn0"] < 22.0:
                continue
            key = f'{r["band"]}:{r["svid"]}'
            b = base_map.get(key)
            if not b:
                continue
            dop = b.get("dop", r.get("dop", 0.0))
            sd_pr = r["pr"] - (b["pr"] + dop * dt)
            adr_ok = (r["adr"] & 1) != 0 and (r["adr"] & 6) == 0 and (b["adr"] & 1) != 0 and (b["adr"] & 6) == 0
            sd_cp = (r["cp"] - (b["cp"] + dop * dt)) if adr_ok else 0.0
            los = enu_los(0.5 * (b["el"] + r["el"]), 0.5 * (b["az"] + r["az"]))
            is_l5 = "L5" in r["band"] or "B2A" in r["band"] or "E5A" in r["band"]
            by_band.setdefault(r["band"], []).append({
                "key": key, "sd_pr": sd_pr, "sd_cp": sd_cp, "adr_ok": adr_ok,
                "los": los, "el": r["el"], "cn0": min(b["cn0"], r["cn0"]), "l5": is_l5,
            })

        groups = [sorted(g, key=lambda s: -math.sin(math.radians(s["el"])) * (2.0 if s["adr_ok"] else 0.5))
                  for g in by_band.values() if len(g) >= 2]
        if not groups:
            return None

        # Known-origin fast ambiguity locking on first epoch if provided
        if not self.initialized and self.known_origin is not None:
            self.pos = list(self.known_origin)
            for g in groups:
                for s in g:
                    if s["adr_ok"]:
                        geom = -(s["los"][0] * self.pos[0] + s["los"][1] * self.pos[1] + s["los"][2] * self.pos[2])
                        self.bias_est[s["key"]] = s["sd_cp"] - geom
                        self.bias_count[s["key"]] = 100
            self.initialized = True
            return tuple(self.pos)  # type: ignore

        # Update carrier-smoothed Hatch ambiguity average & form weighted normal equations
        hth = [[1e-5 if r == c else 0.0 for c in range(3)] for r in range(3)]
        htz = [0.0, 0.0, 0.0]

        for g in groups:
            piv = g[0]
            for s in g[1:]:
                h = [-(s["los"][i] - piv["los"][i]) for i in range(3)]
                sin_el2 = math.sin(math.radians(max(15.0, s["el"]))) ** 2
                code_var = (1.3 ** 2 if s["l5"] else 3.5 ** 2) * 2.0 / sin_el2

                # Code observation
                z_code = s["sd_pr"] - piv["sd_pr"]
                w_code = 1.0 / code_var
                for r in range(3):
                    htz[r] += h[r] * w_code * z_code
                    for c in range(3):
                        hth[r][c] += h[r] * w_code * h[c]

                # Smoothed Carrier observation
                if s["adr_ok"] and piv["adr_ok"]:
                    for item in (piv, s):
                        k = item["key"]
                        raw_b = item["sd_cp"] - item["sd_pr"]
                        n_prev = self.bias_count.get(k, 0)
                        if n_prev == 0:
                            self.bias_est[k] = raw_b
                            self.bias_count[k] = 1
                        elif n_prev < 100:
                            n_new = n_prev + 1
                            self.bias_est[k] = ((n_prev * self.bias_est[k]) + raw_b) / n_new
                            self.bias_count[k] = n_new
                    dd_bias = self.bias_est[s["key"]] - self.bias_est[piv["key"]]
                    z_cp = (s["sd_cp"] - piv["sd_cp"]) - dd_bias
                    eff_n = min(self.bias_count[s["key"]], self.bias_count[piv["key"]])
                    cp_var = (0.01 ** 2) * 2.0 / sin_el2 + code_var / max(1, eff_n)
                    w_cp = 1.0 / cp_var
                    for r in range(3):
                        htz[r] += h[r] * w_cp * z_cp
                        for c in range(3):
                            hth[r][c] += h[r] * w_cp * h[c]
                else:
                    if not s["adr_ok"]:
                        self.bias_count.pop(s["key"], None)

        sol = solve_3x3(hth, htz)
        if sol is not None:
            self.pos = list(sol)
            self.initialized = True
        return sol


def run_monte_carlo_self_test(trials: int = 20) -> List[AccuracySummary]:
    rng = random.Random(9992026)
    sky = [
        ("GPS_L1", "GPS_L5", 3, 74.0, 25.0),
        ("GPS_L1", "GPS_L5", 8, 52.0, 85.0),
        ("GPS_L1", "GPS_L5", 14, 38.0, 155.0),
        ("GPS_L1", "GPS_L5", 21, 61.0, 230.0),
        ("GPS_L1", "GPS_L5", 27, 29.0, 305.0),
        ("BDS_B1I", "BDS_B2A", 6, 68.0, 50.0),
        ("BDS_B1I", "BDS_B2A", 11, 47.0, 122.0),
        ("BDS_B1I", "BDS_B2A", 19, 56.0, 198.0),
        ("BDS_B1I", "BDS_B2A", 25, 35.0, 268.0),
        ("BDS_B1I", None, 33, 24.0, 325.0),
    ]

    regimes = [
        ("1. 单频 L1 纯伪距差分 (无载波相位)", False, False, False),
        ("2. 双频 L1+L5 冷启动载波平滑差分 (无原点标定)", True, True, False),
        ("3. 双频 L1+L5 + 999ROBOT 导航原点 3s 快速标定", True, True, True),
    ]

    summaries: List[AccuracySummary] = []
    for title, use_l5, use_carrier, use_calib in regimes:
        errs_2d: List[float] = []
        errs_up: List[float] = []

        for _ in range(trials):
            hw_biases = {f"{b}:{sv}": rng.uniform(-30.0, 30.0) for b1, b5, sv, _, _ in sky for b in (b1, b5) if b}
            solver = PythonDoubleDiffEvaluator(known_origin=(0.0, 0.50, 0.0) if use_calib else None)

            for k in range(80):
                true_pos = (0.0, 0.50, 0.0) if k == 0 else (15.0 * math.sin(0.06 * k), 0.5 + 8.0 * math.cos(0.06 * k), 0.0)
                base_obs, rover_obs = [], []
                for b1, b5, sv, el, az in sky:
                    los = enu_los(el, az)
                    sin_el = math.sin(math.radians(el))
                    geom_delta = -(los[0] * true_pos[0] + los[1] * true_pos[1] + los[2] * true_pos[2])
                    bands = [b1] + ([b5] if (use_l5 and b5) else [])
                    for band in bands:
                        is_l5 = "L5" in band or "B2A" in band
                        c_sig = (0.95 if is_l5 else 2.85) / sin_el
                        p_sig = (0.0045 if is_l5 else 0.0060) / sin_el
                        r0 = 21500000.0
                        adr_flag = 1 if use_carrier else 0
                        base_obs.append({
                            "band": band, "svid": sv,
                            "pr": r0 + rng.gauss(0, c_sig),
                            "cp": r0 + rng.gauss(0, p_sig),
                            "adr": adr_flag, "dop": 250.0, "cn0": 41.0, "el": el, "az": az,
                        })
                        rover_obs.append({
                            "band": band, "svid": sv,
                            "pr": r0 + geom_delta + rng.gauss(0, c_sig),
                            "cp": r0 + geom_delta + hw_biases[f"{band}:{sv}"] + rng.gauss(0, p_sig),
                            "adr": adr_flag, "dop": 250.0, "cn0": 40.0, "el": el, "az": az,
                        })

                sol = solver.step({"tow": 1000.0 + k, "obs": base_obs}, {"tow": 1000.0 + k, "obs": rover_obs})
                if sol is not None and k >= 20:
                    errs_2d.append(math.hypot(sol[0] - true_pos[0], sol[1] - true_pos[1]))
                    errs_up.append(abs(sol[2] - true_pos[2]))

        errs_2d.sort()
        rmse_2d = math.sqrt(sum(e * e for e in errs_2d) / len(errs_2d))
        rmse_up = math.sqrt(sum(u * u for u in errs_up) / len(errs_up))
        cep50 = percentile(errs_2d, 0.50)
        r95 = percentile(errs_2d, 0.95)
        summaries.append(AccuracySummary(title, len(errs_2d), rmse_2d, cep50, r95, rmse_up, classify_r95(r95)))

    return summaries


def replay_jsonl(log_path: Path, true_dist_m: Optional[float]) -> None:
    lines = [json.loads(l) for l in log_path.read_text(encoding="utf-8").splitlines() if l.strip()]
    latest_base = None
    solver = PythonDoubleDiffEvaluator()
    dists: List[float] = []
    coords: List[Tuple[float, float, float]] = []

    for rec in lines:
        if rec.get("role") in ("base", "base_rx"):
            latest_base = rec
        elif rec.get("role") == "rover" and latest_base is not None:
            sol = solver.step(latest_base, rec)
            if sol is not None:
                coords.append(sol)
                dists.append(math.hypot(sol[0], sol[1]))

    print(f"Replayed {len(coords)} valid differential epochs from {log_path.name}")
    if coords and true_dist_m is not None:
        abs_err = sorted(abs(d - true_dist_m) for d in dists)
        rmse = math.sqrt(sum(e * e for e in abs_err) / len(abs_err))
        p50 = percentile(abs_err, 0.50)
        p95 = percentile(abs_err, 0.95)
        print(f"  True Dist = {true_dist_m:.3f} m | Mean = {sum(dists)/len(dists):.3f} m")
        print(f"  RMSE = {rmse*100:.1f} cm | P50 = {p50*100:.1f} cm | P95 = {p95*100:.1f} cm -> {classify_r95(p95)}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("jsonl", nargs="?", help="Recorded dgps_*.jsonl log file")
    ap.add_argument("--true-dist", type=float, default=None, help="Known tape-measure horizontal baseline in meters")
    ap.add_argument("--self-test", action="store_true", help="Run Monte-Carlo accuracy benchmark")
    args = ap.parse_args()

    if args.self_test or not args.jsonl:
        print("=== Python Monte-Carlo Dual-Phone DGPS Accuracy Benchmark (20 trials x 80 epochs) ===")
        results = run_monte_carlo_self_test()
        for r in results:
            print(
                f"  {r.name}\n"
                f"    样本={r.epochs} | 2D-RMSE={r.rmse_2d_m*100:5.1f} cm | "
                f"CEP50={r.cep50_m*100:5.1f} cm | R95={r.r95_m*100:5.1f} cm | "
                f"高程RMSE={r.rmse_up_m*100:5.1f} cm -> {r.grade}"
            )
        assert results[-1].r95_m < 0.08, f"Expected calibrated carrier R95 < 8 cm, got {results[-1].r95_m}"
    else:
        replay_jsonl(Path(args.jsonl), args.true_dist)


if __name__ == "__main__":
    main()
