"""Evaluate sampled local VIO poses. Times are seconds from the first timestamped VIO row."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics

MEASURED = {"TRACK", "LOOP", "RELOCALIZED"}
NO_FIX = {"INIT", "LOST", "VERIFY"}
GAP_NS = 750_000_000


def finite(x):
    return type(x) in (float, int) and -1e10 < x < 1e10


def evaluate(lines, true_xy=None, start=0., end=None):
    if not finite(start) or start < 0 or (end is not None and (not finite(end) or end <= start)):
        raise ValueError("时间范围须满足 0 ≤ start < end")
    if true_xy is not None and (len(true_xy) != 2 or not all(map(finite, true_xy))):
        raise ValueError("真值需为有限的本地 X,Y 坐标")
    t0 = last = None
    previous = None
    point = first = final = None
    maps, counts = set(), Counter()
    errors = []
    path = 0.
    measured = segments = bad = stale = gaps = resets = loops = relocks = confirmed = 0
    waiting = False
    for line in lines:
        if not line.strip():
            continue
        try:
            r = json.loads(line)
            if not isinstance(r, dict):
                raise ValueError()
        except (ValueError, RecursionError):
            bad += 1
            point = None
            continue
        if r.get("role") != "vio":
            continue
        ns = r.get("elapsed_ns")
        if type(ns) is not int or not (0 < ns < 2**63):
            bad += 1
            point = None
            continue
        if t0 is None:
            t0 = ns
        if last is not None and ns <= last:
            stale += 1
            continue
        last = ns
        t = (ns - t0) / 1e9
        if t < start or (end is not None and t >= end):
            continue
        state, name = r.get("state"), r.get("map")
        a, b = r.get("loops"), r.get("relocks")
        xy = r.get("x"), r.get("y")
        if (not isinstance(state, str) or state not in MEASURED | NO_FIX | {"COAST"}
                or not isinstance(name, str) or not name.strip()
                or r.get("measured") is not (state in MEASURED)
                or any(type(v) is not int or not 0 <= v < 2**31 for v in (a, b))
                or (state not in NO_FIX and not all(map(finite, xy)))):
            bad += 1
            point = None
            continue
        counts[state] += 1
        new = previous is None or name != previous[0] or a < previous[2] or b < previous[3]
        if new:
            # A late recording starts with a counter baseline, not a burst of historic events.
            resets += int(previous is not None)
            waiting = False
            point = None
            dl, dr = int(state == "LOOP" and a > 0), int(state == "RELOCALIZED" and b > 0)
        else:
            dl, dr = a - previous[2], b - previous[3]
            if ns - previous[1] > GAP_NS:
                gaps += 1
                point = None
        previous = name, ns, a, b
        loops += dl
        relocks += dr
        if dr or state == "RELOCALIZED":
            confirmed += int(waiting and dr > 0)
            point = None
            waiting = False
        if state not in MEASURED:
            point = None
            if state in ("LOST", "VERIFY"):
                waiting = True
            continue
        measured += 1
        waiting = False
        maps.add(name)
        if first is None:
            first = xy
        final = xy
        if point is None:
            segments += 1
        else:
            path += math.dist(point, xy)
        point = xy
        if true_xy is not None:
            errors.append(math.dist(xy, true_xy))

    n = sum(counts.values())
    if not n:
        raise ValueError("所选区间没有有效的 VIO 快照")
    if true_xy is not None and len(maps) > 1:
        raise ValueError("静止点真值不能跨地图使用，请缩小时间区间")
    report = dict(samples=n, states=dict(counts), measured_count=measured,
                  measured_fraction=measured/n, coast_fraction=counts["COAST"]/n,
                  lost_fraction=counts["LOST"]/n, no_fix_fraction=sum(counts[k] for k in NO_FIX)/n,
                  measured_maps=sorted(maps), measured_segments=segments, measured_path_m=path,
                  first_last_m=math.dist(first, final) if len(maps)==1 and measured>=2 else None,
                  loops=loops, relocks=relocks, observed_recoveries=confirmed,
                  counter_or_map_resets=resets, gaps=gaps, invalid_rows=bad, nonincreasing_rows=stale)
    if errors:
        errors.sort()
        report["stationary"] = dict(true_xy=list(true_xy), count=len(errors),
                                    rmse_m=math.sqrt(statistics.fmean(e*e for e in errors)),
                                    p50_m=statistics.median(errors),
                                    p95_m=errors[math.ceil(.95*len(errors))-1], max_m=errors[-1])
    return report


def show(r):
    print(f"快照 {r['samples']}   实测 {r['measured_fraction']:.1%}   惯推 {r['coast_fraction']:.1%}"
          f"   失跟 {r['lost_fraction']:.1%}   无解合计 {r['no_fix_fraction']:.1%}")
    offset = '不可比' if r['first_last_m'] is None else f"{r['first_last_m']:.3f} m"
    print(f"实测段 {r['measured_segments']}   段内路程合计 {r['measured_path_m']:.3f} m   首末直距 {offset}")
    print(f"回环 {r['loops']}   重定位 {r['relocks']}   有失跟或候选记录的恢复 {r['observed_recoveries']}")
    print(f"长间隔 {r['gaps']}   切图或计数重置 {r['counter_or_map_resets']}"
          f"   异常行 {r['invalid_rows']}   重复或乱序 {r['nonincreasing_rows']}")
    if "stationary" in r:
        s = r["stationary"]
        print(f"静止点 {s['count']} 次   RMSE {s['rmse_m']:.4f} m   P50 {s['p50_m']:.4f} m"
              f"   P95 {s['p95_m']:.4f} m   最大 {s['max_m']:.4f} m")
    if not r["measured_count"]:
        print("没有视觉有效测量，无法计算定位误差。")


def self_test():
    def row(i, state="TRACK", x=0, b=7, a=3, name="A"):
        return json.dumps(dict(role="vio", elapsed_ns=1000000000+i*250000000,
                               state=state, measured=state in MEASURED, x=x, y=0,
                               loops=a, relocks=b, map=name))

    lines = [row(0,"INIT"),row(1),row(1,x=99),row(2,x=1),row(3,"COAST",40),
             row(4,"LOST"),row(5,"VERIFY"),row(6,x=10,b=8),row(7,x=11,b=8,a=5),
             row(8,x=22,b=9,a=5),row(13,x=31,b=9,a=5)]
    r = evaluate(lines)
    assert (r["samples"],r["measured_count"],r["measured_segments"]) == (10,6,4)
    assert r["lost_fraction"] == .1 and r["no_fix_fraction"] == .3 and r["coast_fraction"] == .1
    assert r["first_last_m"] == 31 and r["measured_path_m"] == 2 and r["gaps"] == 1
    assert (r["loops"],r["relocks"],r["observed_recoveries"]) == (2,2,1)
    s = evaluate(lines,(0,0),.25,1.25)["stationary"]
    assert s["count"]==2 and s["p95_m"]==1 and abs(s["rmse_m"]-math.sqrt(.5))<1e-9
    other = lines+[row(14,x=50,b=0),row(15,x=40,name="B")]
    m = evaluate(other)
    assert m["counter_or_map_resets"]==2 and m["first_last_m"] is None and m["measured_path_m"]==2
    assert "stationary" not in evaluate([row(0,"LOST")],(0,0))
    assert evaluate([row(0),row(1,x=math.nan),row(2,x=1),"{" ])["measured_path_m"]==0
    assert evaluate([row(0,"RELOCALIZED")])["relocks"]==1
    mixed = evaluate(['{"role":"fusion"}',row(0),row(2,x=1),row(1,x=60),row(3,x=2)])
    assert mixed["measured_path_m"]==2 and mixed["nonincreasing_rows"]==1 and mixed["samples"]==3
    for data in [other,[],['{"role":"fusion"}']]:
        try:
            evaluate(data,(0,0))
            raise AssertionError("bad interval accepted")
        except ValueError:
            pass
    print("PASS  VIO 快照、分段里程、时间筛选、切图、重定位计数、静止点误差及异常输入")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path)
    parser.add_argument("--start", type=float, default=0.)
    parser.add_argument("--end", type=float)
    parser.add_argument("--true-xy", metavar="X,Y")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
    elif args.log is None:
        parser.error("请指定流动站 JSONL 文件")
    else:
        try:
            truth = None if args.true_xy is None else tuple(map(float,args.true_xy.split(",")))
            with args.log.open(encoding="utf-8-sig") as log:
                report = evaluate(log,truth,args.start,args.end)
            if args.json:
                print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
            else:
                show(report)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
