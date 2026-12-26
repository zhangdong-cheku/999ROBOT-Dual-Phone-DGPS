"""Extract tagged ways from a local Geofabrik .osm.pbf as Overpass-style JSON.
No requests, implicit origin selection or automatic route constraints.
Requires the optional package osmium >=4.0.
"""
import argparse
import json
import math
from pathlib import Path


def region(path, lon, lat, half):
    import osmium
    if not (-180 < lon < 180 and -85 <= lat <= 85 and 10 <= half <= 5000):
        raise ValueError("请核对中心经纬度及区域半宽 10～5000 m")
    margin = half * 1.02 / 110000
    span = margin / math.cos(math.radians(abs(lat) + margin))
    if abs(lon) + span >= 180:
        raise ValueError("请将跨日期变更线的区域拆开")
    tags = {"highway", "building", "waterway", "natural", "landuse", "leisure", "railway", "amenity", "water"}
    found = []
    points = 0
    stream = (osmium.FileProcessor(str(path)).with_locations()
              .with_areas(osmium.filter.TagFilter(("natural", "water")))
              .with_filter(osmium.filter.EntityFilter(osmium.osm.WAY | osmium.osm.AREA))
              .with_filter(osmium.filter.KeyFilter(*tags)))
    for way in stream:
        # A reservoir/lake can be a multipolygon. Keep only rings whose
        # bounding boxes overlap the window, including islands as holes.
        if way.is_area():
            if way.from_way() or way.tags.get("natural") != "water":
                continue
            for ring in way.outer_rings():
                coords = [(ref.lon, ref.lat) for ref in ring]
                if len(coords) < 4:
                    continue
                xs, ys = zip(*coords)
                if max(xs)<lon-span or min(xs)>lon+span or max(ys)<lat-margin or min(ys)>lat+margin:
                    continue
                holes = [[{"lon": n.lon, "lat": n.lat} for n in h] for h in way.inner_rings(ring)]
                points += len(coords)+sum(len(h) for h in holes)
                if points > 350000 or len(found) >= 30000:
                    raise ValueError("水域边界过大，请使用裁剪过的区域文件")
                found.append({"type":"way", "id":-way.orig_id(), "tags":dict(way.tags),
                              "geometry":[{"lon":x,"lat":y} for x,y in coords], "holes":holes})
            continue
        try:
            coords = [(ref.lon, ref.lat) for ref in way.nodes]
        except osmium.InvalidLocationError:
            continue
        if len(coords) < 2:
            continue
        xs, ys = zip(*coords)
        if (max(xs) < lon-span or min(xs) > lon+span or max(ys) < lat-margin or min(ys) > lat+margin):
            continue
        points += len(coords)
        if points > 350000 or len(found) >= 30000:
            raise ValueError("区域过大，请减少 --half")
        found.append({"type": "way", "id": way.id, "tags": dict(way.tags),
                      "geometry": [{"lon": x, "lat": y} for x, y in coords]})
    if not found:
        raise ValueError("本区域无有效要素，请检查 PBF 覆盖范围与坐标")
    return {"version": 0.6, "generator": "999ROBOT offline PBF extractor",
            "osm3s": {"timestamp_osm_base": stream.header.get("osmosis_replication_timestamp"),
                      "copyright": "© OpenStreetMap contributors, ODbL https://www.openstreetmap.org/copyright"},
            "elements": found}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("pbf", type=Path)
    p.add_argument("--lon", type=float, required=True)
    p.add_argument("--lat", type=float, required=True)
    p.add_argument("--half", type=float, default=250, help="半宽，米")
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    try:
        if args.output.suffix.lower() != ".json":
            p.error("请使用 .json 后缀")
        data = region(args.pbf, args.lon, args.lat, args.half)
        body = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
        with args.output.open("x", encoding="utf-8") as out:
            out.write(body)
        print(f"{len(data['elements'])} ways  {data['osm3s']['timestamp_osm_base']}  {args.output}")
    except ImportError:
        p.error("请先运行 python -m pip install 'osmium>=4'")
    except (OSError, ValueError, RuntimeError) as ex:
        p.error(str(ex))


if __name__ == "__main__":
    main()
