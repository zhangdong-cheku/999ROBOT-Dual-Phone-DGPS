"""Small offline OSM backgrounds. Render way geometries locally, never scrape map tiles."""
import argparse
import json
import math
import tempfile
from pathlib import Path
from urllib import request, parse, error

from PIL import Image, ImageDraw, ImageFont
from prepare_site_map import build, require, number, validate

CREDIT = "© OpenStreetMap contributors · ODbL · https://www.openstreetmap.org/copyright"
MAX_BYTES = 32 * 1024 * 1024


def scales(lat):
    phi = math.radians(lat)
    w = 1 - .00669437999014 * math.sin(phi)**2
    return (math.radians(6378137 * math.cos(phi) / math.sqrt(w)),
            math.radians(6335439.327 / w**1.5))


def query(lon, lat, half):
    """A single small, user-initiated vector query. No automatic retries."""
    east, north = scales(lat)
    dx, dy = half / east, half / north
    require(abs(lon)+dx < 180, "跨日期变更线请分区处理")
    bbox = f"{lat-dy:.7f},{lon-dx:.7f},{lat+dy:.7f},{lon+dx:.7f}"
    q = ('[out:json][timeout:20];way[~"^(highway|building|waterway|natural|landuse|leisure|railway|water)$"~"."]'
         f'({bbox});out geom;')
    url = "https://overpass-api.de/api/interpreter?" + parse.urlencode({"data": q})
    req = request.Request(url, headers={"User-Agent": "999ROBOT-DualPhone-DGPS/2.1 (offline vector map tool)"})
    with request.urlopen(req, timeout=40) as response:
        return response.read(MAX_BYTES + 1)


def render(data, lon, lat, side, mpp):
    require(isinstance(data, dict) and isinstance(data.get("elements"), list)
            and not data.get("remark"), "请输入完整的 Overpass out geom JSON，或使用 pbf_region.py 的输出")
    east, north = scales(lat)
    def project(node):
        x = number(node["lon"], "经度", -180, 180)
        y = number(node["lat"], "纬度", -90, 90)
        return (round(side/2 + math.remainder(x-lon, 360)*east/mpp - .5),
                round(side/2 - (y-lat)*north/mpp - .5))

    # Z-order is for visual context only. Neither strokes nor widths create route constraints.
    fills, lines, labels, lakes = [], [], [], []
    major = {"motorway", "trunk", "primary", "secondary", "tertiary"}
    paths = {"footway", "steps", "pedestrian", "path", "cycleway", "bridleway"}
    for way in data["elements"]:
        if way.get("type") != "way" or len(way.get("geometry", [])) < 2:
            continue
        t = way.get("tags", {})
        points = [project(p) for p in way["geometry"]]
        xs, ys = zip(*points)
        if min(xs) >= side or max(xs) < 0 or min(ys) >= side or max(ys) < 0:
            continue
        closed = len(points) >= 4 and points[0] == points[-1]
        if closed:
            if t.get("building") not in (None, "no"):
                fills.append((3, points, "#d0d6db", "#a0adb6"))
            elif t.get("natural") == "water" or "water" in t or t.get("waterway") == "riverbank":
                lakes.append((points, [[project(n) for n in ring] for ring in way.get("holes", [])]))
            elif t.get("natural") in ("wood", "scrub", "grassland") or "leisure" in t or t.get("landuse") in (
                    "forest", "orchard", "meadow", "grass", "village_green", "recreation_ground"):
                fills.append((1, points, "#c4e1c9", "#a7d4ae"))
            elif "landuse" in t:
                fills.append((0, points, "#e8e8e1", "#dee0da"))
        if t.get("waterway") in ("stream", "canal", "river", "ditch"):
            lines.append((0, points, 4, "#90c9de", "#a9d7e9"))
        if "railway" in t:
            lines.append((1, points, 2, "#9699a0", "#ececef"))
        road = t.get("highway")
        if road:
            if t.get("tunnel") in ("yes", "building_passage", "covered"):
                style = (0, points, 5, "#99afbb", "#e5edf2")
            elif road in major:
                style = (4, points, 8, "#dda25b", "#ffdf9c")
            elif road in paths:
                style = (2, points, 1.3, "#ba8c76", "#f8dfcb")
            else:
                style = (3, points, 4.3, "#b4bdc5", "#ffffff")
            lines.append(style)
            text = t.get("name:zh") or t.get("name")
            if text and len(text) <= 28:
                mid = points[len(points)//2] if len(points)>2 else (
                    (points[0][0]+points[1][0])//2, (points[0][1]+points[1][1])//2)
                labels.append((road in major, text, mid))
    require(fills or lines or lakes, "选区没有可显示的道路、建筑或地物，请核对坐标和数据覆盖范围")
    image = Image.new("RGB", (side, side), "#f5f4ee")
    draw = ImageDraw.Draw(image)
    for exterior, holes in lakes:
        draw.polygon(exterior, fill="#a9d7e9", outline="#8bc8df", width=max(1, round(.35/mpp)))
        for hole in holes:
            if len(hole)>=4:
                draw.polygon(hole, fill="#f5f4ee", outline="#8bc8df")
    for _, points, fill, outline in sorted(fills, key=lambda f: f[0]):
        draw.polygon(points, fill=fill, outline=outline, width=max(1, round(.30/mpp)))
    for z in range(5):
        for border in (True, False):
            for layer, points, meters, edge, color in lines:
                if layer == z:
                    draw.line(points, fill=edge if border else color, joint="curve",
                              width=max(1, round(meters/mpp))+(max(2,round(.85/mpp)) if border else 0))
    text_size = max(12, side//85)
    font = None
    for name in ("msyh.ttc", "NotoSansCJK-Regular.ttc", "DejaVuSans.ttf"):
        try:
            font = ImageFont.truetype(name, text_size)
            break
        except OSError:
            pass
    used, names = [], set()
    if font:
        for _, text, mid in sorted(labels, key=lambda f: not f[0]):
            if len(used) >= 45 or text in names or (not text.isascii() and name=="DejaVuSans.ttf"):
                continue
            a,b,c,d = draw.textbbox(mid, text, font=font, anchor="mm")
            pad = int(text_size*1.4)
            if a<pad or b<pad or c>side-pad or d>side-pad or any(
                    a<r+pad and c>l-pad and b<bottom+pad and d>top-pad for l,top,r,bottom in used):
                continue
            used.append((a,b,c,d))
            names.add(text)
            draw.text(mid, text, anchor="mm", fill="#29475d", stroke_width=max(1,text_size//9),
                      stroke_fill="white", font=font)
    print(f"OSM  {len(lakes)} 个水面，{len(fills)} 个面，{len(lines)} 条线，{len(used)} 个名称")
    return image


def make(a):
    number(a.lon, "经度", -180, 180)
    number(a.lat, "纬度", -85, 85)
    number(a.half, "图幅半宽", 10, 1000)
    require(a.output.suffix.lower()==".zip" and (not a.input or a.input.resolve()!=a.output.resolve()),
            "请指定独立的 ZIP 输出文件")
    d = {"version": 1, "name": a.name, "demo": a.demo, "width": a.pixels, "height": a.pixels,
         "baseX": a.pixels/2, "baseY": a.pixels/2, "mpp": 2*a.half/a.pixels,
         "origin": [a.lon, a.lat], "sigma": 10, "routes": [], "attribution": CREDIT}
    validate(d)
    if a.input:
        require(a.input.stat().st_size <= MAX_BYTES, "本地文件过大，请裁小范围")
        raw = a.input.read_bytes()
    else:
        raw = query(a.lon, a.lat, a.half)
    require(len(raw) <= MAX_BYTES, "超过 32 MiB，请缩小范围")
    data = json.loads(raw.decode("utf-8-sig"))
    image = render(data, a.lon, a.lat, a.pixels, d["mpp"])
    if a.save_json:
        require(a.save_json.suffix.lower()==".json", "请指定 .json 文件")
        with a.save_json.open("xb") as f:
            f.write(raw)
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        path = directory/"map.json"
        path.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
        image.save(directory/"osm.png")
        build(argparse.Namespace(config=path,image=directory/"osm.png",geojson=None,
                                 demo=False,output=a.output))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--lon", type=float, required=True)
    p.add_argument("--lat", type=float, required=True)
    p.add_argument("--half", type=float, default=250, help="图幅半宽，米")
    p.add_argument("--pixels", type=int, choices=[1024,2048,4096], default=2048)
    p.add_argument("--input", type=Path, help="本地 Overpass out geom JSON，填入后不发网络请求")
    p.add_argument("--save-json", type=Path, help="另存原始查询响应到新文件")
    p.add_argument("--demo", action="store_true", help="示例预览，不显示现场位置")
    p.add_argument("--name", default="OpenStreetMap 离线参考")
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    try:
        make(args)
    except (error.URLError,TimeoutError) as ex:
        p.error(f"公开查询失败，未替换地图。稍后再试或使用 --input 读取 PBF 转换结果。{ex}")
    except (ValueError, OSError, RuntimeError, KeyError, AttributeError, TypeError, RecursionError) as ex:
        p.error(str(ex))


if __name__ == "__main__":
    main()
