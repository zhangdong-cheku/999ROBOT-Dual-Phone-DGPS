"""Pack a north-up image and surveyed ENU routes for 999ROBOT, or verify the resulting ZIP."""

import argparse
from io import BytesIO
import json
import math
import os
from pathlib import Path
import tempfile
import zipfile

from PIL import Image, ImageDraw, ImageFont

TILE = 256
MAX_PACK = 256 * 1024 * 1024
DEMO_CONFIG = Path(__file__).resolve().parents[1] / "maps" / "demo_config.json"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def number(value, label, low, high):
    require(type(value) in (float, int) and low <= value <= high, f"{label} 须在 {low}～{high} 之间")
    return value


def label(value, size):
    require(isinstance(value, str) and value.strip()
            and len(value.encode("utf-16-le")) <= 2 * size
            and not any(ord(c) < 32 or ord(c) == 127 for c in value),
            f"名称或 ID 必须是非空文本，最多 {size} 个字符且不含控制字符")
    return value


def pair(point, key, x_limit, y_limit):
    require(isinstance(point, list) and len(point) == 2, f"{key} 应包含两个数值")
    return (number(point[0], key, -x_limit, x_limit),
            number(point[1], key, -y_limit, y_limit))


def validate(d):
    require(isinstance(d, dict) and type(d.get("version")) is int and d["version"] == 1,
            "仅支持 version=1")
    fields = {"version", "name", "demo", "width", "height", "mpp", "baseX", "baseY",
              "sigma", "origin", "routes", "attribution"}
    if "attribution" in d:
        label(d["attribution"], 300)
    require(d.keys() <= fields, f"不支持配置字段 {sorted(d.keys()-fields)}")
    label(d.get("name"), 96)
    require(type(d.get("demo")) is bool, "请明确填写 demo 布尔值")
    for k in ("width", "height"):
        require(type(d.get(k)) is int and 1 <= d[k] <= 65536, f"{k} 应为 1～65536 的像素整数")
    mpp = number(d.get("mpp"), "mpp", .001, 100)
    number(d.get("sigma"), "sigma", .01, 100)
    bx = number(d.get("baseX"), "baseX", 0, d["width"])
    by = number(d.get("baseY"), "baseY", 0, d["height"])
    require(bx < d["width"] and by < d["height"], "基站超出图幅")
    if "origin" in d:
        pair(d["origin"], "origin", 180, 85)
    routes = d.get("routes")
    require(isinstance(routes, list) and len(routes) <= 256, "routes 应为数组且不超过 256 条")
    seen, segments = set(), 0
    for r in routes:
        require(isinstance(r, dict) and r.keys() == {"id", "width", "points"},
                "路线仅包含 id、width、points")
        rid = label(r.get("id"), 64)
        require(rid not in seen, f"路线 ID 重复 {rid}")
        seen.add(rid)
        number(r.get("width"), rid + ".width", .1, 50)
        points = r.get("points")
        require(isinstance(points, list) and len(points) >= 2, f"{rid} 至少需要两个顶点")
        segments += len(points) - 1
        require(segments <= 4096, "总线段数不能超过 4096")
        prev = None
        for i, p in enumerate(points):
            key = f"{rid}.points[{i}]"
            e, n = pair(p, key, 5000, 5000)
            require(math.hypot(e, n) <= 5000 and 0 <= bx + e/mpp < d["width"]
                    and 0 <= by - n/mpp < d["height"], f"{key} 超出图幅或基站 5 km 半径")
            require(prev is None or math.hypot(e - prev[0], n - prev[1]) > .001,
                    f"{key} 与上一顶点过近")
            prev = p


def import_routes(d, data):
    """First-order WGS84 tangent scale, paired with SiteMap.wgs84."""
    require("origin" in d, "使用 GeoJSON 前请填写已测基站 origin=[经度,纬度]")
    lon0, lat0 = d["origin"]
    phi = math.radians(lat0)
    w = 1 - .00669437999014 * math.sin(phi)**2
    east_scale = 6378137 * math.cos(phi) / math.sqrt(w)
    north_scale = 6335439.327 / w**1.5
    require(isinstance(data, dict) and data.get("type") == "FeatureCollection"
            and isinstance(data.get("features"), list) and data["features"],
            "GeoJSON 需要非空 FeatureCollection")
    require("crs" not in data, "请先将 GeoJSON 转到 RFC 7946 WGS84 经纬度，去除 crs 字段")
    for i, f in enumerate(data["features"]):
        require(isinstance(f, dict) and f.get("type") == "Feature", f"第 {i+1} 条记录应为 Feature")
        g, props = f.get("geometry"), f.get("properties")
        require(isinstance(g, dict) and g.get("type") == "LineString"
                and isinstance(g.get("coordinates"), list), "仅支持 LineString 路线")
        require(isinstance(props, dict), "路线缺少 properties")
        ident = props.get("id", f.get("id"))
        if type(ident) is int:
            ident = str(ident)
        points = []
        for coord in g["coordinates"]:
            require(isinstance(coord, list) and len(coord) in (2, 3), "坐标需要经度、纬度及可选高程")
            lon, lat = pair(coord[:2], "WGS84", 180, 90)
            e = math.radians(math.remainder(lon - lon0, 360)) * east_scale
            n = math.radians(lat - lat0) * north_scale
            points.append([e, n])
        d["routes"].append({"id": ident, "width": props.get("width"), "points": points})
    validate(d)


def schematic(d):
    """Metric test layout. Never permit this drawing to be labeled as a surveyed site."""
    require(d == json.loads(DEMO_CONFIG.read_text(encoding="utf-8-sig")) and d["demo"]
            and "origin" not in d and (d["width"], d["height"], d["mpp"], d["baseX"], d["baseY"])
            == (4096, 3072, .01, 2048, 1536), "--demo 仅适用于内置 demo_config.json")
    image = Image.new("RGB", (4096, 3072), "#edf4f5")
    draw = ImageDraw.Draw(image)
    ink, teal, muted, orange = "#163347", "#146b70", "#607e89", "#cd622b"
    fonts = {}

    def xy(e, n):
        return round(d["baseX"] + e/d["mpp"]), round(d["baseY"] - n/d["mpp"])

    def line(points, color, size=4):
        draw.line([xy(*p) for p in points], fill=color, width=size, joint="curve")

    def box(w, s, e, n, color, border=None, size=4):
        draw.rectangle([xy(w, n), xy(e, s)], fill=color, outline=border, width=size)

    def text(e, n, value, size, color=ink, anchor="mm"):
        if size not in fonts:
            for name in ("segoeuib.ttf", "DejaVuSans-Bold.ttf"):
                try:
                    fonts[size] = ImageFont.truetype(name, size)
                    break
                except OSError:
                    pass
            else:
                fonts[size] = ImageFont.load_default(size=size)
        draw.text(xy(e, n), value, font=fonts[size], fill=color, anchor=anchor)

    # The fine grid remains legible after zooming, while 5 m lines survive downsampling.
    for i in range(-20, 21):
        for axis in ([(i, -16), (i, 16)], [(-21, i), (21, i)]):
            line(axis, "#c9dadd" if i % 5 == 0 else "#dce8eb", 3 if i % 5 == 0 else 1)
    box(-20.48, 12.85, 20.48, 15.36, ink)
    text(-19.3, 14.15, "999ROBOT", 109, "#ffffff", "lm")
    text(-12.3, 14.07, "TEST FLOOR    /    DEMO", 80, "#9be2d9", "lm")
    text(19.25, 14.1, "40.96 x 30.72 m", 65, "#ffffff", "rm")
    for i in range(-15, 16, 5):
        text(i, 12.32, f"{i:+} E" if i else "0 E", 39, muted)
    for i in range(-10, 11, 5):
        text(-18.6, i, f"{i:+} N" if i else "0 N", 39, muted)
    # Four synthetic work areas leave the route corridors and crossing unobstructed.
    for name, x, y, w, h, accent in [
            ("A", -14, 4, 15, 5, teal), ("B", 5, 4, 9, 5, muted),
            ("C", -14, -9, 12, 9, muted), ("D", 5, -9, 9, 9, teal)]:
        box(x+.12, y-.12, x+w+.12, y+h-.12, "#bed2d6")
        box(x, y, x+w, y+h, "#d7e5e9", accent, 9)
        box(x, y, x+2.6, y+h, accent)
        text(x+1.3, y+h/2, name, 158, "white")
        for i in range(3, w-1, 2):
            for j in range(1, h-1, 2):
                box(x+i+.1, y+j, x+i+1.5, y+j+1, "#f8fbfc", muted, 4)
                line([(x+i+.1,y+j), (x+i+1.5,y+j+1)], "#a3bfc7", 3)
    for border, pad in ((muted, 8), ("#fcfdfc", 0)):
        for route in d["routes"]:
            size = round(route["width"]/d["mpp"]) + pad
            line(route["points"], border, size)
            if route["points"][0] == route["points"][-1]:
                cx, cy = xy(*route["points"][0])
                r = size // 2
                draw.ellipse((cx-r+1, cy-r+1, cx+r-1, cy+r-1), fill=border)
    for route in d["routes"]:
        points = route["points"]
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            count = round(math.hypot(x1-x0, y1-y0))
            for i in range(count):
                line([(x0 + (x1-x0)*k/count, y0 + (y1-y0)*k/count)
                      for k in (i+.2, i+.74)], "#87aab2", 5)
    for e, n, tag in [(-11, 2.98, "R1"), (1.95, 7, "R2"), (-11, -12.3, "R3")]:
        text(e, n, tag, 55, teal)
    draw.ellipse([xy(-.32, .32), xy(.32, -.32)], fill="white", outline=orange, width=8)
    line([(-.48, 0), (.48, 0)], orange, 5)
    line([(0, -.48), (0, .48)], orange, 5)
    text(0, -1, "BASE", 51, orange)
    text(18.64, 10.6, "N", 80)
    draw.polygon([xy(18.64, 9.93), xy(17.85, 7.65), xy(18.64, 8.16), xy(19.43, 7.65)], ink)
    for i in range(5):
        box(-18.8+i, -14.2, -17.8+i, -13.9, "white" if i%2 else ink, ink, 4)
    text(-13.45, -14, "5 m", 55, ink, "lm")
    text(19.1, -14, "SYNTHETIC     /     1 cm per pixel", 54, muted, "rm")
    return image

def dimensions(d):
    width, height, level = d["width"], d["height"], 0
    while True:
        yield level, width, height
        if max(width, height) <= TILE:
            break
        width, height = (width + 1)//2, (height + 1)//2
        level += 1


def tile_paths(level, width, height):
    for x in range((width + TILE - 1)//TILE):
        for y in range((height + TILE - 1)//TILE):
            yield f"tiles/{level}/{x}/{y}.png", x*TILE, y*TILE


def write_tiles(pack, image, d):
    for level, w, h in dimensions(d):
        if level:
            # Extend odd edges by one source pixel, keeping the exact scale 2**level.
            if image.width % 2 or image.height % 2:
                extended = Image.new(image.mode, (2*w, 2*h))
                extended.paste(image)
                if image.width % 2:
                    extended.paste(image.crop((image.width-1, 0, image.width, image.height)),
                                   (image.width, 0))
                if image.height % 2:
                    extended.paste(extended.crop((0, image.height-1, 2*w, image.height)),
                                   (0, image.height))
                image = extended
            image = image.resize((w, h), Image.Resampling.LANCZOS)
        for name, x, y in tile_paths(level, w, h):
            tile = image.crop((x, y, min(x+TILE,w), min(y+TILE,h)))
            if tile.size != (TILE, TILE):
                padded = Image.new("RGBA", (TILE, TILE))
                padded.paste(tile, (0, 0))
                tile = padded
            buf = BytesIO()
            tile.save(buf, "PNG")
            pack.writestr(zipfile.ZipInfo(name), buf.getvalue())
            require(pack.fp.tell() <= MAX_PACK, "地图包超过 256 MiB，请裁小图幅或降低分辨率")


def verify(path):
    require(path.stat().st_size <= MAX_PACK, "地图包超过 256 MiB")
    with zipfile.ZipFile(path) as z:
        require(0 < len(z.infolist()) <= 90000, "地图条目数量异常")
        items = {item.filename: item for item in z.infolist()}
        require(all(item.compress_type in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED)
                    and 0 < item.compress_size <= 2_097_152 for item in items.values()),
                "ZIP 条目压缩格式或大小不符")
        require(len(items) == len(z.infolist()), "重复 ZIP 条目")
        require("map.json" in items and items["map.json"].file_size <= 1_048_576, "缺少或超大 map.json")
        d = json.loads(z.read("map.json").decode("utf-8"))
        validate(d)
        items.pop("map.json")
        for level, w, h in dimensions(d):
            for name, _, _ in tile_paths(level, w, h):
                item = items.pop(name, None)
                require(item and item.file_size <= 1_048_576, f"缺失或超大瓦片 {name}")
                with Image.open(BytesIO(z.read(item)), formats=["PNG"]) as tile:
                    require(tile.size == (TILE, TILE), f"瓦片像素尺寸错误 {name}")
                    tile.load()
        require(not items, "含多余条目")
        print(f"OK  {d['name']}  {d['width']}x{d['height']}  {d['mpp']} m/px  "
              f"{len(d['routes'])} routes  {level+1} levels  {len(z.infolist())-1} tiles  "
              f"{path.stat().st_size:,} bytes")


def build(args):
    out = args.output.resolve()
    require(out.suffix.lower() == ".zip", "输出文件扩展名须为 .zip")
    require(all(out != p.resolve() for p in (args.image, args.geojson, args.config) if p),
            "输入和输出不能是同一文件")
    d = json.loads(args.config.read_text(encoding="utf-8-sig"))
    validate(d)
    if args.geojson:
        import_routes(d, json.loads(args.geojson.read_text(encoding="utf-8-sig")))
    manifest = json.dumps(d, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
    require(len(manifest) <= 1_048_576, "map.json 超过 1 MiB")
    if args.demo:
        image = schematic(d)
    else:
        with Image.open(args.image, formats=["PNG", "JPEG"]) as source:
            require(source.size == (d["width"], d["height"]), "图像尺寸和配置的 width、height 不一致")
            require(source.getexif().get(274, 1) == 1, "请先按 EXIF 方向转正并导出北朝上的图像")
            require(not getattr(source, "is_animated", False), "只接受单帧地图")
            mode = "RGBA" if ("A" in source.getbands() or "transparency" in source.info) else "RGB"
            image = source.convert(mode)
            image.info.clear()
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="map-", dir=out.parent) as folder:
        tmp = Path(folder) / out.name
        with zipfile.ZipFile(tmp, "w") as z:
            z.writestr(zipfile.ZipInfo("map.json"), manifest)
            write_tiles(z, image, d)
        verify(tmp)
        os.replace(tmp, out)
    print(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="北朝上、方形地面像素的 PNG 或 JPEG")
    source.add_argument("--demo", action="store_true", help="生成虚拟试验场")
    source.add_argument("--verify", type=Path, help="复查已有 ZIP 的格式和全部瓦片")
    parser.add_argument("--config", type=Path, help="地图 JSON 配置")
    parser.add_argument("--geojson", type=Path, help="追加 WGS84 LineString 路线")
    parser.add_argument("--output", type=Path, help="输出 .zip，验证通过后替换同名文件")
    args = parser.parse_args()
    try:
        if args.verify:
            require(not (args.config or args.output or args.geojson), "--verify 不能和制图参数混用")
            verify(args.verify)
        else:
            require(args.output, "请指定 --output 路径")
            if args.demo:
                require(not args.geojson, "示例不接受真实地理坐标")
                args.config = args.config or DEMO_CONFIG
            require(args.config, "请指定 --config 路径")
            build(args)
    except (ValueError, OSError, RuntimeError, zipfile.BadZipFile,
            Image.DecompressionBombError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
