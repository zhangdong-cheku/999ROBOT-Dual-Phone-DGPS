"""用实测 ENU 控制点将等比例平面图标定为北朝上的地图。"""

import argparse
import json
import math
from pathlib import Path
import tempfile

from PIL import Image

if __package__:
    from .prepare_site_map import number, require, validate
else:
    from prepare_site_map import number, require, validate

MAX_PIXELS = 64_000_000


def observations(data, width, height):
    """Use x right, y up internally. Input (0,0) is the top-left pixel centre."""
    pixels, ground = set(), set()
    groups = []
    for key, minimum in (("controls", 3), ("checks", 1)):
        rows = data.get(key)
        require(isinstance(rows, list) and minimum <= len(rows) <= 512,
                f"{key} 需要 {minimum}～512 个独立实测点")
        points = []
        for i, row in enumerate(rows):
            name = f"{key}[{i}]"
            require(isinstance(row, list) and len(row) == 4, f"{name} 应为 [列, 行, 东米, 北米]")
            x = number(row[0], name, 0, width - 1)
            y = number(row[1], name, 0, height - 1)
            east = number(row[2], name, -5000, 5000)
            north = number(row[3], name, -5000, 5000)
            p, z = complex(x + .5, -y - .5), complex(east, north)
            require(abs(z) <= 5000, f"{name} 超出基站 5 km")
            require(p not in pixels and z not in ground, f"{name} 重复使用了图像点或实测坐标")
            pixels.add(p)
            ground.add(z)
            points.append((p, z))
        groups.append(points)
    return groups


def centered(values, minimum):
    center = sum(values) / len(values)
    shifted = [v - center for v in values]
    xx = sum(v.real**2 for v in shifted)
    yy = sum(v.imag**2 for v in shifted)
    xy = sum(v.real * v.imag for v in shifted)
    require(xx + yy >= len(values) * minimum**2, "控制点覆盖范围过小")
    require(xx * yy - xy**2 > .0025 * (xx + yy)**2, "控制点共线或接近共线，请增加横向跨度")
    return center, shifted


def solve(data, width, height, max_error=.25):
    """Fit z = factor * p + offset on controls only. Checks never affect the fit."""
    require(isinstance(data, dict), "控制点配置应为 JSON 对象")
    fields = {"version", "name", "demo", "routes", "origin", "attribution", "controls", "checks", "surveySigma"}
    require(data.keys() <= fields, f"不支持的标定字段 {sorted(data.keys() - fields)}")
    number(max_error, "max-error", .01, 100)
    survey = number(data.get("surveySigma", 0), "surveySigma", 0, 100)
    controls, checks = observations(data, width, height)
    pc, pp = centered([p for p, _ in controls], max(2, .05 * min(width, height)))
    zc, zz = centered([z for _, z in controls], .02)
    cross = sum(p.conjugate() * z for p, z in zip(pp, zz))
    mirror = sum(p * z for p, z in zip(pp, zz))
    require(abs(cross) > abs(mirror), "坐标方向不符，请检查镜像、东西和南北符号")
    factor = cross / sum(abs(p)**2 for p in pp)
    offset = zc - factor * pc
    mpp = number(abs(factor), "mpp", .001, 100)
    errors = {key: [abs(factor * p + offset - z) for p, z in points]
              for key, points in (("controls", controls), ("checks", checks))}
    worst = max(max(group) for group in errors.values())
    # Engineering allowance: worst 2-D residual, survey uncertainty and pixel picking.
    sigma = max(.01, math.hypot(worst, survey, mpp / math.sqrt(6)))
    require(sigma <= max_error,
            f"配准误差 {sigma:.5f} m 超过 {max_error:g} m，控制点最大残差 "
            f"{max(errors['controls']):.5f} m，检查点最大残差 {max(errors['checks']):.5f} m")

    # Rotate all four OUTER corners. Centre the smaller-than-one-pixel excess symmetrically.
    r = factor / mpp
    out_w = math.ceil(abs(r.real) * width + abs(r.imag) * height - 1e-10)
    out_h = math.ceil(abs(r.imag) * width + abs(r.real) * height - 1e-10)
    require(out_w * out_h <= MAX_PIXELS, "旋转后图幅超过 6400 万像素，请先裁小")
    top_left = r * complex(width, -height) / 2 - complex(out_w, -out_h) / 2
    base = -offset / mpp - top_left
    config = dict(version=data.get("version", 1), name=data.get("name"), demo=data.get("demo"),
                  routes=data.get("routes", []), width=out_w, height=out_h,
                  baseX=base.real, baseY=-base.imag, mpp=mpp, sigma=sigma)
    for field in ("origin", "attribution"):
        if field in data:
            config[field] = data[field]
    validate(config)
    # The rotated bounding rectangle includes transparent corners outside the source.
    def inside(z):
        point = (z - offset) / factor
        return 0 <= point.real < width and 0 <= -point.imag < height

    require(inside(0), "基站落在原图以外")
    for route in config["routes"]:
        require(all(inside(complex(e, n)) for e, n in route["points"]),
                f"路线 {route['id']} 落在原图以外")
    # Pillow AFFINE maps destination edge coordinates to source edge coordinates.
    start = top_left * r.conjugate()
    inverse = (r.real, -r.imag, start.real, r.imag, r.real, -start.imag)
    return config, inverse, errors


def calibrate(image_path, point_path, output, max_error=.25):
    require(not output.exists() and not output.is_symlink(), "输出须为新目录，已有文件将保留")
    require(point_path.stat().st_size <= 1_048_576, "标定 JSON 超过 1 MiB")
    data = json.loads(point_path.read_text(encoding="utf-8-sig"))
    with Image.open(image_path, formats=["PNG", "JPEG"]) as src:
        require(src.getexif().get(274, 1) == 1 and not getattr(src, "is_animated", False),
                "请先将图像按 EXIF 方向转正并导出单帧图，再标点")
        require(src.width * src.height <= MAX_PIXELS and max(src.size) <= 65536,
                "原图限 6400 万像素，单边最多 65536 像素")
        config, inverse, errors = solve(data, *src.size, max_error)
        manifest = json.dumps(config, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        require(len(manifest.encode("utf-8")) <= 1_048_576, "输出 map.json 超过 1 MiB")
        image = src.convert("RGBA")
    size = config["width"], config["height"]
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix="calibrate-") as temp:
        staged = Path(temp) / "result"
        staged.mkdir()
        with image, image.transform(size, Image.Transform.AFFINE, inverse, Image.Resampling.BICUBIC) as north:
            north.info.clear()
            north.save(staged / "north.png")
        (staged / "map.json").write_text(manifest, encoding="utf-8")
        # Publish the pair together only after all validation and file writes succeed.
        staged.rename(output)
    return config, errors


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--image", required=True, type=Path, help="已去掉 EXIF 旋转的 PNG 或 JPEG")
    p.add_argument("--points", required=True, type=Path, help="控制点、独立检查点和路线 JSON")
    p.add_argument("--output", required=True, type=Path, help="新目录，生成 north.png 和 map.json")
    p.add_argument("--max-error", type=float, default=.25, help="允许的配准误差上限，默认 0.25 m")
    args = p.parse_args()
    try:
        d, errors = calibrate(args.image, args.points, args.output, args.max_error)
    except (ValueError, OSError, RuntimeError, Image.DecompressionBombError) as exc:
        p.error(str(exc))
    for name, group in errors.items():
        rms = math.sqrt(sum(e**2 for e in group) / len(group))
        print(f"{name} n={len(group)} RMSE={rms:.5f} m max={max(group):.5f} m")
    print(f"{d['width']}×{d['height']}  {d['mpp']:.8g} m/px  sigma={d['sigma']:.5f} m  "
          f"base=({d['baseX']:.4f}, {d['baseY']:.4f})  {args.output}")


if __name__ == "__main__":
    main()
