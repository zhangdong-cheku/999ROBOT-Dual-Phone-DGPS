"""Synthetic, independent map geometry and archive round-trip tests."""

import argparse
import contextlib
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import calibrate_site_map as calibration, prepare_site_map as packer


def scene(a=1, b=0, scale=.02):
    # Input base marker at column 36, row 24. World axes specified independently.
    def point(x, y):
        dx, dy = x - 36, y - 24
        return [x, y, (a * dx + b * dy) * scale, (b * dx - a * dy) * scale]

    return dict(name="合成平面", demo=True, origin=[121, 23],
                controls=[point(10, 10), point(90, 10), point(10, 70), point(90, 70)],
                checks=[point(36, 24), point(72, 48)],
                routes=[dict(id="R1", width=.5, points=[[0, 0], [.1, .2]])])


class Calibration(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source, self.points, self.dest = (self.root / k for k in ("src.png", "points.json", "out"))
        with Image.new("RGB", (101, 81), "black") as im:
            im.putpixel((36, 24), (255, 0, 0))
            im.putpixel((46, 24), (0, 255, 0))
            im.save(self.source)

    def run_scene(self, data):
        self.points.write_text(json.dumps(data), encoding="utf-8")
        return calibration.calibrate(self.source, self.points, self.dest)

    def test_identity_centres(self):
        d, errors = self.run_scene(scene(scale=.01))
        self.assertEqual((d["width"], d["height"]), (101, 81))
        self.assertAlmostEqual(d["baseX"], 36.5)
        self.assertAlmostEqual(d["baseY"], 24.5)
        self.assertEqual(d["sigma"], .01)
        self.assertLess(max(errors["checks"]), 1e-12)
        with Image.open(self.dest / "north.png") as north:
            self.assertEqual(north.getpixel((36, 24)), (255, 0, 0, 255))

    def test_right_angle_and_package(self):
        data = scene(0, 1)
        data["attribution"] = "© 999ROBOT · Synthetic"
        d, _ = self.run_scene(data)
        self.assertEqual((d["width"], d["height"]), (81, 101))
        self.assertAlmostEqual(d["baseX"], 24.5)
        self.assertAlmostEqual(d["baseY"], 64.5)
        self.assertAlmostEqual(d["mpp"], .02)
        self.assertEqual(d["attribution"], data["attribution"])
        self.assertEqual(d["routes"], data["routes"])
        self.assertEqual(d["origin"], data["origin"])
        with Image.open(self.dest / "north.png") as north:
            self.assertEqual(north.getpixel((24, 64)), (255, 0, 0, 255))
            self.assertEqual(north.getpixel((24, 54)), (0, 255, 0, 255))
        archive = self.root / "site.zip"
        args = argparse.Namespace(output=archive, image=self.dest / "north.png",
                                  config=self.dest / "map.json", geojson=None, demo=False)
        with contextlib.redirect_stdout(io.StringIO()):
            packer.build(args)
        with zipfile.ZipFile(archive) as reader:
            self.assertEqual(json.loads(reader.read("map.json")), d)
            self.assertIn("tiles/0/0/0.png", reader.namelist())

    def test_oblique_transform_and_jpeg(self):
        d, _ = self.run_scene(scene(.8, .6))
        self.assertEqual((d["width"], d["height"]), (130, 126))
        self.assertAlmostEqual(d["baseX"], 65 - 14 * .8 - 16 * .6)
        self.assertAlmostEqual(d["baseY"], 63 + 14 * .6 - 16 * .8)
        with Image.open(self.dest / "north.png") as north:
            self.assertEqual(north.getpixel((0, 0))[3], 0)
            for band, dx, dy in ((0, 0, 0), (1, 8, -6)):
                channel = north.getchannel(band)
                # Centroid in corner coordinates. Allow interpolation noise below a pixel.
                coords = [(x + .5, y + .5, channel.getpixel((x, y)))
                          for x in range(north.width) for y in range(north.height)]
                mass = sum(z for _, _, z in coords)
                self.assertAlmostEqual(sum(x*z for x, _, z in coords) / mass, d["baseX"] + dx, delta=.1)
                self.assertAlmostEqual(sum(y*z for _, y, z in coords) / mass, d["baseY"] + dy, delta=.1)
        with Image.open(self.source) as source:
            self.source = self.root / "test.jpg"
            source.save(self.source)
        self.dest = self.root / "jpg-out"
        self.run_scene(scene(.8, -.6))

    def test_three_controls_full_rotation(self):
        for angle in range(0, 360, 5):
            with self.subTest(angle=angle):
                data = scene(math.cos(math.radians(angle)), math.sin(math.radians(angle)))
                data["checks"].append(data["controls"].pop())
                d, inverse, errors = calibration.solve(data, 101, 81)
                self.assertLess(max(errors["checks"]), 1e-12)
                a, b, c, u, v, w = inverse
                for x, y, east, north in data["checks"]:
                    col = d["baseX"] + east / d["mpp"]
                    row = d["baseY"] - north / d["mpp"]
                    self.assertAlmostEqual(a*col + b*row + c, x+.5)
                    self.assertAlmostEqual(u*col + v*row + w, y+.5)

    def test_checks_do_not_change_fit(self):
        data = scene()
        data["checks"][1][2] += .09
        data["surveySigma"] = .03
        d, _, errors = calibration.solve(data, 101, 81)
        self.assertAlmostEqual(d["baseX"], 36.5)
        self.assertAlmostEqual(d["baseY"], 24.5)
        self.assertAlmostEqual(d["mpp"], .02)
        self.assertAlmostEqual(errors["checks"][1], .09)
        self.assertAlmostEqual(d["sigma"], math.hypot(.09, .03, .02 / math.sqrt(6)))
        data["checks"][1][2] += .20
        with self.assertRaisesRegex(ValueError, "检查点"):
            self.run_scene(data)
        self.assertFalse(self.dest.exists())

    def test_reject_bad_geometry(self):
        for label, alter in (
            ("超长署名", lambda d: d.update(attribution="X"*301)),
            ("多行署名", lambda d: d.update(attribution="first\nsecond")),
            ("不足", lambda d: d.update(controls=d["controls"][:2])),
            ("无检查点", lambda d: d.update(checks=[])),
            ("检查点复用", lambda d: d.update(checks=d["controls"][:1])),
            ("近共线", lambda d: d.update(controls=[[1, 1, 1, 1], [3, 3, 3, 3], [60, 60.01, 60, 60.01]])),
            ("超出图像", lambda d: d["controls"][0].__setitem__(0, 101)),
            ("非有限", lambda d: d["checks"][1].__setitem__(2, math.nan)),
            ("错误类型", lambda d: d.update(surveySigma=True)),
            ("真值错误", lambda d: d["controls"][0].__setitem__(2, 1.5)),
            ("镜像", lambda d: [row.__setitem__(3, -row[3]) for row in d["controls"]]),
            ("基站越界", lambda d: [row.__setitem__(2, row[2]+3) for row in d["controls"]+d["checks"]]),
            ("填充区", lambda d: d["routes"][0]["points"].append([-.85, 1.10])),
        ):
            with self.subTest(label):
                data = scene(.8, .6)
                alter(data)
                with self.assertRaises(ValueError):
                    self.run_scene(data)
                self.assertFalse(self.dest.exists())

    def test_failure_preserves_outputs(self):
        with patch.object(Path, "write_text", side_effect=OSError("disk full")) as fail:
            self.points.write_bytes(json.dumps(scene()).encode("utf-8"))
            with self.assertRaises(OSError):
                calibration.calibrate(self.source, self.points, self.dest)
            self.assertTrue(fail.called)
        self.assertFalse(self.dest.exists())
        self.dest.mkdir()
        old = self.dest / "map.json"
        old.write_bytes(b"original")
        with self.assertRaises(ValueError):
            self.run_scene(scene())
        self.assertEqual(old.read_bytes(), b"original")


if __name__ == "__main__":
    unittest.main()
