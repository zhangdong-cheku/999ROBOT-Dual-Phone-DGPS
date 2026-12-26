"""Replay measured MicroGPS textures with synthetic camera motion and simulated IMU."""
import argparse
import hashlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request


ROOT = Path(__file__).resolve().parents[1]
DATA = "https://microgps.cs.princeton.edu/data/micro-gps/"
LIMIT = 16 * 1024 * 1024
PGM = b"P5\n1288 964\n255\n"


def read_prefix(material, path, download):
    if download:
        request = urllib.request.Request(
            DATA + material + ".tar",
            headers={"Range": f"bytes=0-{LIMIT-1}", "User-Agent": "999ROBOT-VIO/1.0"})
        with urllib.request.urlopen(request, timeout=60) as response:
            data = response.read(LIMIT)
    else:
        path = path or Path(tempfile.gettempdir(), "999-mgps-" + material + ".part")
        with path.open("rb") as stream:
            data = stream.read(LIMIT)
    print(material, "prefix sha256", hashlib.sha256(data).hexdigest(), flush=True)
    return data


def textures(data, material, count):
    frames = []
    with tarfile.open(fileobj=io.BytesIO(data), mode="r|") as archive:
        for item in archive:
            if not item.isfile() or not item.name.endswith(".pgm"):
                continue
            if not item.name.lstrip("./").startswith(material + "/"):
                raise ValueError(f"{material}: file is from a different scene")
            if item.size != len(PGM) + 1288 * 964:
                raise ValueError(f"{material}: unexpected PGM dimensions")
            frame = archive.extractfile(item).read()
            if not frame.startswith(PGM) or len(frame) != item.size:
                raise ValueError(f"{material}: invalid PGM")
            frames.append(frame[len(PGM):])
            if len(frames) == count:
                return frames
    raise ValueError(f"{material}: not enough PGM images")


def jdk():
    for home in (os.getenv("JAVA_HOME"), r"D:\999ROBOT\android-toolchain\jdk-17.0.21.1+2"):
        if home:
            found = shutil.which("javac", path=str(Path(home, "bin")))
            if found:
                return Path(found).parent
    found = shutil.which("javac")
    if not found:
        raise FileNotFoundError("Please set JAVA_HOME to JDK 17")
    return Path(found).parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--download", action="store_true",
                        help="fetch only the first 16 MiB of each public Princeton archive into memory")
    parser.add_argument("--asphalt", type=Path, help="asphalt.tar or its 16 MiB prefix")
    parser.add_argument("--carpet", type=Path, help="carpet.tar or its 16 MiB prefix")
    parser.add_argument("--count", type=int, choices=range(1, 11), default=10)
    args = parser.parse_args()
    if args.download and (args.asphalt or args.carpet):
        parser.error("Use --download or two local files")
    try:
        java = jdk()
        data = [textures(read_prefix(m, getattr(args, m), args.download), m, args.count)
                for m in ("asphalt", "carpet")]
        cache = ROOT / ".local"
        cache.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="vio-replay-", dir=cache) as classes:
            source = ROOT / "app/src/main/java/com/robot999/dgps"
            core = [source / (name + ".java") for name in ("VioFeatures", "VioImu", "VioMap", "VioTracker")]
            subprocess.run([java / "javac", "--release", "8", "-encoding", "UTF-8", "-d", classes,
                            *core, ROOT / "tools/VioTextureReplay.java"], check=True)
            subprocess.run([java / "java", "-Dfile.encoding=UTF-8", "-ea", "-Xmx384m", "-cp", classes,
                            "com.robot999.dgps.VioTextureReplay", str(args.count)],
                           input=b"".join(a+b for a, b in zip(*data)), check=True)
    except (OSError, ValueError, tarfile.TarError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
