"""Prepare ORB-SLAM3 Eigen headers and Boost.Serialization for Android arm64."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import urllib.request
import zipfile


ROOT = Path(tempfile.gettempdir()) / 'robot999-orb3' / 'math'
SDK = Path(os.getenv('ANDROID_HOME') or os.getenv('ANDROID_SDK_ROOT')
           or r'D:\999ROBOT\android-toolchain\sdk')
NDK = '28.2.13676358'


def sha256(path):
    with path.open('rb') as f:
        digest = hashlib.sha256()
        for block in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def unpack(root, name, url, digest, parts, header):
    """Keep just the headers, sources and notices from each pinned upstream ZIP."""
    archive = root / url.rsplit('/', 1)[1]
    dest = root / name
    stamp = dest / '.sha256'
    if stamp.is_file() and stamp.read_text().strip() == digest and (dest / header).is_file():
        return
    if not archive.is_file() or sha256(archive) != digest:
        print(f'Downloading {url}', flush=True)
        partial = archive.with_suffix('.zip.part')
        with urllib.request.urlopen(url, timeout=120) as response, partial.open('wb') as out:
            shutil.copyfileobj(response, out)
        if sha256(partial) != digest:
            raise ValueError(f'SHA256 mismatch for {url}')
        partial.replace(archive)
    print(f'Extracting {archive.name}', flush=True)
    prefix = archive.stem + '/'
    with zipfile.ZipFile(archive) as z:
        for member in z.infolist():
            if member.is_dir() or not member.filename.startswith(prefix):
                continue
            relative = member.filename[len(prefix):]
            if not relative.startswith(parts):
                continue
            target = dest / relative
            if '..' in target.parts or not target.is_relative_to(dest):
                raise ValueError(f'Unsafe member {relative}')
            target.parent.mkdir(parents=True, exist_ok=True)
            with z.open(member) as source, target.open('wb') as out:
                shutil.copyfileobj(source, out)
    if not (dest / header).is_file():
        raise FileNotFoundError(dest / header)
    stamp.write_text(digest)


def prepare(root=ROOT, sdk=SDK, jobs=6):
    root = Path(root).resolve()
    sdk = Path(sdk).resolve()
    cmake_bin = sdk / 'cmake/3.22.1/bin'
    cmake = cmake_bin / 'cmake.exe'
    ninja = cmake_bin / 'ninja.exe'
    toolchain = sdk / 'ndk' / NDK / 'build/cmake/android.toolchain.cmake'
    for path in (cmake, ninja, toolchain):
        if not path.is_file():
            raise FileNotFoundError(path)
    root.mkdir(parents=True, exist_ok=True)
    unpack(root, 'eigen', 'https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.zip',
           'eba3f3d414d2f8cba2919c78ec6daab08fc71ba2ba4ae502b7e5d4d99fc02cda',
           ('Eigen/', 'unsupported/Eigen/', 'COPYING'), 'Eigen/Core')
    unpack(root, 'boost', 'https://archives.boost.io/release/1.85.0/source/boost_1_85_0.zip',
           'e712fe7eb1b9ec37ac25102525412fb4d74e638996443944025791f48f29408a',
           ('boost/', 'libs/serialization/src/', 'libs/serialization/build/', 'LICENSE_1_0.txt'),
           'boost/version.hpp')

    # Follow upstream's narrow-character library source lists. The separate
    # boost_wserialization library and all other compiled Boost modules are unused.
    jam = (root / 'boost/libs/serialization/build/Jamfile.v2').read_text(encoding='utf-8')
    sources = []
    for group in ('SOURCES', 'SOURCES_HAS_STD_WSTREAMBUF'):
        section = re.search(rf'^{group}\s*=([\s\w]+);', jam, re.MULTILINE)
        if not section:
            raise ValueError(f'Cannot find Boost.Serialization source list {group}')
        sources.extend('../boost/libs/serialization/src/' + name + '.cpp'
                       for name in section.group(1).split())
    project = root / 'project'
    build = root / 'build'
    project.mkdir(exist_ok=True)
    script = """cmake_minimum_required(VERSION 3.22)
project(robot999_boost LANGUAGES CXX)
add_library(boost_serialization STATIC
    """ + '\n    '.join(sources) + """
)
target_include_directories(boost_serialization PRIVATE ../boost)
target_compile_features(boost_serialization PRIVATE cxx_std_17)
# Remove host-specific NDK debug paths from the release archive.
get_filename_component(MATH_DIR "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORY)
target_compile_options(boost_serialization PRIVATE -g0 "-ffile-prefix-map=${MATH_DIR}=.")
set_target_properties(boost_serialization PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/..")
"""
    (project / 'CMakeLists.txt').write_text(script, encoding='ascii')
    # SDK CMake 3.22.1 can crash if launched from a non-ASCII project directory.
    subprocess.run([cmake, '-S', project, '-B', build, '-G', 'Ninja',
                    f'-DCMAKE_MAKE_PROGRAM={ninja.as_posix()}',
                    f'-DCMAKE_TOOLCHAIN_FILE={toolchain.as_posix()}',
                    '-DANDROID_ABI=arm64-v8a', '-DANDROID_PLATFORM=android-29',
                    '-DANDROID_STL=c++_shared', '-DCMAKE_BUILD_TYPE=Release'],
                   cwd=root, check=True)
    subprocess.run([cmake, '--build', build, '--parallel', str(jobs)], cwd=root, check=True)
    return root / 'libboost_serialization.a'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--sdk', type=Path, default=SDK)
    parser.add_argument('--jobs', type=int, default=6)
    print(prepare(**vars(parser.parse_args())))
