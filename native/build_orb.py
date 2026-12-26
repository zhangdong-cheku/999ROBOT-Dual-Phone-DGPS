"""Build the headless ORB-SLAM3 Android library and stage the APK inputs."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request
import zipfile

if __package__:
    from . import prepare_math
else:
    import prepare_math

HERE = Path(__file__).resolve().parent
ROOT = Path(tempfile.gettempdir()) / 'robot999-orb3'
SDK = prepare_math.SDK
REVISION = '4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4'
URL = 'https://codeload.github.com/UZ-SLAMLab/ORB_SLAM3/zip/' + REVISION
# Hash of selected relative paths and file contents. GitHub uses different
# root directory names when the same revision is fetched by commit or branch.
SOURCE_HASH = '14de6e9897a7306a7d39bdcd425e1b97b60852d898439c110f28c3ae505da7aa'
VOC_HASH = 'f8dd027f7a6cb88129821341194d7f2c75b77b3394257ddd0d2229863d1a3570'
CV_URL = 'https://repo.maven.apache.org/maven2/org/opencv/opencv/4.12.0/opencv-4.12.0.aar'
CV_HASH = 'f71846a313388d9da667a59be1e921669fcf792d1ba264b3898253ca789bc3f0'


def download(path, url, check):
    if path.is_file() and check(path):
        return path
    print(f'Downloading {url}', flush=True)
    partial = path.with_suffix(path.suffix + '.part')
    with urllib.request.urlopen(url, timeout=150) as src, partial.open('wb') as dst:
        shutil.copyfileobj(src, dst)
    if not check(partial):
        raise ValueError(f'Verification failed for {url}')
    partial.replace(path)
    return path


def update(path, data):
    if not path.is_file() or path.read_bytes() != data:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def fetch_orb(archive):
    files = {}

    def verify(path):
        files.clear()
        sha = hashlib.sha256()
        try:
            with zipfile.ZipFile(path) as z:
                if z.comment != REVISION.encode():
                    return False
                for n in sorted(z.namelist()):
                    k = n.partition('/')[2]
                    if k.endswith('/') or not k.startswith(('include/', 'src/', 'Thirdparty/',
                                                             'Vocabulary/', 'LICENSE', 'Dependencies.md')):
                        continue
                    data = z.read(n)
                    sha.update(k.encode('utf-8') + b'\0' + hashlib.sha256(data).digest())
                    files[k] = data
        except zipfile.BadZipFile:
            return False
        return sha.hexdigest() == SOURCE_HASH

    download(archive, URL, verify)
    return files


def headless(files):
    """Patch only in memory, after verifying all upstream file contents."""
    def edit(name, substitutions=(), omit=()):
        lines = files[name].decode('utf-8').splitlines(keepends=True)
        code = ''.join(line for i, line in enumerate(lines, 1)
                       if not any(lo <= i <= hi for lo, hi in omit))
        for old, new in substitutions:
            if old not in code:
                raise ValueError(f'Unexpected upstream source in {name}: {old}')
            code = code.replace(old, new)
        files[name] = code.encode('utf-8')

    # Android libc++ implements the C++11 standard rather than GCC TR1.
    for name, data in files.items():
        if name.startswith('Thirdparty/g2o/g2o/') and b'tr1' in data:
            files[name] = data.replace(b'<tr1/', b'<').replace(b'std::tr1::', b'std::')

    # The GBA generation is incremented and compared to an int snapshot.
    edit('include/LoopClosing.h', [('bool mnFullBAIdx;', 'int mnFullBAIdx;')])

    # Keep declarations needed by circular includes. No Pangolin, OpenGL,
    # desktop drawing, viewer thread or desktop atlas file serialization.
    edit('include/MapDrawer.h', [('#include<pangolin/pangolin.h>',
                                  'namespace pangolin { struct OpenGlMatrix; }')])
    edit('include/Map.h', [('#include <pangolin/pangolin.h>', ''), ('GLubyte', 'unsigned char')])
    edit('src/Map.cc', [('GLubyte', 'unsigned char')])
    edit('include/System.h', [('    enum eSensor{', '    Atlas* GetAtlas() const { return mpAtlas; }\n    enum eSensor{')])
    for name in ('Thirdparty/DBoW2/DBoW2/FORB.cpp', 'src/ORBmatcher.cc'):
        edit(name, [('stdint-gcc.h', 'stdint.h')])
    fail = ('exit(-1);', 'throw std::runtime_error("Invalid ORB-SLAM3 setup");')
    # Keep DBoW2's tree and original word order. One shared descriptor
    # allocation replaces over one million independent OpenCV buffers.
    loader = r"""
#include "../orb_vocabulary.hpp"
template<>
bool DBoW2::TemplatedVocabulary<cv::Mat,DBoW2::FORB>::loadFromTextFile(const std::string &filename) {
    m_k = 10;
    m_L = 6;
    m_scoring = DBoW2::L1_NORM;
    m_weighting = DBoW2::TF_IDF;
    createScoringObject();
    m_words.clear();
    m_nodes.clear();
    m_nodes.resize(orb999::nodeCount);
    m_words.reserve(orb999::wordCount);
    cv::Mat descriptors(orb999::nodeCount, 32, CV_8U);
    return orb999::readVocabulary(filename, [&](int id, int parent, bool leaf, const auto &bytes, double weight) {
        auto &node = m_nodes[id];
        node.id = id;
        node.parent = parent;
        node.weight = weight;
        m_nodes[parent].children.push_back(id);
        node.descriptor = descriptors.row(id);
        std::copy(bytes.begin(), bytes.end(), node.descriptor.ptr<unsigned char>());
        if (leaf) {
            node.word_id = m_words.size();
            m_words.push_back(&node);
        } else {
            node.children.reserve(m_k);
        }
    });
}
"""
    edit('src/System.cc', [
        ('#include <iomanip>', '#include <iomanip>\n' + loader),
        ('#include <pangolin/pangolin.h>', '#include <stdexcept>'), fail,
        ('mpFrameDrawer = new FrameDrawer(mpAtlas);', 'mpFrameDrawer = nullptr;'),
        ('mpMapDrawer = new MapDrawer(mpAtlas, strSettingsFile, settings_);', 'mpMapDrawer = nullptr;'),
        ('if(mStrLoadAtlasFromFile.empty())', 'if(!mStrLoadAtlasFromFile.empty() || !mStrSaveAtlasToFile.empty())\n'
         '        throw std::runtime_error("Atlas file I/O unavailable on Android");')
    ], [(26, 34), (110, 110), (134, 178), (228, 237), (526, 555), (1403, 1547)])
    edit('src/Settings.cc', [('#include <iostream>', '#include <iostream>\n#include <stdexcept>'), fail])
    # The pure monocular settings file has no inertial parameters.
    edit('src/Tracking.cc', [
        ('    mMaxFrames = settings->fps();',
         '    mMaxFrames = settings->fps();\n    mnFramesToResetIMU = mMaxFrames;\n'
         '    if(mSensor == System::MONOCULAR || mSensor == System::IMU_MONOCULAR) mbf = mThDepth = 0.f;'),
        ('    Sophus::SE3f Tbc = settings->Tbc();',
         '    if(mSensor==System::MONOCULAR) {\n        mInsertKFsLost=false;\n'
         '        mpImuCalib=nullptr;\n        mpImuPreintegratedFromLastKF=nullptr;\n'
         '        return;\n    }\n    Sophus::SE3f Tbc = settings->Tbc();'),
        # No predecessor to integrate at startup or after an active map reset.
        ('        mState = NOT_INITIALIZED;', '        mState = NOT_INITIALIZED;\n        mbCreatedMap = true;'),
        # The Java IMU buffer guarantees a sample at every frame midpoint.
        ('mImuPer = 0.001;', 'mImuPer = 0.0;'),
        # A frame using pose-only optimization does not carry an inertial prior.
        ('if(!mbMapUpdated) //  && (mnMatchesInliers>30))', 'if(!mbMapUpdated && mLastFrame.mpcpi)')
    ],
         [(568, 568), (1090, 1090), (2200, 2203), (2218, 2219), (2441, 2441), (2652, 2652),
          (3783, 3788), (3834, 3835), (3843, 3848), (3925, 3926)])
    # Even a completely occluded frame may call setIntegrated().
    edit('src/Frame.cc', [('    if(mvKeys.empty())\n        return;\n\n    UndistortKeyPoints();\n\n    // Set no stereo information',
                           '    if(mvKeys.empty()) {\n        Nleft=Nright=monoLeft=monoRight=-1;\n'
                           '        mpMutexImu=new std::mutex();\n        return;\n    }\n\n'
                           '    UndistortKeyPoints();\n\n    // Set no stereo information')])
    # A sufficiently still or vertically directed camera can yield parallel
    # gravity vectors. Avoid normalizing a zero cross product on those phones.
    edit('src/LocalMapping.cc', [
        ('            dirG -=', '            if (!((*itKF)->mpImuPreintegrated->dT > 0)) {\n'
         '                bInitializing=false;\n                return;\n            }\n            dirG -='),
        # The local mapper must not overwrite LOST or RECENTLY_LOST asynchronously.
        ('    mpTracker->mState=Tracking::OK;', ''),
        ('        dirG = dirG/dirG.norm();',
         '        if(!dirG.allFinite() || dirG.squaredNorm()<1e-12f) {\n'
         '            bInitializing=false;\n            return;\n        }\n'
         '        Rwg = Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f(0,0,-1),dirG).toRotationMatrix();'),
        ('if (mScale<1e-1)', 'if (mScale<1e-1 || !std::isfinite(mScale) || !mRwg.allFinite())')
    ], [(1245, 1251)])
    # The ordinary change index also changes during local optimization. Mark
    # scale/gravity changes separately to invalidate the Android ENU alignment.
    edit('src/LocalMapping.cc', [
        (call, call + '\n' + indent + 'mpAtlas->GetCurrentMap()->InformNewBigChange();')
        for call, indent in [('ApplyScaledRotation(Twg, mScale, true);', '            '),
                             ('ApplyScaledRotation(Tgw,mScale,true);', '        ')]
    ])


def assets(root, orb, ndk, target):
    licenses = target / 'licenses'
    licenses.mkdir(parents=True, exist_ok=True)
    voc = target / 'ORBvoc.txt'
    if not voc.is_file() or prepare_math.sha256(voc) != VOC_HASH:
        with tarfile.open(orb / 'Vocabulary/ORBvoc.txt.tar.gz') as archive:
            with archive.extractfile('ORBvoc.txt') as src, voc.open('wb') as dst:
                shutil.copyfileobj(src, dst)
        if prepare_math.sha256(voc) != VOC_HASH:
            raise ValueError('Unexpected ORB vocabulary')
    # Upstream dependencies list covers all desktop targets. Include its
    # attribution alongside the specific Android port and OpenCV versions.
    update(licenses / 'ORB-SLAM3-notices.txt',
           (f'ORB-SLAM3 adapter for Android (999ROBOT), based on {URL}\n'
            'Headless integration, no Atlas file I/O. See native/build_orb.py for the changes.\n'
            f'OpenCV 4.12.0 Android binary: {CV_URL}\n\n').encode()
           + (orb / 'src/System.cc').read_bytes().split(b'*/', 1)[0] + b'*/\n\n'
           + (orb / 'Dependencies.md').read_bytes())
    sources = {
        'ORB-SLAM3-GPLv3': orb / 'LICENSE',
        'g2o': orb / 'Thirdparty/g2o/license-bsd.txt',
        'Sophus': orb / 'Thirdparty/Sophus/LICENSE.txt',
        'Boost': root / 'math/boost/LICENSE_1_0.txt',
        'NDK': ndk / 'NOTICE',
        'NDK-toolchain': ndk / 'NOTICE.toolchain',
    }
    for path in (root / 'math/eigen').glob('COPYING*'):
        sources['Eigen-' + path.name] = path
    for name, path in sources.items():
        update(licenses / (name + '.txt'), path.read_bytes())
    external = [
        ('OpenCV-4.12.0.txt', 'opencv/opencv/4.12.0/LICENSE',
         'cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30'),
        ('DBoW2-ORB2.txt', 'raulmur/ORB_SLAM2/master/Thirdparty/DBoW2/LICENSE.txt',
         'ad22a7fc36c72bd4016bb3ae49437d0433eaa74e3c4768cadebcd0f3236e5aae'),
        ('DLib.txt', 'dorian3d/DLib/master/LICENSE.txt',
         '83e2a4a816abbaa39c0d318fe793727c0ed8cce91c0f11a525ff737d0d39c1ee'),
    ]
    for name, url, digest in external:
        path = download(root / name, 'https://raw.githubusercontent.com/' + url,
                        lambda p: prepare_math.sha256(p) == digest)
        update(licenses / name, path.read_bytes())


def prepare(root=ROOT, sdk=SDK, jobs=10):
    root, sdk = Path(root).resolve(), Path(sdk).resolve()
    root.mkdir(parents=True, exist_ok=True)
    project, build, out = root / 'android', root / 'build', root / 'out'
    ndk = sdk / 'ndk' / prepare_math.NDK
    cmake_bin = sdk / 'cmake/3.22.1/bin'
    cmake = cmake_bin / 'cmake.exe'
    llvm = ndk / 'toolchains/llvm/prebuilt/windows-x86_64'
    prepare_math.prepare(root / 'math', sdk, jobs)
    cv = download(root / CV_URL.rsplit('/', 1)[1], CV_URL, lambda p: prepare_math.sha256(p) == CV_HASH)
    with zipfile.ZipFile(cv) as z:
        for name in z.namelist():
            prefix = 'prefab/modules/opencv_java4/'
            if name.startswith(prefix + 'include/') and not name.endswith('/'):
                update(root / 'opencv' / name[len(prefix):], z.read(name))
        update(root / 'opencv/libopencv_java4.so', z.read('jni/arm64-v8a/libopencv_java4.so'))
    files = fetch_orb(root / 'orb.zip')
    headless(files)
    for name, data in files.items():
        update(project / 'orb' / name, data)
    update(project / 'CMakeLists.txt', (HERE / 'CMakeLists.txt').read_bytes())
    update(project / 'orb/orb_vocabulary.hpp', (HERE / 'orb_vocabulary.hpp').read_bytes())
    update(project / 'orb_jni.cpp', (HERE / 'orb_jni.cpp').read_bytes())
    subprocess.run([cmake, '-S', project, '-B', build, '-G', 'Ninja',
                    f'-DCMAKE_MAKE_PROGRAM={(cmake_bin / "ninja.exe").as_posix()}',
                    f'-DCMAKE_TOOLCHAIN_FILE={(ndk / "build/cmake/android.toolchain.cmake").as_posix()}',
                    '-DANDROID_ABI=arm64-v8a', '-DANDROID_PLATFORM=android-29',
                    '-DANDROID_STL=c++_shared', '-DCMAKE_BUILD_TYPE=Release'],
                   cwd=root, check=True)
    subprocess.run([cmake, '--build', build, '--parallel', str(jobs)], cwd=root, check=True)
    assets(root, project / 'orb', ndk, out / 'assets/orb')
    libs = out / 'lib/arm64-v8a'
    libs.mkdir(parents=True, exist_ok=True)
    for path in (build / 'liborb999.so', root / 'opencv/libopencv_java4.so',
                 llvm / 'sysroot/usr/lib/aarch64-linux-android/libc++_shared.so'):
        subprocess.run([llvm / 'bin/llvm-strip.exe', '--strip-unneeded', '-o', libs / path.name, path],
                       cwd=root, check=True)
        elf = subprocess.check_output([llvm / 'bin/llvm-readelf.exe', '-h', '-lW', '-d', libs / path.name],
                                      cwd=root, text=True, encoding='utf-8')
        loads = [int(line.split()[-1], 16) for line in elf.splitlines() if line.strip().startswith('LOAD ')]
        if 'AArch64' not in elf or not loads or min(loads) < 16384:
            raise ValueError(f'Expected arm64 ELF and 16 KiB load alignment in {path.name}')
    exports = subprocess.check_output([llvm / 'bin/llvm-nm.exe', '-D', '--defined-only', libs / 'liborb999.so'],
                                      cwd=root, text=True, encoding='utf-8').split()
    for entry in ('start', 'track', 'stop'):
        if 'Java_com_robot999_dgps_OrbNative_' + entry not in exports:
            raise ValueError(f'Missing ORB JNI entry point {entry}')
    print('[PASS] ORB-SLAM3 JNI and 3 arm64 ELF libraries, 16 KiB alignment', flush=True)
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--sdk', type=Path, default=SDK)
    parser.add_argument('--jobs', type=int, default=10)
    print(prepare(**vars(parser.parse_args())))
