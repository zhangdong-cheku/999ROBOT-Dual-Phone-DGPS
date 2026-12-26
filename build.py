"""Zero-Gradle Android 10+ (API 29 ~ 35) Builder & Automated Accuracy Test Gate for 999ROBOT-Dual-Phone-DGPS."""
from pathlib import Path
from xml.etree import ElementTree as ET
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
import zipfile

root = Path(__file__).resolve().parent
src = root / 'app/src/main'
tools = Path(r'D:\999ROBOT\android-toolchain')
sdk = Path(os.getenv('ANDROID_HOME') or os.getenv('ANDROID_SDK_ROOT') or tools / 'sdk')
jdk = Path(os.getenv('JAVA_HOME') or tools / 'jdk-17.0.21.1+2') / 'bin'
bt = sdk / 'build-tools' / '35.0.0'
android_jar = sdk / 'platforms/android-36/android.jar'
dest = root / 'dist'
key = root / '.local/dgps-debug.jks'
pkg = 'com.robot999.dgps'


def run(*args, cwd=None, capture=False):
    return subprocess.run(
        list(map(str, args)),
        cwd=cwd,
        check=True,
        stdout=subprocess.PIPE if capture else None,
    ).stdout


def build(work: Path, *, lite=False):
    aapt2 = bt / 'aapt2.exe'
    aapt = bt / 'aapt.exe'
    java = jdk / 'java.exe'
    javac = jdk / 'javac.exe'
    for tool in [java, javac, android_jar, aapt2, bt / 'lib/d8.jar', bt / 'lib/apksigner.jar', bt / 'zipalign.exe']:
        if not tool.is_file():
            raise FileNotFoundError(f'Missing required build tool: {tool}')

    tree = ET.parse(src / 'AndroidManifest.xml')
    assert tree.getroot().attrib['package'] == pkg
    uses_sdk = tree.find('uses-sdk')
    min_sdk = uses_sdk.attrib['{http://schemas.android.com/apk/res/android}minSdkVersion']
    assert int(min_sdk) >= 29, f'Expected Android 10+ (minSdk >= 29), got {min_sdk}'

    shutil.copytree(src, work / 'src', ignore=shutil.ignore_patterns('assets'))
    # Only the two verified examples belong in the APK, never a user's site data.
    samples = [src / 'assets/demo.zip', root / 'maps/Hangzhou-OSM-demo.zip']
    (work / 'src/assets').mkdir()
    for sample in samples:
        with zipfile.ZipFile(sample) as z:
            info = json.loads(z.read('map.json'))
            assert info.get('demo') is True and info.get('version') == 1
            assert z.testzip() is None and 'tiles/0/0/0.png' in z.namelist()
        shutil.copyfile(sample, work / 'src/assets' / sample.name)
    shutil.copytree(root / 'tests', work / 'tests')
    (work / 'test_classes').mkdir()
    (work / 'classes').mkdir()

    # Pure Java core and synthetic regression suites, independently of Android.
    pure_java_core = [
        'src/java/com/robot999/dgps/RawGnssTypes.java',
        'src/java/com/robot999/dgps/BroadcastEphemeris.java',
        'src/java/com/robot999/dgps/DgpsFrameCodec.java',
        'src/java/com/robot999/dgps/PrecisionJudge.java',
        'src/java/com/robot999/dgps/DgpsEngine.java',
        'src/java/com/robot999/dgps/EpochMatcher.java',
        'src/java/com/robot999/dgps/AuxFrame.java',
        'src/java/com/robot999/dgps/FusionEngine.java',
        'src/java/com/robot999/dgps/MotionIntegrity.java',
        'src/java/com/robot999/dgps/RangeIntegrity.java',
        'src/java/com/robot999/dgps/RouteMatcher.java',
        'src/java/com/robot999/dgps/SiteMap.java',
        'src/java/com/robot999/dgps/OrbImu.java',
        'src/java/com/robot999/dgps/OrbSettings.java',
        'src/java/com/robot999/dgps/OrbTrack.java',
        'src/java/com/robot999/dgps/VioAlignment.java',
        'src/java/com/robot999/dgps/VioMap.java',
        'src/java/com/robot999/dgps/VioImu.java',
        'src/java/com/robot999/dgps/VioFeatures.java',
        'src/java/com/robot999/dgps/VioStore.java',
        'src/java/com/robot999/dgps/VioTracker.java',
        'src/java/com/robot999/dgps/VioScale.java',
        'src/java/com/robot999/dgps/VisualBeacon.java',
        'src/java/com/robot999/dgps/AcousticTof.java',
    ]
    suites = sorted(p.relative_to(work) for p in (work / 'tests').glob('*Test.java'))
    run(javac, '--release', '8', '-encoding', 'UTF-8', '-d', 'test_classes', *pure_java_core, *suites, cwd=work)
    for suite in suites:
        run(java, '-Dfile.encoding=UTF-8', '-ea', '-cp', 'test_classes', pkg + '.' + suite.stem, cwd=work)

    # Feed the actual Java log schema through the offline evaluator in both modes.
    from solver.evaluate_orb_log import evaluate
    replay = run(java, '-ea', '-cp', 'test_classes', pkg + '.OrbTrackTest', '--jsonl',
                 cwd=work, capture=True)
    stats = evaluate(replay.decode('ascii').splitlines())
    assert stats['samples'] == 20 and stats['invalid_rows'] == 0 and stats['registered_count'] == 5
    assert [p['unit'] for p in stats['segments']] == ['relative', 'relative', 'm', 'm']
    print('[PASS] Java ORB JSONL -> Python, two sessions, two loss events, four segments')

    # The portable build keeps the existing camera modes. Only the arm64
    # variant carries ORB-SLAM3, its vocabulary and third-party notices.
    additions = {}
    if not lite:
        from native.build_orb import prepare, VOC_HASH
        out = prepare(sdk=sdk)
        for name in ('liborb999.so', 'libopencv_java4.so', 'libc++_shared.so'):
            path = 'lib/arm64-v8a/' + name
            additions[path] = out / path
        vocab = 'assets/orb/ORBvoc.txt'
        additions[vocab] = out / vocab
        for notice in (out / 'assets/orb/licenses').glob('*.txt'):
            additions[notice.relative_to(out).as_posix()] = notice
        assert 'assets/orb/licenses/ORB-SLAM3-GPLv3.txt' in additions
        assert 'assets/orb/licenses/ORB-SLAM3-notices.txt' in additions
        additions['assets/orb/licenses/999ROBOT.txt'] = root / 'LICENSE'

    # 2. Compile Android resources & link AndroidManifest.xml
    run(aapt2, 'compile', '--dir', 'src/res', '-o', 'resources.zip', cwd=work)
    run(
        aapt2, 'link', '-I', android_jar,
        '--manifest', 'src/AndroidManifest.xml',
        '--java', 'gen', '-A', 'src/assets',
        '-o', 'linked.apk',
        'resources.zip',
        cwd=work,
    )

    # 3. Compile all Android 10+ app classes & DEX for min-api 29
    all_sources = [p.relative_to(work) for folder in ('src/java', 'gen') for p in (work / folder).rglob('*.java')]
    run(javac, '--release', '8', '-encoding', 'UTF-8', '-classpath', android_jar, '-d', 'classes', *all_sources, cwd=work)
    # Host checks of non-framework math inside Android collectors, excluded from the APK.
    checks = sorted(p.relative_to(work) for p in (work / 'tests').glob('*Check.java'))
    if checks:
        cp = os.pathsep.join([str(work / 'test_classes'), str(android_jar)])
        run(javac, '--release', '8', '-encoding', 'UTF-8', '-classpath', android_jar,
            '-d', 'test_classes', *all_sources, *checks, cwd=work)
        for check in checks:
            run(java, '-Dfile.encoding=UTF-8', '-ea', '-cp', cp, pkg + '.' + check.stem, cwd=work)
    run(jdk / 'jar.exe', 'cf', 'app_classes.jar', '-C', 'classes', '.', cwd=work)
    run(
        java, '-cp', bt / 'lib/d8.jar', 'com.android.tools.r8.D8',
        '--release', '--min-api', '29', '--lib', android_jar,
        '--output', 'dex.zip', 'app_classes.jar',
        cwd=work,
    )

    with zipfile.ZipFile(work / 'dex.zip') as dex, zipfile.ZipFile(work / 'linked.apk', 'a') as apk:
        for name in dex.namelist():
            if name.endswith('.dex'):
                apk.writestr(name, dex.read(name), compress_type=zipfile.ZIP_DEFLATED)

        for name, file in additions.items():
            # Store native libraries directly. Align their data on 16 KiB boundaries.
            method = zipfile.ZIP_STORED if name.startswith('lib/') else zipfile.ZIP_DEFLATED
            apk.write(file, name, compress_type=method, compresslevel=3)

    # 4. Zipalign, sign & verify Android 10+ APK
    run(bt / 'zipalign.exe', '-f', '-P', '16', '4', 'linked.apk', 'aligned.apk', cwd=work)
    key.parent.mkdir(exist_ok=True)
    if not key.is_file():
        run(
            jdk / 'keytool.exe', '-genkeypair',
            '-keystore', key, '-storetype', 'JKS', '-alias', 'androiddebugkey',
            '-storepass', 'android', '-keypass', 'android',
            '-dname', 'CN=999ROBOT DGPS Debug,O=999ROBOT,C=CN',
            '-keyalg', 'RSA', '-keysize', '2048', '-validity', '10000', '-noprompt',
            cwd=work,
        )

    signer = bt / 'lib/apksigner.jar'
    run(
        java, '-jar', signer, 'sign',
        '--ks', key, '--ks-pass', 'pass:android', '--key-pass', 'pass:android',
        '--out', 'signed.apk', 'aligned.apk',
        cwd=work,
    )
    run(java, '-jar', signer, 'verify', '--min-sdk-version', '29', 'signed.apk', cwd=work)

    run(bt / 'zipalign.exe', '-c', '-P', '16', '4', 'signed.apk', cwd=work)
    badging = run(aapt, 'dump', 'badging', 'signed.apk', cwd=work, capture=True)
    assert f"package: name='{pkg}'".encode() in badging
    assert b"sdkVersion:'29'" in badging
    assert b"targetSdkVersion:'35'" in badging
    for permission in (b'RANGING', b'CAMERA', b'RECORD_AUDIO', b'BLUETOOTH_SCAN', b'NEARBY_WIFI_DEVICES'):
        assert b'android.permission.' + permission in badging

    with zipfile.ZipFile(work / 'signed.apk') as apk:
        assert set(n for n in apk.namelist() if n.startswith(('lib/', 'assets/orb/'))) == set(additions)
        if not lite:
            assert b"native-code: 'arm64-v8a'" in badging
            for name, file in additions.items():
                assert apk.getinfo(name).file_size == file.stat().st_size
            assert hashlib.sha256(apk.read(vocab)).hexdigest() == VOC_HASH
            assert apk.testzip() is None
        for sample in samples:
            assert apk.read('assets/' + sample.name) == sample.read_bytes()
    dest.mkdir(exist_ok=True)
    version = tree.getroot().attrib['{http://schemas.android.com/apk/res/android}versionName']
    suffix = '-lite' if lite else ''
    out_apk = dest / f'DualPhoneDgps-{version}{suffix}.apk'
    shutil.copyfile(work / 'signed.apk', out_apk)
    sha256 = hashlib.sha256(out_apk.read_bytes()).hexdigest()
    print(f'[SUCCESS] APK: {out_apk} | Size: {out_apk.stat().st_size} bytes | SHA256: {sha256}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lite', action='store_true', help='Portable Java APK without the arm64 ORB-SLAM3 engine')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='999robot-dgps-') as tmp:
        build(Path(tmp), lite=args.lite)
