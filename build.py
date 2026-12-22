"""Zero-Gradle Android 10+ (API 29 ~ 35) Builder & Automated Accuracy Test Gate for 999ROBOT-Dual-Phone-DGPS."""
from pathlib import Path
from xml.etree import ElementTree as ET
import hashlib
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


def build(work: Path):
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

    shutil.copytree(src, work / 'src')
    shutil.copytree(root / 'tests', work / 'tests')
    (work / 'test_classes').mkdir()
    (work / 'classes').mkdir()

    # 1. Compile & run pure-Java Dual-Phone DGPS solver & 4-scenario accuracy judgment suite
    pure_java_core = [
        'src/java/com/robot999/dgps/RawGnssTypes.java',
        'src/java/com/robot999/dgps/BroadcastEphemeris.java',
        'src/java/com/robot999/dgps/DgpsFrameCodec.java',
        'src/java/com/robot999/dgps/PrecisionJudge.java',
        'src/java/com/robot999/dgps/DgpsEngine.java',
        'tests/DgpsEngineAccuracyTest.java',
    ]
    run(javac, '-encoding', 'UTF-8', '-d', 'test_classes', *pure_java_core, cwd=work)
    run(java, '-Dfile.encoding=UTF-8', '-ea', '-cp', 'test_classes', pkg + '.DgpsEngineAccuracyTest', cwd=work)

    # 2. Compile Android resources & link AndroidManifest.xml
    run(aapt2, 'compile', '--dir', 'src/res', '-o', 'resources.zip', cwd=work)
    run(
        aapt2, 'link', '-I', android_jar,
        '--manifest', 'src/AndroidManifest.xml',
        '--java', 'gen',
        '-o', 'linked.apk',
        'resources.zip',
        cwd=work,
    )

    # 3. Compile all Android 10+ app classes & DEX for min-api 29
    all_sources = [p.relative_to(work) for folder in ('src/java', 'gen') for p in (work / folder).rglob('*.java')]
    run(javac, '--release', '8', '-encoding', 'UTF-8', '-classpath', android_jar, '-d', 'classes', *all_sources, cwd=work)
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

    # 4. Zipalign, sign & verify Android 10+ APK
    run(bt / 'zipalign.exe', '-f', '4', 'linked.apk', 'aligned.apk', cwd=work)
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

    badging = run(aapt, 'dump', 'badging', 'signed.apk', cwd=work, capture=True)
    assert f"package: name='{pkg}'".encode() in badging
    assert b"sdkVersion:'29'" in badging

    dest.mkdir(exist_ok=True)
    version = tree.getroot().attrib['{http://schemas.android.com/apk/res/android}versionName']
    out_apk = dest / f'DualPhoneDgps-{version}.apk'
    shutil.copyfile(work / 'signed.apk', out_apk)
    sha256 = hashlib.sha256(out_apk.read_bytes()).hexdigest()
    print(f'[SUCCESS] APK: {out_apk} | Size: {out_apk.stat().st_size} bytes | SHA256: {sha256}')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='999robot-dgps-') as tmp:
        build(Path(tmp))
