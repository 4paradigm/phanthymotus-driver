"""Stage a trusted local Mv3dRgbd Linux SDK ZIP for the Jetson camera container.

Only the new directory is written. No vendor code or installer is executed.
"""

import argparse
from pathlib import Path
import re
import shutil
import stat
from zipfile import BadZipFile, ZipFile


RGBD = "Mv3dRgbdSDK/lib/aarch64"
MVS = "MVS/lib/aarch64"
PACKAGE = "python/Mv3dRgbdImport"
NOTICE = "Res/license/Mv3dRgbdSDK_OpenSourceSoftware_Licenses.txt"
NOTICE_LIMIT = 2 * 1024 * 1024
# The original binding already imports os. The child supplies an absolute SDK
# root, so this standalone host tool never needs the container mount path.
OLD_PATH = b'"/opt/Mv3dRgbdSDK/lib/linux64/libMv3dRgbd.so"'
NEW_PATH = b'os.path.join(os.environ["MV3D_RGBD_SDK_PATH"], "lib/aarch64/libMv3dRgbd.so")'
LIBRARY = re.compile(r"lib[A-Za-z0-9_.+-]+\.so(?:\.\d+)*|[A-Za-z0-9_]+\.cti")


def _arm64_library(path):
    if not path.is_file():
        raise ValueError(f"Missing library: {path}")
    with path.open("rb") as stream:
        header = stream.read(64)
    # ELF64 little endian, ET_DYN, EM_AARCH64. Do not run ldd on a supplied SDK.
    if (len(header) != 64 or header[:7] != b"\x7fELF\x02\x01\x01"
            or header[16:20] != b"\x03\x00\xb7\x00"):
        raise ValueError(f"Expected an AArch64 shared object: {path}")


def _check_files(directory, *names):
    if directory.resolve(strict=True) != directory or not directory.is_dir():
        raise ValueError(f"Use a dedicated SDK directory: {directory}")
    for name in names:
        path = directory / name
        if (not path.is_file() or not path.resolve().is_relative_to(directory)
                or path.stat().st_size == 0):
            raise ValueError(f"Missing or external SDK file: {path}")
        if ".so" in name:
            _arm64_library(path)


def _staged_runtime(root):
    # The two SDK components look up their ini files next to the ARM64 libraries.
    _check_files(root / PACKAGE, "Mv3dRgbdApi.py", "Mv3dRgbdDefine.py")
    _check_files(root / RGBD, "libMv3dRgbd.so", "libMv3dCalibUtil.so",
                 "libMv3DDataProcess.so", "Mv3dRgbdCfg.ini")
    _check_files(root / MVS, "libMvCameraControl.so", "libMvUsb3vTL.so",
                 "libMediaProcess.so", "libusb-1.0.so.0", "CommonParameters.ini")


def _usb_config(data):
    # Retain the vendor's BOM, comments, line endings and other sections.
    lines = data.decode("utf-8-sig").splitlines(keepends=True)
    starts = [i for i, line in enumerate(lines) if line.strip() == "[U3V]"]
    if len(starts) != 1:
        raise ValueError("Expected one [U3V] section in CommonParameters.ini")
    start = starts[0]
    newline = "\r\n" if lines[start].endswith("\r\n") else "\n"
    lines[start] = "[U3V]" + newline
    for i in range(start + 1, len(lines)):
        if lines[i].lstrip().startswith("["):
            break
        if re.match(r"\s*TransferWays\s*=", lines[i], re.I):
            lines[i] = ""
    lines.insert(start + 1, "TransferWays=1" + newline)
    return "".join(lines).encode("utf-8-sig" if data.startswith(b"\xef\xbb\xbf") else "utf-8")


def _copy(archive, root):
    folders = {"Libs/aarch64": RGBD, "MVCC/Libs/aarch64": MVS,
               "Res/demo/python/Mv3dRgbdImport": PACKAGE}
    for folder in folders.values():
        (root / folder).mkdir(parents=True)
    total = 0
    for item in archive.infolist():
        folder, _, name = item.filename.rpartition("/")
        target = folders.get(folder)
        if item.filename == NOTICE:
            if item.file_size > NOTICE_LIMIT:
                raise ValueError(f"Oversized SDK notice: {item.filename}")
            target = "."
        elif target is None:
            continue
        elif target == PACKAGE:
            if name not in ("Mv3dRgbdApi.py", "Mv3dRgbdDefine.py"):
                continue
        elif name not in ("CommonParameters.ini", "Mv3dRgbdCfg.ini") and not LIBRARY.fullmatch(name):
            continue
        total += item.file_size
        if (stat.S_IFMT(item.external_attr >> 16) not in (0, stat.S_IFREG)
                or item.external_attr & 0x10  # DOS directory flag
                or not item.file_size or total > 128 * 1024 * 1024):
            raise ValueError(f"Invalid SDK member: {item.filename}")
        data = archive.read(item)
        if name == "Mv3dRgbdApi.py":
            if data.count(OLD_PATH) != 1:
                raise ValueError("Unrecognized Mv3dRgbdApi.py library path")
            data = data.replace(OLD_PATH, NEW_PATH)
        if name == "CommonParameters.ini":
            data = _usb_config(data)
        path = root / target / name
        with path.open("xb") as output:
            output.write(data)
        if LIBRARY.fullmatch(name):
            _arm64_library(path)

    # Mirror the four MVCC aliases with relative targets inside their bind mount.
    for lib in ("libMvCameraControl", "libMvUsb3vTL", "libMVGigEVisionSDK", "libMvCameraControlWrapper"):
        alias = root / MVS / (lib + ".so")
        if not alias.exists():
            versions = list(alias.parent.glob(alias.name + ".*"))
            if len(versions) != 1:
                raise ValueError(f"Expected one version of {alias.name}")
            alias.symlink_to(versions[0].name)
    if not any((root / RGBD).glob("libMv3DDataProcess.so.*")):
        raise ValueError("Missing versioned libMv3DDataProcess.so")
    for name in ("libavutil.so", "libswscale.so", "libFormatConversion.so"):
        _arm64_library(root / MVS / name)
    _staged_runtime(root.resolve(strict=True))


def stage(source, output):
    with ZipFile(source) as archive:
        output.mkdir(mode=0o700)  # Fail if the destination already exists, including a symlink.
        try:
            _copy(archive, output)
        except BaseException:
            shutil.rmtree(output)
            raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Trusted Mv3dRgbd Linux SDK ZIP")
    parser.add_argument("output", type=Path, help="New runtime directory outside the repository")
    args = parser.parse_args(argv)
    try:
        stage(args.archive, args.output)
    except (BadZipFile, OSError, RuntimeError, ValueError) as exc:
        parser.error(str(exc))
    print(args.output.resolve())


if __name__ == "__main__":
    main()
