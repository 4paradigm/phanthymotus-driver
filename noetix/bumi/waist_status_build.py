"""Build the read-only helper against the SDK's own Cyclone DDS.

The bundled C++ header lacks its companion implementation. Use the SDK's
C generator and compare every generated XTypes blob to the shipped header.
Wire schema and verification approach informed by driver PR #448 (7098dfaf).
"""
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


SCHEMA = """
module RobotStatus {
    struct ImuData {
        double ori[4], ori_cov[9], angular_vel[3], angular_vel_cov[9];
        double linear_acc[3], linear_acc_cov[9];
    };
    struct JoyData { double axes[2]; long button[14]; };
    struct MotorState {
        double pos, vel, tau;
        unsigned short motor_id, error;
        long temperature;
    };
    struct BmsState {
        unsigned short battery_temp, battery_alarm, battery_soc, battery_soh;
    };
    struct MotorStateArray {
        sequence<MotorState, 21> motorstates;
        long long timestamp;
    };
    struct StatusData {
        ImuData imudata;
        JoyData joydata;
        BmsState bmsdata;
        unsigned short workmode;
        MotorStateArray motorstatearray;
    };
};
"""


def verify_schema(header, generated):
    def octets(text):
        return bytes(int(n, 16) for n in re.findall(r"0x([0-9a-fA-F]{2})", text))

    cpp = r"TopicTraits<::RobotStatus::(\w+)>::type_(info|map)_blob\(\)\s*\{(.*?)return blob;"
    c = r"#define TYPE_(INFO|MAP)_CDR_RobotStatus_(\w+)\s+[^{]+\{([^}]+)\}"
    expected = {(name, kind): octets(body)
                for name, kind, body in re.findall(cpp, header, re.S)}
    actual = {(name, kind.lower()): octets(body)
              for kind, name, body in re.findall(c, generated)}
    if len(expected) != 12 or not all(expected.values()) or expected != actual:
        raise RuntimeError("RobotStatus schema differs from the bundled SDK")


def build(sdk, executable):
    runtime = sdk.resolve() / "dds" / platform.machine()
    lib = runtime / "lib"
    source = Path(__file__).with_name("waist_status.cpp").resolve()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        idlc = root / "idlc"
        shutil.copyfile(runtime / "bin/idlc", idlc)
        idlc.chmod(0o700)
        (root / "Robot_status.idl").write_text(SCHEMA)
        subprocess.run([idlc, "-l", "c", "-n", "false", "-x", "final", "Robot_status.idl"],
                       env={**os.environ, "LD_LIBRARY_PATH": str(lib)}, cwd=root, check=True)
        verify_schema((sdk / "include/Robot_status.hpp").read_text(),
                      (root / "Robot_status.c").read_text())
        include = ["-I", runtime / "include", "-I", root]
        subprocess.run(["cc", "-std=gnu11", *include, "-c", "Robot_status.c"],
                       cwd=root, check=True)
        subprocess.run(["g++", "-std=c++17", "-Os", "-s", *include, source,
                        "Robot_status.o", lib / "libddsc.so", "-pthread",
                        "-o", executable.resolve()], cwd=root, check=True)


if __name__ == "__main__":
    build(Path(sys.argv[1]), Path(sys.argv[2]))
