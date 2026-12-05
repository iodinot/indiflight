"""Build the PX4 v1.16.0 estimator core outside the PX4 application."""
import argparse
import concurrent.futures
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parent
FEATURES = ("AIRSPEED AUX_GLOBAL_POSITION AUXVEL BAROMETER BARO_COMPENSATION "
            "DRAG_FUSION EXTERNAL_VISION GNSS GNSS_YAW GRAVITY_FUSION MAGNETOMETER "
            "OPTICAL_FLOW RANGE_FINDER SIDESLIP TERRAIN WIND").split()
TYPES = {"uint64": "uint64_t", "uint32": "uint32_t", "uint8": "uint8_t",
         "float64": "double", "float32": "float", "bool": "bool"}


def generate_aid_messages(px4, output):
    topics = output / "uORB/topics"
    topics.mkdir(parents=True, exist_ok=True)
    for dimensions in (1, 2, 3):
        name = f"estimator_aid_source{dimensions}d"
        fields = []
        for line in (px4 / f"msg/EstimatorAidSource{dimensions}d.msg").read_text().splitlines():
            line = line.partition("#")[0].strip()
            if line:
                kind, array, field = re.fullmatch(r"(\w+)(\[\d+\])?\s+(\w+)", line).groups()
                fields.append(f"    {TYPES[kind]} {field}{array or ''};")
        (topics / (name + ".h")).write_text(
            f"#pragma once\n#include <stdint.h>\nstruct {name}_s {{\n"
            + "\n".join(fields) + "\n};\n", encoding="utf-8")


def sources(px4, ekf):
    manifest = (ekf / "CMakeLists.txt").read_text()
    units = re.findall(r"^\s*([\w/]+\.cpp)\s*\)?\s*$", manifest, re.M)
    units += re.findall(r"list\(APPEND EKF_SRCS ([\w/]+\.cpp)\)", manifest)
    libraries = ["src/lib/geo/geo.cpp", "src/lib/lat_lon_alt/lat_lon_alt.cpp",
                 "src/lib/world_magnetic_model/geo_mag_declination.cpp",
                 "src/lib/atmosphere/atmosphere.cpp"]
    units += ["yaw_estimator/EKFGSF_yaw.cpp", "output_predictor/output_predictor.cpp",
              "bias_estimator/bias_estimator.cpp"]
    return [ekf / item for item in dict.fromkeys(units)] + [px4 / item for item in libraries]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--px4", type=Path, required=True)
    parser.add_argument("--arm-bin", type=Path)
    parser.add_argument("--zig", type=Path)
    parser.add_argument("--native", action="store_true")
    parser.add_argument("-j", type=int, default=4)
    args = parser.parse_args()
    if sum(map(bool, (args.zig, args.arm_bin, args.native))) != 1:
        parser.error("choose --arm-bin, --zig or --native")
    px4 = args.px4.resolve()
    ekf = px4 / "src/modules/ekf2/EKF"
    out = ROOT / "build" / ("h743" if args.arm_bin else "host")
    out.mkdir(exist_ok=True, parents=True)
    generate_aid_messages(px4, out)
    if args.zig:
        compile_cmd = [args.zig, "c++", "-target", "x86_64-windows-gnu"]
        archive_cmd = [args.zig, "ar"]
    elif args.native:
        compile_cmd = ["g++"]
        archive_cmd = ["ar"]
    else:
        compile_cmd = [args.arm_bin / "arm-none-eabi-g++", "-mcpu=cortex-m7", "-mthumb",
                       "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fcheck-new", "-fstack-usage"]
        archive_cmd = [args.arm_bin / "arm-none-eabi-ar"]
    flags = ["-std=gnu++17", "-O2", "-fno-exceptions", "-fno-rtti", "-fno-associative-math",
             "-ffunction-sections", "-fdata-sections", "-DNDEBUG", "-DMODULE_NAME=indiflight_ekf2"]
    flags += ["-DCONFIG_EKF2_" + feature for feature in FEATURES]
    flags += ["-I" + str(path) for path in [ROOT / "platform", out, ekf, ekf / "python",
                                            px4 / "src", px4 / "src/lib", px4 / "src/lib/matrix"]]
    flags += ["-include", "px4_platform_common/defines.h"]
    units = sources(px4, ekf) + [ROOT / "platform/aux_global.cpp", ROOT / "indiflight_ekf2.cpp"]
    if args.arm_bin:
        units.append(ROOT / "platform/board_allocation.cpp")
    def compile_one(src):
        obj = out / (src.stem + ".o")
        subprocess.run([*compile_cmd, *flags, "-c", src, "-o", obj], check=True)
        return obj
    if len(set(p.stem for p in units)) != len(units):
        raise ValueError("object filenames collide")
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.j) as pool:
        objects = list(pool.map(compile_one, units))
    archive = out / "libpx4_ekf2.a"
    candidate = archive.with_suffix(".tmp")
    candidate.unlink(missing_ok=True)
    subprocess.run([*archive_cmd, "rcs", candidate, *objects], check=True)
    candidate.replace(archive)
    print(f"{len(objects)} compilation units, {len(FEATURES)} compile-time features: {archive}")


if __name__ == "__main__":
    main()
