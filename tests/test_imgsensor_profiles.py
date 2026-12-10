#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host contract checks for the V4L2 camera board profile. No GKI tree required."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import unittest

VENDOR = Path(__file__).resolve().parents[1]
SENSOR = VENDOR / "mtkcam/imgsensor/src-v4l2"
TABLE = VENDOR / "mtkcam/cam_cal/src_v4l2/custom/cam_cal_list.c"


def fail(message):
    raise ValueError(message)


def host_rules(device, omit_makefile=None):
    """Exercise this package's Python-compatible Starlark with host glob/DDK stubs."""
    targets = {}
    def glob(patterns):
        # Bazel glob returns sorted unique relative names from the package.
        return sorted({
            path.relative_to(SENSOR).as_posix()
            for pattern in patterns
            for path in SENSOR.glob(pattern + "/*" if pattern.endswith("/**") else pattern)
            if path.is_file() and path.relative_to(SENSOR).as_posix() != omit_makefile
        })
    def target(**kwargs):
        targets[kwargs["name"]] = kwargs
    def noop(*args, **kwargs):
        pass
    rule = dict(fail=fail, load=noop, glob=glob, package=noop, filegroup=noop,
                print=noop, define_mgk_ddk_ko=target, ddk_headers=noop,
                TARGET_DEVICE=device, kernel_version="6.18")
    for path in (SENSOR / "sensor_profiles.bzl", SENSOR / "BUILD.bazel"):
        exec(compile(path.read_text(), str(path), "exec"), rule)
    return rule, targets["imgsensor"]


class CameraProfileTest(unittest.TestCase):
    def test_selected_board_sensors_are_registered_and_compiled(self):
        rule, target = host_rules("x6871")
        names = re.findall(r"E\(([^)]+)\)", target["local_defines"][0])
        for sensor in rule["_BOARD_REQUIRED"]["x6871"]:
            self.assertEqual(names.count(sensor), 1)
            self.assertTrue(any(p.endswith(".c") and p.split("/")[-2:-1] == [sensor]
                                for p in target["srcs"]))
        self.assertEqual(host_rules("")[1], target)

    def test_contract_rejects_missing_duplicate_and_source_less_required(self):
        with self.assertRaisesRegex(ValueError, "required sensor gc32e1_mipi_raw"):
            host_rules("x6871", "common/gc32e1_mipi_raw/Makefile")
        rule, target = host_rules("x6871")
        names = rule["registered_sensors"]
        validate = rule["checked_imgsensor_entries"]
        with self.assertRaisesRegex(ValueError, "required sensor gc32e1_mipi_raw"):
            validate("x6871", names + ["gc32e1_mipi_raw"], rule["sensor_srcs"])
        with self.assertRaisesRegex(ValueError, "required sensor gc32e1_mipi_raw"):
            validate("x6871", names, [p for p in rule["sensor_srcs"] if "/gc32e1_mipi_raw/" not in p])
        with self.assertRaisesRegex(ValueError, "No src-v4l2 imgsensor profile"):
            host_rules("unregistered-test-target")

    def test_cam_cal_table_on_and_off(self):
        # Preprocess the real table without the kernel headers. IS_ENABLED() on
        # this bool is true for 1 and false for an undefined Kconfig symbol.
        cc = os.environ.get("CPP", "cpp")
        if shutil.which(cc) is None:
            self.fail("Install cpp or set CPP to a preprocessor executable")
        body = re.sub(r'^\s*#include[^\n]*', '', TABLE.read_text(), flags=re.M)
        rows = []
        for enabled in (False, True):
            args = [cc, "-P", "-nostdinc", "-DIS_ENABLED(x)=(x)"]
            if enabled:
                args.append("-DCONFIG_TRAN_CAM_CAL_X6871=1")
            source = subprocess.run(args + ["-"], input=body, text=True, capture_output=True, check=True).stdout
            rows.append(re.findall(r'\{(\w+_SENSOR_ID),[^}]+\}', source))
        off, on = rows
        board = ["GC32E1_SENSOR_ID", "S5KHM6SX_SENSOR_ID"]
        self.assertTrue(off)
        self.assertEqual([s for s in on if s in board], board)
        self.assertFalse(set(board).intersection(off))
        self.assertEqual(off, [s for s in on if s not in board])


if __name__ == "__main__":
    unittest.main()
