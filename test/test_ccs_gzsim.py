"""Regression tests for the CCS Gazebo magnetometer startup contract.

These run the real ``px4-rc.ccs_mag`` shell helper through ``/bin/sh`` with a
stubbed ``param`` command, so the production decision logic is exercised without
starting Gazebo, PX4 or a real parameter backend.
"""

import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path


PX4_ROOT = Path(__file__).resolve().parents[1]
INIT_DIR = PX4_ROOT / "ROMFS/px4fmu_common/init.d-posix"
HELPER = INIT_DIR / "px4-rc.ccs_mag"
GZSIM_RC = INIT_DIR / "px4-rc.gzsim"

PARAM_STUB = """#!/bin/sh
store=$PARAM_STORE

# Effective value: an explicit PX4_PARAM_* override wins over the stored value,
# matching PX4 where rcS applies PX4_PARAM_* before the simulator rc file runs.
current() {
  if env | grep -q "^PX4_PARAM_$1="; then
    env | grep "^PX4_PARAM_$1=" | tail -n 1 | cut -d= -f2-
  else
    grep "^$1=" "$store" 2>/dev/null | tail -n 1 | cut -d= -f2-
  fi
}

cmd=$1
shift
case "$cmd" in
  set)
    name=$1
    value=$2
    grep -v "^$name=" "$store" > "$store.tmp" 2>/dev/null || true
    mv "$store.tmp" "$store"
    printf '%s=%s\\n' "$name" "$value" >> "$store"
    ;;
  compare)
    if [ "$1" = "-s" ]; then shift; fi
    name=$1
    shift
    cur=$(current "$name")
    [ -z "$cur" ] && exit 1
    for cand in "$@"; do
      if [ "$cur" = "$cand" ]; then exit 0; fi
    done
    exit 1
    ;;
  show)
    if [ "$1" = "-q" ]; then shift; fi
    current "$1"
    ;;
  *)
    echo "unknown param command: $cmd" >&2
    exit 2
    ;;
esac
"""


class CcsMagContractTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="ccs_mag_"))
        self.bin = self.tmp / "bin"
        self.bin.mkdir()
        param = self.bin / "param"
        param.write_text(PARAM_STUB, encoding="utf-8")
        param.chmod(param.stat().st_mode | stat.S_IEXEC | stat.S_IXGRP | stat.S_IXOTH)
        self.store = self.tmp / "params"
        self.store.write_text("", encoding="utf-8")
        self.driver = self.tmp / "driver.sh"
        self.driver.write_text('. "$HELPER"\necho DRIVER_DONE\n', encoding="utf-8")

    def _run(self, world, extra_env=None, seed=""):
        self.store.write_text(seed, encoding="utf-8")
        env = {key: value for key, value in os.environ.items()
               if not key.startswith("PX4_PARAM_")}
        env["PATH"] = f"{self.bin}:{env.get('PATH', '')}"
        env["PARAM_STORE"] = str(self.store)
        env["HELPER"] = str(HELPER)
        if world is not None:
            env["PX4_GZ_WORLD"] = world
        if extra_env:
            env.update(extra_env)
        return subprocess.run(
            ["/bin/sh", str(self.driver)], capture_output=True, text=True, env=env,
        )

    def _values(self):
        values = {}
        for line in self.store.read_text(encoding="utf-8").splitlines():
            if "=" in line:
                name, value = line.split("=", 1)
                values[name] = value
        return values

    def test_ccs_world_applies_the_contract(self):
        result = self._run("ccs_open_water_crop")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("DRIVER_DONE", result.stdout)
        self.assertEqual(self._values(), {
            "SIM_GZ_MAG_FRM": "1", "EKF2_DECL_TYPE": "2", "EKF2_MAG_DECL": "-6.28",
        })

    def test_stale_saved_declination_is_corrected(self):
        result = self._run("ccs_open_water_crop", seed="EKF2_MAG_DECL=-7.109069\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self._values()["EKF2_MAG_DECL"], "-6.28")
        self.assertIn("EKF2_MAG_DECL=-6.28", result.stdout)

    def test_other_worlds_are_untouched(self):
        result = self._run("rover", seed="EKF2_MAG_DECL=-7.109069\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self._values(), {"EKF2_MAG_DECL": "-7.109069"})
        self.assertNotIn("ccs_open_water_crop magnetometer", result.stdout)

    def test_conflicting_explicit_override_is_rejected(self):
        result = self._run("ccs_open_water_crop", {"PX4_PARAM_EKF2_MAG_DECL": "-7.0"})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("conflicts", result.stdout)
        self.assertNotIn("DRIVER_DONE", result.stdout)
        self.assertEqual(self._values(), {})

    def test_matching_explicit_override_is_respected(self):
        result = self._run("ccs_open_water_crop", {"PX4_PARAM_EKF2_MAG_DECL": "-6.28"})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("DRIVER_DONE", result.stdout)
        values = self._values()
        self.assertEqual(values["SIM_GZ_MAG_FRM"], "1")
        self.assertEqual(values["EKF2_DECL_TYPE"], "2")
        self.assertNotIn("EKF2_MAG_DECL", values)

    def test_gzsim_applies_contract_after_world_resolution(self):
        text = GZSIM_RC.read_text(encoding="utf-8")
        self.assertIn(". px4-rc.ccs_mag", text)
        resolved = text.index("PX4_GZ_WORLD=${gz_world}")
        applied = text.index(". px4-rc.ccs_mag")
        started = text.index("gz_bridge start")
        self.assertLess(resolved, applied)
        self.assertLess(applied, started)


if __name__ == "__main__":
    unittest.main()
