import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import doctor


class DoctorTests(unittest.TestCase):
    def run_report(self, *args):
        with patch("sys.stdout", new_callable=io.StringIO) as out:
            code = doctor.main(["--json", *args])
        result = json.loads(out.getvalue())
        self.assertEqual(result["failed"], bool(code))
        self.assertEqual(result["schema_version"], 1)
        return code, {c["name"]: c["status"] for c in result["checks"]}

    @patch.object(doctor.metadata, "version", return_value="1.0")
    @patch.object(doctor, "probe", return_value="")
    def test_default_has_no_ros_or_spout_dependency(self, probe, version):
        code, checks = self.run_report()
        self.assertEqual(code, 0)
        self.assertNotIn("docker", checks)
        self.assertNotIn("spout", checks)
        self.assertTrue(all(c.args[0] == "tasklist.exe" for c in probe.call_args_list))

    @patch.object(doctor.metadata, "version", side_effect=doctor.metadata.PackageNotFoundError)
    def test_missing_packages(self, version):
        code, checks = self.run_report()
        self.assertEqual(code, 1)
        self.assertEqual(checks["xacro"], "fail")

    def test_relative_upm_and_invalid_manifest(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            files = {
                "ProjectSettings/ProjectVersion.txt": "m_EditorVersion: 2022.3.22f1",
                "Packages/com.vrchat.avatars/package.json": '{"name":"com.vrchat.avatars","version":"3.10.7"}',
                "Packages/manifest.json": '{"dependencies":{"dev.decwest.vrchat-ros2":"file:../local"}}',
                "local/package.json": '{"name":"dev.decwest.vrchat-ros2"}',
            }
            for name, data in files.items():
                path = root / name
                path.parent.mkdir(exist_ok=True, parents=True)
                path.write_text(data, encoding="utf-8")
            checks = {}
            doctor.project_checks(root, lambda k, v, _: checks.update({k: v}))
            self.assertEqual(checks, dict(project="ok", avatars="ok", unity_package="ok"))
            (root / "Packages/manifest.json").write_text("{", encoding="utf-8")
            doctor.project_checks(root, lambda k, v, _: checks.update({k: v}))
            self.assertEqual(checks["unity_package"], "fail")

    @patch.object(doctor, "probe")
    def test_session_never_plays(self, probe):
        for report, expected in [(None, "fail"), ("PAUSED", "fail"),
                                 ("state PAUSED\nready True\nscan_age_s unavailable", "ok"),
                                 ("state PAUSED\nready False", "warn")]:
            probe.return_value = report
            checks = {}
            doctor.session_checks(lambda k, v, _: checks.update({k: v}))
            self.assertEqual(checks["session"], expected)
            self.assertTrue(probe.call_args.args[-1].endswith("sim status"))
            if "scan_age_s" in checks:
                self.assertEqual(checks["scan_age_s"], "warn")

    @patch("subprocess.run", side_effect=subprocess.TimeoutExpired("docker", 1))
    def test_timeout(self, run):
        self.assertIsNone(doctor.probe("docker", "info"))

    @patch.object(doctor.metadata, "version", return_value="1.0")
    @patch("shutil.which", return_value="docker")
    @patch.object(doctor, "probe", return_value=None)
    def test_unreachable_docker(self, probe, which, version):
        code, checks = self.run_report("--ros")
        self.assertEqual((code, checks["docker"]), (1, "fail"))
        self.assertNotIn("image", checks)
