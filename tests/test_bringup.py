"""Check the Windows supervisor without VRChat, a GPU or a Docker daemon."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import bringup


class Desktop(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.model = Path(folder.name) / "ロボット test.urdf"
        self.model.write_text('<robot name="test"><link name="base_footprint"/>'
                              '<vrchat drive="differential" menu="Test"/></robot>')
        self.args = SimpleNamespace(model=self.model, name="test", image="test:local",
                                    namespace="/vrchat", spout="VRCSender1", dry_run=False,
                                    rviz=False, rviz_panel=False, depth_scan_height=None)

    def plan(self, pose, ns="/vrchat"):
        return bringup.commands(self.model, SimpleNamespace(pose=pose, desktop_pose=False), "test:local",
                                "test", ns, "VRCSender1")

    def test_urdf_controls_windows_processes(self):
        create, reader = self.plan(False)
        self.assertIsNone(reader)
        self.assertIn("127.0.0.1:19001:9001/udp", create)
        self.assertNotIn("127.0.0.1:9010:9010/udp", create)
        self.assertIn("service_namespace:=/vrchat", create)
        self.assertIn("vrchat.launch.py", create)
        self.assertNotIn("DISPLAY=:0", create)
        self.assertIn(f"{self.model}:/model.urdf:ro", create)
        create, reader = self.plan(True, "gzserver/")
        self.assertIn("service_namespace:=/gzserver", create)
        self.assertIn("127.0.0.1:9010:9010/udp", create)
        self.assertIn(str(self.model), reader)
        self.assertIn("VRCSender1", reader)
        self.assertNotIn("--csv", reader)
        for ns in ("", "/", "foo//bad", "foo bar", "1bad"):
            with self.assertRaises(ValueError):
                self.plan(False, ns)

    def test_desktop_marker(self):
        create, reader = bringup.commands(self.model, SimpleNamespace(pose=True, desktop_pose=True),
                                          "demo", "test", "/vrchat", "")
        self.assertIn("127.0.0.1:9010:9010/udp", create)
        self.assertIn(str(self.model), reader)
        self.assertNotIn("--spout", reader)

    def test_height_band(self):
        args = (self.model, SimpleNamespace(pose=True, desktop_pose=False, camera="/camera"), "demo",
                "test", "/vrchat", "sender")
        create, _ = bringup.commands(*args, depth_scan_height=(.2, .4))
        self.assertIn("depth_scan_height:=0.2,0.4", create)
        create, _ = bringup.commands(*args, depth_scan_height="center")
        self.assertIn("depth_scan_height:=center", create)
        for pair in ((1, 1), (.5, .1), (0, float("inf")), (float("nan"), 0)):
            with self.assertRaises(ValueError):
                bringup.commands(*args, depth_scan_height=pair)
        args[1].camera = ""
        with self.assertRaises(ValueError):
            bringup.commands(*args, depth_scan_height=(.2, .4))

    def test_dry_run_has_no_side_effects(self):
        self.args.dry_run = True
        with patch.object(bringup, "socket") as net, patch.object(bringup, "subprocess") as processes:
            self.assertEqual(bringup.run(self.args), 0)
            net.socket.assert_not_called()
            processes.check_output.assert_not_called()
            processes.Popen.assert_not_called()

    def test_gui_mounts_prepared_package_via_wsl(self):
        model = self.model.parent / "demo" / "urdf" / "robot.urdf"
        with patch.object(bringup.sys, "platform", "win32"), patch.object(
                bringup.subprocess, "check_output", return_value="/mnt/c/robot assets/demo\n"):
            for panel in (True, False):
                cmd, reader = bringup.commands(model, SimpleNamespace(pose=False), "viewer",
                                               "robot", "/vrchat", "", rviz=True, panel=panel)
                self.assertIsNone(reader)
                self.assertEqual(cmd[:4], ["wsl.exe", "--exec", "docker", "create"])
                self.assertIn("/mnt/c/robot assets/demo:/models/demo:ro", cmd)
                self.assertIn("model_file:=/models/demo/urdf/robot.urdf", cmd)
                self.assertIn("rviz_panel:=true" if panel else "rviz:=true", cmd)
        with self.assertRaises(ValueError):
            bringup.commands(self.model, SimpleNamespace(pose=False), "viewer",
                             "robot", "/vrchat", "", rviz=True)

    def test_cleanup_uses_only_created_id(self):
        cid = "a" * 64
        with patch.object(bringup, "socket"), patch.object(bringup, "subprocess") as processes, \
                patch.object(bringup, "relay", side_effect=KeyboardInterrupt):
            processes.check_output.return_value = cid
            processes.Popen.return_value = Mock()
            processes.Popen.return_value.poll.return_value = None
            with self.assertRaises(KeyboardInterrupt):
                bringup.run(self.args)
            self.assertEqual([call.args[0] for call in processes.run.call_args_list],
                             [["docker", "stop", "-t", "12", cid], ["docker", "rm", cid]])

    def test_busy_osc_does_not_start_docker(self):
        with patch.object(bringup, "socket") as net, patch.object(bringup, "subprocess") as processes:
            net.socket.return_value.__enter__.return_value.bind.side_effect = OSError()
            with self.assertRaisesRegex(RuntimeError, "9001"):
                bringup.run(self.args)
            processes.check_output.assert_not_called()
            processes.run.assert_not_called()
