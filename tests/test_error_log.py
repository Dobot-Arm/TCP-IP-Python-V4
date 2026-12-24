import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from get_error_example import RobotErrorMonitor


class ErrorLogTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(directory.name)
        self.monitor = RobotErrorMonitor()
        self.monitor.dashboard = Mock()
        self.monitor.dashboard.GetError.side_effect = [
            {"errMsg": [{"id": 1}]}, {"errMsg": [{"id": 2}]}
        ]

    @patch("get_error_example.time.strftime", return_value="20260101_000000")
    def test_automatic_names_preserve_both_reports(self, _clock):
        self.monitor.save_error_log()
        self.monitor.save_error_log()
        files = sorted(Path(".").glob("robot_errors_*.json"))
        self.assertEqual(len(files), 2)
        reports = [json.loads(f.read_text(encoding="utf-8")) for f in files]
        self.assertEqual([r["errMsg"][0]["id"] for r in reports], [1, 2])

    def test_explicit_name_still_replaces_the_report(self):
        self.monitor.save_error_log("chosen.json")
        self.monitor.save_error_log("chosen.json")
        report = json.loads(Path("chosen.json").read_text(encoding="utf-8"))
        self.assertEqual(report["errMsg"][0]["id"], 2)
