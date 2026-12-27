import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import Mock, patch

import requests

from dobot_api import DobotApiDashboard
from get_error_example import RobotErrorMonitor


class ErrorMonitorTests(unittest.TestCase):
    def check_response(self, response):
        monitor = RobotErrorMonitor()
        monitor.dashboard = Mock(ip="localhost")
        monitor.dashboard.GetError.side_effect = lambda language: DobotApiDashboard.GetError(
            monitor.dashboard, language
        )
        output = io.StringIO()
        with patch("dobot_api.requests.post", return_value=Mock(status_code=200)), \
                patch("dobot_api.requests.get", side_effect=[response]), redirect_stdout(output):
            found = monitor.check_errors("en")
        return found, output.getvalue()

    def test_failed_or_empty_response_does_not_confirm_normal_status(self):
        bad_json = Mock(status_code=200)
        bad_json.json.side_effect = ValueError("invalid JSON")
        empty = Mock(status_code=200)
        empty.json.return_value = {"errMsg": []}
        for response in (requests.Timeout(), Mock(status_code=503), bad_json, empty):
            with self.subTest(response=response):
                found, text = self.check_response(response)
                self.assertFalse(found)
                self.assertNotIn("Robot status normal", text)
                self.assertNotIn("机器人状态正常", text)
                self.assertIn("No alarm entries", text)

    def test_reported_alarm_is_still_displayed(self):
        response = Mock(status_code=200)
        response.json.return_value = {"errMsg": [{"id": 123, "description": "fixture"}]}
        found, text = self.check_response(response)
        self.assertTrue(found)
        self.assertIn("123", text)
        self.assertIn("fixture", text)
