import unittest
from unittest.mock import Mock, call

from ui import RobotUI


class AlarmDisplayTest(unittest.TestCase):
    def test_fallback_uses_reported_servo_ids(self):
        panel = RobotUI.__new__(RobotUI)
        panel.client_dash = Mock()
        panel.client_dash.GetError.return_value = {"errMsg": []}
        panel.client_dash.GetErrorID.return_value = (
            "0,{[[16],[8752,8992],[],[9040],[],[],[]]},GetErrorID();"
        )
        panel.alarm_controller_dict = {16: {}}
        panel.alarm_servo_dict = {8752: {}, 8992: {}, 9040: {}}
        panel.form_error = Mock()
        panel.display_error_info()
        self.assertEqual(panel.form_error.call_args_list, [
            call(16, panel.alarm_controller_dict, "Controller Error"),
            call(8752, panel.alarm_servo_dict, "Servo Error"),
            call(8992, panel.alarm_servo_dict, "Servo Error"),
            call(9040, panel.alarm_servo_dict, "Servo Error"),
        ])
