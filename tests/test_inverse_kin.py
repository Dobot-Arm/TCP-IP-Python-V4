import unittest
from unittest.mock import Mock, patch

from dobot_api import DobotApiDashboard


class TestInverseKin(unittest.TestCase):
    def setUp(self):
        # Exercise the real dashboard API without opening a network connection.
        with patch("dobot_api.socket.socket"):
            self.dashboard = DobotApiDashboard("192.0.2.1", 29999)
        self.addCleanup(self.dashboard.close)
        self.response = "0,{1,2,3,4,5,6},InverseKin();"
        self.dashboard.sendRecvMsg = Mock(return_value=self.response)
        self.pose = (473, -141, 469, -180, 0, -90)
        self.command = (
            "InverseKin(473.000000,-141.000000,469.000000,"
            "-180.000000,0.000000,-90.000000"
        )
        self.joints = "{0,0,-90,0,90,0}"

    def test_reference_joint_keyword_uses_protocol_case(self):
        response = self.dashboard.InverseKin(
            *self.pose, useJointNear=1, JointNear=self.joints
        )

        self.dashboard.sendRecvMsg.assert_called_once_with(
            self.command + ",useJointNear=1,jointNear=" + self.joints + ")"
        )
        self.assertEqual(response, self.response)

    def test_reference_joint_positional_argument(self):
        self.dashboard.InverseKin(*self.pose, -1, -1, 1, self.joints)

        self.dashboard.sendRecvMsg.assert_called_once_with(
            self.command + ",useJointNear=1,jointNear=" + self.joints + ")"
        )

    def test_reference_joints_with_user_and_tool(self):
        self.dashboard.InverseKin(
            *self.pose, user=1, tool=2, useJointNear=1, JointNear=self.joints
        )

        self.dashboard.sendRecvMsg.assert_called_once_with(
            self.command
            + ",user=1,tool=2,useJointNear=1,jointNear="
            + self.joints
            + ")"
        )

    def test_optional_parameters_are_omitted_by_default(self):
        self.dashboard.InverseKin(*self.pose)

        self.dashboard.sendRecvMsg.assert_called_once_with(self.command + ")")

    def test_empty_reference_joints_are_omitted(self):
        self.dashboard.InverseKin(*self.pose, useJointNear=0, JointNear="")

        self.dashboard.sendRecvMsg.assert_called_once_with(
            self.command + ",useJointNear=0)"
        )


if __name__ == "__main__":
    unittest.main()
