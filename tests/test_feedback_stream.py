import unittest
from unittest.mock import patch

import numpy as np

from dobot_api import DobotApiFeedBack, MyType


def frame(timestamp):
    data = np.zeros(1, dtype=MyType)
    data["len"] = MyType.itemsize
    data["TestValue"] = 0x123456789ABCDEF
    data["TimeStamp"] = timestamp
    return data.tobytes()


class FeedbackStreamTest(unittest.TestCase):
    def setUp(self):
        with patch("dobot_api.socket.socket"):
            self.client = DobotApiFeedBack("localhost", 30004)
        self.recv = self.client.socket_dobot.recv

    def test_fragmented_frame(self):
        data = frame(11)
        self.recv.side_effect = [data[:1], data[1:900], data[900:]]
        self.assertEqual(self.client.feedBackData().tobytes(), data)

    def test_latest_complete_frame_and_trailing_fragment(self):
        first, second, third = frame(1), frame(2), frame(3)
        self.recv.side_effect = [first + second + third[:35], third[35:]]
        result = self.client.feedBackData()
        self.assertEqual(self.recv.call_count, 1)
        self.assertEqual(result.tobytes(), second)
        self.assertEqual(self.client.feedBackData().tobytes(), third)
        self.assertEqual(result.tobytes(), second)

    def test_eof_during_frame(self):
        self.recv.side_effect = [frame(10)[:70], b""]
        with self.assertRaises(ConnectionError):
            self.client.feedBackData()
