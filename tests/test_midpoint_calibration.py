"""Calibration protocol regressions; all serial operations are simulated."""
import unittest
from unittest.mock import patch

import gripper
import gripper_cal


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


class Packet:
    def __init__(self, readings, failure=None):
        self.readings = iter(readings)
        self.last = None
        self.writes = []
        self.read_count = 0
        self.failure = failure

    def write1ByteTxRx(self, sid, address, value):
        self.writes.append((sid, address, value))
        return (-1001, 0) if self.failure == (address, value) else (0, 0)

    write2ByteTxRx = write1ByteTxRx

    def ReadPos(self, sid):
        self.read_count += 1
        self.last = next(self.readings, self.last)
        return self.last


class MidpointCalibrationTests(unittest.TestCase):
    def run_calibration(self, readings, failure=None, succeeds=True):
        clock = Clock()
        bus = gripper.ServoBus('/dev/mock-servo', 1000000)
        bus.packet = Packet(readings, failure)
        with patch.object(gripper.time, 'monotonic', clock.monotonic), \
                patch.object(gripper.time, 'sleep', clock.sleep):
            if succeeds:
                bus.configure_position_mode(1)
                bus.set_current_position_as_middle(1)
            else:
                with self.assertRaises(gripper.GripperError) as context:
                    bus.configure_position_mode(1)
                    bus.set_current_position_as_middle(1)
                if failure is None:
                    self.assertIn('/dev/mock-servo ID 1', str(context.exception))
        self.assertEqual(bus.packet.writes[0], (1, 40, 0))
        self.assertNotIn((1, 40, 1), bus.packet.writes)
        self.assertEqual(bus.packet.writes.count((1, 40, 128)), 1)
        self.assertEqual((1, 42, 2048) in bus.packet.writes,
                         succeeds or failure == (42, 2048))
        self.assertLess(clock.now, 2.1)
        return bus.packet

    def test_stable_midpoint_requires_three_readings(self):
        packet = self.run_calibration([(2048, 0, 0)])
        self.assertEqual(packet.read_count, 3)
        self.assertEqual(packet.writes[-1], (1, 42, 2048))

    def test_delayed_position_update_is_confirmed_without_resending_midpoint(self):
        packet = self.run_calibration([(2332, 0, 0)] * 5 + [(2048, 0, 0)])
        self.assertEqual(packet.read_count, 8)

    def test_transient_read_errors_are_retried(self):
        for reading in ((0, -3001, 0), (2048, 0, 1)):
            with self.subTest(reading=reading):
                packet = self.run_calibration([reading, (2048, 0, 0)])
                self.assertEqual(packet.read_count, 4)

    def test_outliers_and_errors_reset_consecutive_confirmation(self):
        for reading in ((2332, 0, 0), (0, -3001, 0)):
            with self.subTest(reading=reading):
                packet = self.run_calibration([(2048, 0, 0)] * 2 + [reading, (2048, 0, 0)])
                self.assertEqual(packet.read_count, 6)

    def test_persistent_wrong_position_or_errors_fail_without_updating_goal(self):
        for reading in ((2332, 0, 0), (0, -3001, 0), (2048, 0, 1)):
            with self.subTest(reading=reading):
                self.run_calibration([reading], succeeds=False)

    def test_failed_midpoint_write_does_not_continue(self):
        packet = self.run_calibration([(2048, 0, 0)], failure=(40, 128), succeeds=False)
        self.assertEqual(packet.read_count, 0)

    def test_failed_hold_goal_write_is_reported(self):
        self.run_calibration([(2048, 0, 0)], failure=(42, 2048), succeeds=False)

    def test_original_position_tolerance_is_preserved(self):
        for position in (2044, 2052):
            with self.subTest(position=position):
                self.run_calibration([(position, 0, 0)])
        for position in (2043, 2053):
            with self.subTest(position=position):
                self.run_calibration([(position, 0, 0)], succeeds=False)

    def test_two_servos_share_one_bus_and_close_it(self):
        clock = Clock()
        instances = []

        class Bus(gripper.ServoBus):
            def open(self):
                self.packet = Packet([(2048, 0, 0)])
                self.opened = True
                instances.append(self)

            def close(self):
                self.opened = False

        config = {'servos': [{'serial_port': '/dev/mock-servo', 'baudrate': 1000000,
                              'servo_id': sid} for sid in (1, 2)]}
        with patch.object(gripper_cal, 'ServoBus', Bus), \
                patch.object(gripper.time, 'monotonic', clock.monotonic), \
                patch.object(gripper.time, 'sleep', clock.sleep):
            gripper_cal.configure_position_mode(config)
        self.assertEqual(len(instances), 1)
        self.assertFalse(instances[0].opened)
        for sid in (1, 2):
            writes = [entry for entry in instances[0].packet.writes if entry[0] == sid]
            self.assertEqual(writes[0], (sid, 40, 0))
            self.assertEqual(writes[-1], (sid, 42, 2048))
            self.assertEqual(writes.count((sid, 40, 128)), 1)

    def test_failed_initialization_closes_the_bus(self):
        clock = Clock()
        instances = []

        class Bus(gripper.ServoBus):
            def open(self):
                self.packet = Packet([(2332, 0, 0)])
                self.opened = True
                instances.append(self)

            def close(self):
                self.opened = False

        config = {'servos': [{'serial_port': '/dev/mock-servo', 'baudrate': 1000000,
                              'servo_id': 1}, None]}
        with patch.object(gripper_cal, 'ServoBus', Bus), \
                patch.object(gripper.time, 'monotonic', clock.monotonic), \
                patch.object(gripper.time, 'sleep', clock.sleep):
            with self.assertRaises(gripper.GripperError):
                gripper_cal.configure_position_mode(config)
        self.assertFalse(instances[0].opened)


if __name__ == '__main__':
    unittest.main()
