"""0xC174: the stock 0xC171 camera owner with the Bolt 2017 steering limits.

The recorded 2020 Suburban saturated the 300-unit (3 Nm) GM limit in ordinary curves
while the PSCM delivered the commanded torque, so this word raises only the steering
limits. Every other camera-stock rule is shared with 0xC171.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.gm.values import CAR, DBC
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

STOCK = 0xC171
SUBURBAN = 0xC174
LIMITS = {STOCK: (300, 10, 15), SUBURBAN: (450, 15, 34)}  # max torque, rate up, rate down


class TestGmSuburbanCameraTorque(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPacker(DBC[CAR.CHEVROLET_SUBURBAN_CAMERA][Bus.pt])

  @staticmethod
  def packet(frame):
    return libsafety_py.make_CANPacket(frame[0], frame[2], frame[1])

  def mode(self, word, alternative=0):
    self.safety.init_tests()
    self.safety.set_alternative_experience(alternative)
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.gm, word), 0)
    self.safety.set_timer(1_000_000)

  def rx(self, name, values=None, bus=0):
    return self.safety.safety_rx_hook(self.packet(self.packer.make_can_msg(name, bus, values or {})))

  def steer(self, torque, last):
    self.safety.set_controls_allowed(True)
    self.safety.set_torque_driver(0, 0)
    self.safety.set_desired_torque_last(last)
    self.safety.set_rt_torque_last(last)
    frame = self.packer.make_can_msg('ASCMLKASteeringCmd', 0, {'LKASteeringCmd': torque, 'LKASteeringCmdActive': 1})
    return self.safety.safety_tx_hook(self.packet(frame))

  def test_max_torque_by_word(self):
    for word, (limit, rate_up, _) in LIMITS.items():
      self.mode(word)
      for sign in (1, -1):
        with self.subTest(word=hex(word), sign=sign):
          self.assertTrue(self.steer(sign * limit, sign * (limit - rate_up)))
          self.assertFalse(self.steer(sign * (limit + 1), sign * (limit + 1 - rate_up)))

  def test_rate_up_limits_by_word(self):
    for word, (limit, rate_up, _) in LIMITS.items():
      self.mode(word)
      for sign in (1, -1):
        with self.subTest(word=hex(word), sign=sign):
          self.assertTrue(self.steer(sign * rate_up, 0))
          self.assertFalse(self.steer(sign * (rate_up + 1), 0))
          self.assertTrue(self.steer(sign * limit, sign * (limit - rate_up)))
          self.assertFalse(self.steer(sign * limit, sign * (limit - rate_up - 1)))

  def test_driver_torque_reduces_allowed_torque(self):
    # Driver-limited: with the driver pushing against it, the command must fall away.
    for word, (limit, _, rate_down) in LIMITS.items():
      self.mode(word)
      with self.subTest(word=hex(word)):
        self.safety.set_controls_allowed(True)
        self.safety.set_torque_driver(-500, -500)
        self.safety.set_desired_torque_last(limit)
        self.safety.set_rt_torque_last(limit)
        hold = self.packer.make_can_msg('ASCMLKASteeringCmd', 0, {'LKASteeringCmd': limit, 'LKASteeringCmdActive': 1})
        self.assertFalse(self.safety.safety_tx_hook(self.packet(hold)))
        self.safety.set_desired_torque_last(limit)
        self.safety.set_rt_torque_last(limit)
        down = self.packer.make_can_msg('ASCMLKASteeringCmd', 0, {'LKASteeringCmd': limit - rate_down, 'LKASteeringCmdActive': 1})
        self.assertTrue(self.safety.safety_tx_hook(self.packet(down)))

  def test_no_steering_without_controls(self):
    for word in LIMITS:
      self.mode(word)
      self.safety.set_controls_allowed(False)
      self.safety.set_desired_torque_last(0)
      self.safety.set_rt_torque_last(0)
      frame = self.packer.make_can_msg('ASCMLKASteeringCmd', 0, {'LKASteeringCmd': 5, 'LKASteeringCmdActive': 1})
      self.assertFalse(self.safety.safety_tx_hook(self.packet(frame)))

  def test_shares_stock_camera_sources_and_aol(self):
    for word in LIMITS:
      with self.subTest(word=hex(word)):
        self.mode(word, alternative=32)
        self.safety.set_aol_test_heartbeat(True)
        for name in ('PSCMStatus', 'EBCMWheelSpdRear', 'EBCMBrakePedalPosition', 'ECMEngineStatus', 'AcceleratorPedal2', 'ASCMSteeringButton'):
          self.rx(name, {'CruiseMainOn': 1} if name == 'ECMEngineStatus' else {})
        self.safety.safety_tick()
        self.rx('ECMEngineStatus', {'CruiseMainOn': 1})
        self.assertTrue(self.safety.safety_config_valid())
        self.safety.set_controls_allowed(False)
        self.safety.aol_set_host_request(3)
        self.assertEqual(self.safety.aol_get_permission_mask(), 1)
        self.rx('ECMEngineStatus')
        self.assertEqual(self.safety.aol_get_permission_mask(), 0)
    self.safety.set_alternative_experience(0)

  def test_requires_the_same_brake_source(self):
    for word in LIMITS:
      with self.subTest(word=hex(word)):
        self.mode(word)
        for name in ('PSCMStatus', 'EBCMWheelSpdRear', 'ECMAcceleratorPos', 'ECMEngineStatus', 'AcceleratorPedal2', 'ASCMSteeringButton'):
          self.rx(name)
        self.safety.safety_tick()
        self.assertFalse(self.safety.safety_config_valid())

  def test_neighboring_words_keep_their_limits(self):
    self.mode(0xC175)  # unassigned: never inherits the camera owner or its limits
    self.assertFalse(self.steer(450, 435))
    self.mode(STOCK)
    self.assertFalse(self.steer(450, 435))
    self.mode(SUBURBAN)
    self.assertTrue(self.steer(450, 435))
    self.mode(STOCK)  # re-init after the Suburban word must drop the higher limits
    self.assertFalse(self.steer(301, 291))


if __name__ == '__main__':
  unittest.main()
