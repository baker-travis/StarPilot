"""Recorded 2020 Suburban Premier (stock ACC, GM camera harness).

The K2 camera layout collides with the Yukon and the recorded no-ACC Suburban
fingerprints, so a GM-documented Suburban VIN resolves it. The camera sends no
0x370; stock ACC state comes from AcceleratorPedal2 and ECMCruiseControl.

GM VIN standards, MY2019 (USG 4698) and MY2020 (USG 4817), Suburban/Tahoe pages.
"""

import json
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, car_helpers, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.gm.discovery import automatic_suburban_camera_candidate
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import (CAR, DBC, CarControllerParams, is_alt_acc_camera_stock, is_ordinary_camera_profile,
                                   is_suburban_camera_torque)

RECORDED = json.loads((Path(__file__).parent / 'testdata/suburban_2020_camera_fingerprint.json').read_text())
VIN = RECORDED['vin_descriptor'] + '0' + RECORDED['year_code'] + 'R000001'
CANDIDATES = {0: [CAR.GMC_YUKON, CAR.CHEVROLET_SUBURBAN_CC]}


def layout():
  fingerprint = gen_empty_fingerprint()
  fingerprint[0] = {int(address): size for address, size in RECORDED['bus0'].items()}
  fingerprint[2] = fingerprint[0].copy()  # relay closed during fingerprinting
  return fingerprint


def receive():
  return [[CanData(address, bytes(size), bus) for bus, messages in layout().items()
           for address, size in messages.items()]]


def frames(packer, *, cruise_state=0, set_speed=80, counter=0, lka_status=1):
  from opendbc.car.gm.tests.test_cc_gateway_stock import pt_frames
  out = [frame for frame in pt_frames(packer, counter=counter, acc_cruise=cruise_state) if frame[0] != 0xC9]
  for name, values in (("ECMCruiseControl", {"CruiseActive": int(cruise_state != 0), "CruiseSetSpeed": set_speed}),
                       ("PSCMStatus", {"LKATorqueDeliveredStatus": lka_status})):
    out = [frame for frame in out if frame[0] != packer.make_can_msg(name, 0, {})[0]]
    out.append(packer.make_can_msg(name, 0, values))
  out += [packer.make_can_msg("EBCMBrakePedalPosition", 0, {"BrakePedalPosition": 0}),
          packer.make_can_msg("ECMEngineStatus", 0, {"CruiseMainOn": 1, "BrakePressed": 0}),
          packer.make_can_msg("ASCMLKASteeringCmd", 2, {"RollingCounter": counter}),
          packer.make_can_msg("AEBCmd", 2, {})]
  return out


class TestSuburbanCameraDiscovery(unittest.TestCase):
  def test_recorded_layout_is_ambiguous_without_vin(self):
    self.assertIsNone(car_helpers.can_fingerprint(lambda **kwargs: receive())[0])

  def test_recorded_layout_with_suburban_vin_selects_the_camera_profile(self):
    self.assertEqual(car_helpers.can_fingerprint(lambda **kwargs: receive(), vin=VIN)[0], CAR.CHEVROLET_SUBURBAN_CAMERA)

  def test_documented_suburban_descriptors(self):
    for drive in 'CK':
      for series in 'GHJK':
        for year in 'KL':
          vin = '1GNS' + drive + series + 'KC0' + year + 'R000001'
          with self.subTest(vin=vin):
            self.assertEqual(automatic_suburban_camera_candidate(None, layout(), CANDIDATES, vin), CAR.CHEVROLET_SUBURBAN_CAMERA)

  def test_tahoe_other_years_hd_and_other_makes_stay_unresolved(self):
    for vin in (None, '', '00000000000000000', VIN[:-1],
                '1GNSKBKC0LR000001',  # Tahoe LT
                '1GNSKCKC0LR000001',  # Tahoe Premier
                '1GNSKLKC0KR000001',  # Suburban HD LS
                '1GNSKJKC0JR000001',  # 2018: not in the documented years
                '1GNSKJKC0MR000001',  # 2021: different platform
                '1GKS2CKJ0LR000001',  # GMC
                '1GNLKJKC0LR000001'):
      with self.subTest(vin=vin):
        self.assertIsNone(automatic_suburban_camera_candidate(None, layout(), CANDIDATES, vin))

  def test_requires_the_recorded_camera_layout(self):
    for address in (0xBE, 0xF1, 0x1C4, 0x3D1):
      bad = layout()
      bad[0][address] += 1
      with self.subTest(address=hex(address)):
        self.assertIsNone(automatic_suburban_camera_candidate(None, bad, CANDIDATES, VIN))
    for bus, change in ((2, {0x370: 6}), (0, {0x370: 6})):
      bad = layout()
      bad[bus].update(change)
      self.assertIsNone(automatic_suburban_camera_candidate(None, bad, CANDIDATES, VIN))
    removed = layout()
    del removed[2][0x320]
    self.assertIsNone(automatic_suburban_camera_candidate(None, removed, CANDIDATES, VIN))

  def test_never_replaces_an_identified_car_or_other_collisions(self):
    self.assertEqual(automatic_suburban_camera_candidate(CAR.GMC_YUKON, layout(), CANDIDATES, VIN), CAR.GMC_YUKON)
    for remaining in ([CAR.CHEVROLET_SUBURBAN_CC], [CAR.GMC_YUKON, CAR.CHEVROLET_SILVERADO]):
      self.assertIsNone(automatic_suburban_camera_candidate(None, layout(), {0: remaining}, VIN))


class TestSuburbanCameraStockAcc(unittest.TestCase):
  def setUp(self):
    self.cp = CarInterface.get_params(CAR.CHEVROLET_SUBURBAN_CAMERA, layout(), [], False, False, False)
    self.packer = CANPacker(DBC[CAR.CHEVROLET_SUBURBAN_CAMERA][Bus.pt])

  def test_recorded_layout_is_the_ordinary_stock_profile(self):
    self.assertFalse(self.cp.dashcamOnly)
    self.assertTrue(self.cp.pcmCruise)
    self.assertFalse(self.cp.openpilotLongitudinalControl)
    self.assertEqual(self.cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.gm)
    self.assertEqual(self.cp.safetyConfigs[0].safetyParam, 0xC174)
    self.assertTrue(is_suburban_camera_torque(self.cp))

  def test_high_torque_limits_and_unchanged_unsaturated_tune(self):
    params = CarControllerParams(self.cp)
    self.assertEqual((params.STEER_MAX, params.STEER_DELTA_UP, params.STEER_DELTA_DOWN,
                      params.STEER_DRIVER_ALLOWANCE, params.STEER_DRIVER_MULTIPLIER), (375, 15, 34, 78, 6))
    # Normalized torque scales with STEER_MAX, so the factor scales with it: same Nm per m/s^2.
    self.assertAlmostEqual(self.cp.lateralTuning.torque.latAccelFactor, 1.2 * 375 / 300, places=5)
    self.assertAlmostEqual(self.cp.lateralTuning.torque.friction, 0.26, places=5)
    yukon = CarInterface.get_params(CAR.GMC_YUKON, layout(), [], False, False, False)
    self.assertEqual(yukon.safetyConfigs[0].safetyParam, 0xC171)
    self.assertEqual(CarControllerParams(yukon).STEER_MAX, 300)
    self.assertAlmostEqual(yukon.lateralTuning.torque.latAccelFactor, 1.2, places=5)

  def test_controller_reaches_but_never_exceeds_the_raised_limit(self):
    ci = CarInterface(self.cp)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = 1.0
    seen = []
    for tick in range(120):
      now = 1_000_000_000 + tick * 10_000_000
      ci.update([(now, frames(self.packer, cruise_state=1, counter=tick % 4))])
      ci.CC.frame = tick
      ci.apply(cc.as_reader(), now)
      seen.append(ci.CC.apply_torque_last)
    self.assertEqual(max(seen), 375)
    steps = [b - a for a, b in zip(seen, seen[1:]) if b != a]
    self.assertLessEqual(max(steps), 15)
    self.assertTrue(is_ordinary_camera_profile(self.cp))
    self.assertTrue(is_alt_acc_camera_stock(self.cp))

  def test_torque_waits_for_the_pscm_to_report_active(self):
    # Recorded 2026-11-28: torque sent while PSCMStatus reported Inactive drew
    # LKATorqueDeliveredStatus 2 on the first activation after ignition.
    ci = CarInterface(self.cp)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = 1.0
    sent = []

    def run(ticks, status):
      for _ in range(ticks):
        tick = len(sent)
        now = 1_000_000_000 + tick * 10_000_000
        ci.update([(now, frames(self.packer, cruise_state=1, counter=tick % 4, lka_status=status))])
        ci.CC.frame = tick
        _, can_sends = ci.apply(cc.as_reader(), now)
        steer = [msg for msg in can_sends if msg[0] == 0x180]
        sent.append((ci.CC.apply_torque_last, steer))

    run(60, 0)
    requests = [msg for _, steer in sent for msg in steer]
    self.assertTrue(requests)
    # LKASteeringCmdActive (byte 0, bit 3) stays set so the PSCM can arm; torque stays zero.
    self.assertTrue(all(msg[1][0] & 0x08 for msg in requests))
    self.assertTrue(all(torque == 0 for torque, _ in sent))
    run(120, 1)
    ramp = [torque for torque, _ in sent[60:]]
    self.assertEqual(max(ramp), 375)
    self.assertLessEqual(max(b - a for a, b in zip(ramp, ramp[1:], strict=False)), 15)

  def test_pscm_gate_is_suburban_only(self):
    yukon = CarInterface.get_params(CAR.GMC_YUKON, layout(), [], False, False, False)
    ci = CarInterface(yukon)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = 1.0
    for tick in range(60):
      now = 1_000_000_000 + tick * 10_000_000
      ci.update([(now, frames(self.packer, cruise_state=1, counter=tick % 4, lka_status=0))])
      ci.CC.frame = tick
      ci.apply(cc.as_reader(), now)
    self.assertGreater(ci.CC.apply_torque_last, 0)

  def test_valid_without_camera_acc_status_and_reads_pt_set_speed(self):
    ci = CarInterface(self.cp)
    for tick in range(60):
      out = ci.update([(1_000_000_000 + tick * 10_000_000, frames(self.packer, cruise_state=1, set_speed=104, counter=tick % 4))])
    self.assertTrue(out.canValid)
    self.assertFalse(out.canTimeout)
    self.assertTrue(out.cruiseState.available)
    self.assertTrue(out.cruiseState.enabled)
    self.assertFalse(out.cruiseState.nonAdaptive)
    self.assertAlmostEqual(out.cruiseState.speed, 104 / 3.6, places=4)
    self.assertEqual(ci.CS.stock_fcw_alert, 0)

  def test_stock_acc_allows_and_expires_steering(self):
    ci = CarInterface(self.cp)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = .1
    for tick in range(60):
      now = 1_000_000_000 + tick * 10_000_000
      out = ci.update([(now, frames(self.packer, cruise_state=1, counter=tick % 4))])
    self.assertTrue(out.canValid)
    ci.CC.frame = 120
    ci.apply(cc.as_reader(), now)
    self.assertNotEqual(ci.CC.apply_torque_last, 0)
    # Without the PT ACC status the stock-control steering gate closes.
    stale = [frame for frame in frames(self.packer, cruise_state=1) if frame[0] != 0x1C4]
    for tick in range(1, 60):
      now += 20_000_000
      ci.update([(now, stale)])
    ci.CC.frame += 10
    ci.apply(cc.as_reader(), now)
    self.assertEqual(ci.CC.apply_torque_last, 0)

  def test_automatic_and_manual_selection_build_the_same_params(self):
    firmware = structs.CarParams.CarFw.new_message(ecu='fwdCamera', address=0x24b, brand='gm',
                                                 bus=0, fwVersion=b'recorded-camera', logging=True)
    cached = SimpleNamespace(brand='gm', carFingerprint=CAR.CHEVROLET_SUBURBAN_CAMERA, carVin=VIN, carFw=[firmware])
    with patch.dict(car_helpers.os.environ, {'FINGERPRINT': '', 'SKIP_FW_QUERY': '', 'DISABLE_FW_CACHE': ''}):
      auto = car_helpers.get_car(lambda **kwargs: receive(), lambda *args: None, lambda *args: None,
                                False, False, cached_params=cached).CP
      manual = car_helpers.get_car(lambda **kwargs: receive(), lambda *args: None, lambda *args: None,
                                  False, False, cached_params=cached, forced_candidate=CAR.CHEVROLET_SUBURBAN_CAMERA).CP
    self.assertEqual(auto.carFingerprint, CAR.CHEVROLET_SUBURBAN_CAMERA)
    self.assertEqual(auto.fingerprintSource, structs.CarParams.FingerprintSource.can)
    self.assertTrue(is_alt_acc_camera_stock(auto))
    auto.fingerprintSource = manual.fingerprintSource
    self.assertEqual(auto.to_dict(), manual.to_dict())

if __name__ == '__main__':
  unittest.main()
