import random
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.ford.values import CAR, FW_QUERY_CONFIG, FW_PATTERN, get_platform_codes
from opendbc.car.ford.fingerprints import FW_VERSIONS
from opendbc.testing import fuzzy_test, parameterized

Ecu = CarParams.Ecu


ECU_ADDRESSES = {
  Ecu.eps: 0x730,          # Power Steering Control Module (PSCM)
  Ecu.abs: 0x760,          # Anti-Lock Brake System (ABS)
  Ecu.fwdRadar: 0x764,     # Cruise Control Module (CCM)
  Ecu.fwdCamera: 0x706,    # Image Processing Module A (IPMA)
  Ecu.engine: 0x7E0,       # Powertrain Control Module (PCM)
  Ecu.shiftByWire: 0x732,  # Gear Shift Module (GSM)
  Ecu.debug: 0x7D0,        # Accessory Protocol Interface Module (APIM)
}


ECU_PART_NUMBER = {
  Ecu.eps: [
    b"14D003",
  ],
  Ecu.abs: [
    b"2D053",
  ],
  Ecu.fwdRadar: [
    b"14D049",
  ],
  Ecu.fwdCamera: [
    b"14F397",  # Ford Q3
    b"14H102",  # Ford Q4
  ],
}


class TestFordFW(unittest.TestCase):
  def test_fw_query_config(self):
    for (ecu, addr, subaddr) in FW_QUERY_CONFIG.extra_ecus:
      assert ecu in ECU_ADDRESSES, "Unknown ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

  def test_the_steering_modules_part_numbers_are_asked_last(self):  # BluePilot
    # F188, F10A and F124 from the steering module, after the as-built blocks: the key of the firmware tuning table
    from opendbc.car.ford.values import ASBUILT_BLOCKS, ford_asbuilt_block_request
    asked = [bytes(r.request[-1]) for r in FW_QUERY_CONFIG.requests]
    last_asbuilt = max(asked.index(ford_asbuilt_block_request(block_id)) for block_id, _ in ASBUILT_BLOCKS)
    late = FW_QUERY_CONFIG.requests[last_asbuilt + 1:]
    self.assertEqual([bytes(r.request[-1]) for r in late], [b"\x22\xf1\x88", b"\x22\xf1\x0a", b"\x22\xf1\x24"])
    for r in late:
      self.assertEqual((r.whitelist_ecus, r.bus, r.logging), ([Ecu.eps], 0, True))

  def test_ford_is_asked_even_when_mazdas_answers_already_match(self):  # BluePilot
    # A 2023 F-150 Lightning on a comma 4: four modules answered the presence probe, so Mazda (4 of 6) was asked before
    # Ford (4 of 7). Mazda's F188 answers alone fuzzy-match the Lightning; Ford must still be asked.
    from unittest import mock
    from opendbc.car import fw_versions

    answers = {0x7E0: (Ecu.engine, b"PL3A-14C204-FY"), 0x764: (Ecu.fwdRadar, b"ML3T-14D049-AL"),
               0x706: (Ecu.fwdCamera, b"RJ6T-14H102-BBC"), 0x730: (Ecu.eps, b"RL38-14D003-AA"),
               0x760: (Ecu.abs, b"RL38-2D053-BD")}

    def query(*_, query_brand, **__):
      asked.append(query_brand)
      if query_brand not in ("mazda", "ford"):
        return []
      return [CarParams.CarFw(ecu=ecu, fwVersion=fw.ljust(24, b"\x00"), address=addr, brand=query_brand,
                              request=[b"\x22\xf1\x88"]) for addr, (ecu, fw) in answers.items()]

    VIN = "1FTVW1EL0PWA00000"  # made up: a 2023 Lightning model code, not a real car
    present = {(0x70E, None, 0), (0x768, None, 0), (0x76C, None, 0), (0x7CC, None, 0), (0x7CE, None, 0), (0x7E8, None, 0)}
    asked: list[str] = []
    with mock.patch.object(fw_versions, "get_fw_versions", side_effect=query):
      car_fw = fw_versions.get_fw_versions_ordered(None, None, None, VIN, present)

    self.assertEqual(asked, ["mazda", "ford"])
    self.assertEqual(fw_versions.match_fw_to_car(car_fw, VIN, log=False)[1], {CAR.FORD_F_150_LIGHTNING_MK1})

  @parameterized("car_model, fw_versions", FW_VERSIONS.items())
  def test_fw_versions(self, car_model, fw_versions):
    for (ecu, addr, subaddr), fws in fw_versions.items():
      assert ecu in ECU_PART_NUMBER, "Unexpected ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

      for fw in fws:
        assert len(fw) == 24, "Expected ECU response to be 24 bytes"

        match = FW_PATTERN.match(fw)
        assert match is not None, f"Unable to parse FW: {fw!r}"
        if match:
          part_number = match.group("part_number")
          assert part_number in ECU_PART_NUMBER[ecu], f"Unexpected part number for {fw!r}"

        codes = get_platform_codes([fw])
        assert 1 == len(codes), f"Unable to parse FW: {fw!r}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"JX6A-14C204-BPL\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"NZ6T-14F397-AC\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"PJ6T-14H102-ABJ\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"LB5A-14C204-EAC\x00\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {(b"X6A", b"J"), (b"Z6T", b"N"), (b"J6T", b"P"), (b"B5A", b"L")}

  def test_fuzzy_match(self):
    for platform, fw_by_addr in FW_VERSIONS.items():
      # Ensure there's no overlaps in platform codes
      for _ in range(20):
        car_fw = []
        for ecu, fw_versions in fw_by_addr.items():
          ecu_name, addr, sub_addr = ecu
          fw = random.choice(fw_versions)
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

        CP = CarParams(carFw=car_fw)
        matches = FW_QUERY_CONFIG.match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
        assert matches == {platform}

  def test_match_fw_fuzzy(self):
    offline_fw = {
      (Ecu.eps, 0x730, None): [
        b"L1MC-14D003-AJ\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-14D003-AL\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.abs, 0x760, None): [
        b"L1MC-2D053-BA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-2D053-BD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.fwdRadar, 0x764, None): [
        b"LB5T-14D049-AB\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"LB5T-14D049-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      # We consider all model year hints for ECU, even with different platform codes
      (Ecu.fwdCamera, 0x706, None): [
        b"LB5T-14F397-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"NC5T-14F397-AF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
    }
    expected_fingerprint = CAR.FORD_EXPLORER_MK6

    # ensure that we fuzzy match on all non-exact FW with changed revisions
    live_fw = {
      (0x730, None): {b"L1MC-14D003-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x760, None): {b"L1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x764, None): {b"LB5T-14D049-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x706, None): {b"LB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
    }
    candidates = FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert candidates == {expected_fingerprint}

    # model year hint in between the range should match
    live_fw[(0x706, None)] = {b"MB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw,})
    assert candidates == {expected_fingerprint}

    # unseen model year hint should not match
    live_fw[(0x760, None)] = {b"M1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert len(candidates) == 0, "Should not match new model year hint"


class TestFordTronLongitudinal(unittest.TestCase):
  def _make_ci(self, car, alpha_long: bool = True):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.interface import CarInterface
    fp = gen_empty_fingerprint()
    fp[0][0x5A] = 8
    fp[2][0x3D6] = 16
    CP = CarInterface.get_params(car, fp, [], alpha_long, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car, fp, [], alpha_long, False, False)
    return CarInterface(CP, CP_SP)

  def test_gtw_set_speed_azimuth_and_cancel(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import Bus, structs
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.values import DBC, FordSafetyFlags

    for car, expected_sign in ((CAR.FORD_F_150_MK14_5, 1), (CAR.FORD_MAVERICK_MK1_5, -1), (CAR.FORD_TRANSIT_MK4_5, 0)):
      with self.subTest(car=car):
        CI = self._make_ci(car, alpha_long=True)
        self.assertTrue(CI.CP.alphaLongitudinalAvailable)
        self.assertTrue(CI.CP.openpilotLongitudinalControl)
        self.assertTrue(bool(CI.CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LONG_CONTROL))

        dbc = DBC[car][Bus.pt]
        packer = CANPacker(dbc)
        lead_parser = CANParser(dbc, [("Lead_Request", 0)], 3)

        # 10 frames of 0x202 with corrupted legacy counter/checksum (SecOC payload) must keep CAN valid
        for i in range(10):
          a202, d202, b202 = packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_RqCcSet": 71.5, "Veh_V_ActlEng": 36.0})
          raw = bytearray(d202)
          raw[1] ^= 0xFF
          raw[2] &= 0x87
          frames = [
            CanData(a202, bytes(raw), b202),
            CanData(*packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 36.0})),
            CanData(*packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": 0.15})),
            CanData(*packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 4, "Veh_V_DsplyCcSet": 45})),
            CanData(*packer.make_can_msg("PowertrainData_9", 0, {"GrossTrainWeight_M_Est": 25400})),
            CanData(*packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 0, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3})),
            CanData(*packer.make_can_msg("ACCDATA", 2, {"AccPrpl_A_Pred": -0.5})),
          ]
          CS_out, _ = CI.update([(i * 10_000_000, frames)])
        self.assertEqual(CI.can_parsers[Bus.pt].message_states[0x202].counter_fail, 0)
        self.assertTrue(CI.CS.gtw_unavailable)
        self.assertAlmostEqual(CI.CS.acc_set_speed, 71.5 / 3.6, delta=0.15)
        self.assertFalse(CS_out.carNotReady)

        CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=-0.5))
        _, sends = CI.CC.update(CC.as_reader(), structs.CarControlSP(), CI.CS, 100_000_000)
        lead_msgs = [m for m in sends if m[0] == 0x540 and m[2] == 3]
        self.assertEqual(len(lead_msgs), 1)
        # TRON alpha long must never send ACCDATA (0x186)
        self.assertEqual([m for m in sends if m[0] == 0x186], [])
        lead_parser.update([(100_000_000, [tuple(lead_msgs[0])])])
        az = lead_parser.vl["Lead_Request"]["Lead_Azimuth"]
        if expected_sign > 0:
          self.assertGreater(az, 0.05)
        elif expected_sign < 0:
          self.assertLess(az, -0.05)
        else:
          self.assertAlmostEqual(az, 0.0, delta=1e-3)

        # PCA turned on while longActive triggers lost_lead_cancel -> CS.longitudinalLost; the HS2 ICBM daemon presses
        # the real SCCM Cancel button, so the camera 0x3E0 0x81F=0 fallback is only sent after the 0.40 s grace
        frames_pca_on = [
          CanData(*packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 4, "Veh_V_DsplyCcSet": 45})),
          CanData(*packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 1, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3})),
        ]
        CI.update([(110_000_000, frames_pca_on)])
        _, sends = CI.CC.update(CC.as_reader(), structs.CarControlSP(), CI.CS, 110_000_000)
        self.assertTrue(CI.CC.lost_lead_cancel)
        self.assertEqual([m for m in sends if m[0] == 0x3E0 and m[2] == 2], [])
        acc_mode_msgs = []
        for i in range(1, 60):
          t_us = 110_000_000 + i * 10_000_000
          CI.update([(t_us, frames_pca_on)])
          _, sends = CI.CC.update(CC.as_reader(), structs.CarControlSP(), CI.CS, t_us)
          acc_mode_msgs += [m for m in sends if m[0] == 0x3E0 and m[2] == 2]
        self.assertGreaterEqual(len(acc_mode_msgs), 4)
        self.assertEqual(acc_mode_msgs[0][1][:4], b"\x08\x1f\x00\x00")
        CS_out2, _ = CI.update([(110_000_000 + 60 * 10_000_000, frames_pca_on)])
        self.assertTrue(CS_out2.longitudinalLost)
        self.assertTrue(CS_out2.carNotReady)

  def test_tron_ford_accel_composite(self):
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.values import DBC

    CI = self._make_ci(CAR.FORD_MAVERICK_MK1_5, alpha_long=True)
    packer = CANPacker(DBC[CAR.FORD_MAVERICK_MK1_5][Bus.pt])

    # ABS braking active (AccBrkDecel_B_Rq=1): use AccBrkTot_A_Rq even if AccPrpl_A_Pred spikes pre-jerk-limiter
    frames_brk = [CanData(*packer.make_can_msg("ACCDATA", 2, {
      "AccBrkDecel_B_Rq": 1, "AccBrkTot_A_Rq": -1.17, "AccPrpl_A_Pred": 2.15, "AccPrpl_A_Rq": -5.0,
    }))]
    for i in range(2):  # first update registers ACCDATA lazily on Bus.cam parser
      CI.update([((i + 1) * 10_000_000, frames_brk)])
    self.assertAlmostEqual(CI.CS.ford_accel, -1.17, delta=0.02)

    # Propulsion active (AccBrkDecel_B_Rq=0, AccPrpl_A_Rq > -4.9): min(AccPrpl_A_Pred, AccPrpl_A_Rq) strips F-150 +1.0 offset
    frames_prpl_f150 = [CanData(*packer.make_can_msg("ACCDATA", 2, {
      "AccBrkDecel_B_Rq": 0, "AccBrkTot_A_Rq": 0.1, "AccPrpl_A_Pred": 0.2, "AccPrpl_A_Rq": 1.2,
    }))]
    CI.update([(30_000_000, frames_prpl_f150)])
    self.assertAlmostEqual(CI.CS.ford_accel, 0.2, delta=0.02)

    # Transition frame (AccBrkDecel_B_Rq=0, AccPrpl_A_Rq=-5.0): min(AccPrpl_A_Pred, AccBrkTot_A_Rq)
    frames_trans = [CanData(*packer.make_can_msg("ACCDATA", 2, {
      "AccBrkDecel_B_Rq": 0, "AccBrkTot_A_Rq": 0.75, "AccPrpl_A_Pred": 0.0, "AccPrpl_A_Rq": -5.0,
    }))]
    CI.update([(40_000_000, frames_trans)])
    self.assertAlmostEqual(CI.CS.ford_accel, 0.0, delta=0.02)

  def test_tron_lead_band_boundary_state(self):
    # above LEAD_MAX_SPEED no Lead_Request is sent, but the lead state keeps tracking so the band crossing is clean:
    # engaged_last follows, the set-speed ramp mirror decays with the camera, and a latched cancel clears once cruise
    # drops
    from types import SimpleNamespace
    from opendbc.car import DT_CTRL
    from opendbc.car.ford.lead import SET_SPEED_RAMP_DECEL

    CI = self._make_ci(CAR.FORD_MAVERICK_MK1_5, alpha_long=True)
    ctrl = CI.CC
    CC = SimpleNamespace(enabled=True, longActive=True, actuators=SimpleNamespace(accel=-0.5))

    def cs(v_ego: float, cruise_enabled: bool = True):
      out = SimpleNamespace(vEgo=v_ego, yawRate=0.0, brakePressed=False,
                            cruiseState=SimpleNamespace(enabled=cruise_enabled, speed=10.0))
      return SimpleNamespace(out=out, acc_set_speed=10.0, pca_off=True, acc_adaptive=True, acc_gap=3,
                             gtw_unavailable=False, ford_accel=-0.5)

    ctrl.engaged_last = False
    ctrl.v_cruise_ramp = None
    for _ in range(10):
      self.assertEqual([], ctrl.tron_lead(CC, cs(15.0)))
    self.assertTrue(ctrl.engaged_last)
    self.assertAlmostEqual(ctrl.v_cruise_ramp, 15.0 - 9 * SET_SPEED_RAMP_DECEL * DT_CTRL, places=6)

    ctrl.lost_lead_cancel = True
    self.assertEqual([], ctrl.tron_lead(CC, cs(15.0)))
    self.assertTrue(ctrl.lost_lead_cancel)  # still engaged: keep cancelling
    ctrl.tron_lead(CC, cs(15.0, cruise_enabled=False))
    self.assertFalse(ctrl.lost_lead_cancel)  # cruise dropped: latch clears

    # re-entering the band keeps the tracked ramp and emits a Lead_Request again
    ctrl.v_cruise_ramp = 15.0 - 9 * SET_SPEED_RAMP_DECEL * DT_CTRL
    before = ctrl.v_cruise_ramp
    msgs = ctrl.tron_lead(CC, cs(10.4))
    self.assertEqual(len(msgs), 1)
    self.assertAlmostEqual(ctrl.v_cruise_ramp, before - SET_SPEED_RAMP_DECEL * DT_CTRL, places=6)
