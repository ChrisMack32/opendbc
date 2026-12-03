#!/usr/bin/env python3
from opendbc.testing import parameterized_class
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.hyundai_common as hyundai_common

# All combinations of radar/camera-SCC and gas/hybrid/EV cars
ALL_GAS_EV_HYBRID_COMBOS = [
  # Radar SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # Camera SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CAMERA_SCC},
]


class TestHyundaiCanfdBase(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  MAX_RT_DELTA = 112

  DRIVER_TORQUE_ALLOWANCE = 250
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  PT_BUS = 0
  SCC_BUS = 2
  STEER_BUS = 0
  STEER_MSG = ""
  GAS_MSG = ("", "")
  BUTTONS_TX_BUS = 1

  def _torque_driver_msg(self, torque):
    values = {"MDPS_StrTqSnsrVal": torque}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"StrTqReqVal": torque, "ActToiSta": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _speed_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"DriverBraking": brake}
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": 1 if enable else 0}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None):
    if bus is None:
      bus = self.PT_BUS
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  def _acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def test_other_gas_msgs_ignored(self):
    # the gas messages share one RX slot, but only the configured one is parsed
    for msg, sig in (("ACCELERATOR", "ACCELERATOR_PEDAL"), ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"),
                     ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")):
      if msg != self.GAS_MSG[0]:
        self._reset_safety_hooks()
        self.assertTrue(self._rx(self.packer.make_can_msg_safety(msg, self.PT_BUS, {sig: 1})))
        self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_cruise_engaged_prev(self):
    super().test_cruise_engaged_prev()
    # driver override is engaged
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 2}))
    self.assertTrue(self.safety.get_cruise_engaged_prev())

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS, values)

  def _main_cruise_button_msg(self, enabled):
    return self._button_msg(0, enabled)
class TestHyundaiCanfdLFASteeringBase(TestHyundaiCanfdBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0)}  # LFA, LFAHDA_CLUSTER
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0]}

  STEER_MSG = "LFA"
  BUTTONS_TX_BUS = 2
  EXTRA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ in ("TestHyundaiCanfdLFASteering", "TestHyundaiCanfdLFASteeringAltButtons"):
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteering(TestHyundaiCanfdLFASteeringBase):
  pass
class TestHyundaiCanfdLFASteeringAltButtonsBase(TestHyundaiCanfdLFASteeringBase):

  EXTRA_SAFETY_PARAM: int

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=1):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons.
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))

  def test_acc_cancel(self):
    # FIXME: the CANFD_ALT_BUTTONS cars are the only ones that use SCC_CONTROL to cancel, why can't we use buttons?
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringAltButtons(TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass
class HyundaiCanfdNonSccMixin:
  """
    Non-SCC (conventional cruise) CAN-FD cars with LFA steering, e.g. KIA_SPORTAGE_5TH_GEN_NON_SCC.
    No SCC_CONTROL (0x1a0) exists on any bus. Cruise main and engaged come from ACCELERATOR_BRAKE_ALT (0x100),
    which is also the ICE gas message. Only steering messages may be sent.
  """
  TX_MSGS = [[0x12A, 0], [0x1E0, 0]]
  GAS_MSG = ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")
  EXTRA_SAFETY_PARAM = 0
  _safety_param_sp = HyundaiSafetyFlagsSP.NON_SCC

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.NON_SCC
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)
    super().tearDown()

  def _pcm_status_msg(self, enable):
    values = {"CRUISE_ACTIVE": enable}
    return self.packer.make_can_msg_safety("ACCELERATOR_BRAKE_ALT", self.PT_BUS, values)

  def _acc_state_msg(self, enable):
    values = {"CRUISE_MAIN": enable}
    return self.packer.make_can_msg_safety("ACCELERATOR_BRAKE_ALT", self.PT_BUS, values)

  def _user_gas_msg(self, gas, controls_allowed=True):
    # cruise state shares the gas message, keep it consistent with the current engagement
    values = {"ACCELERATOR_PEDAL_PRESSED": gas, "CRUISE_MAIN": 1, "CRUISE_ACTIVE": controls_allowed}
    return self.packer.make_can_msg_safety("ACCELERATOR_BRAKE_ALT", self.PT_BUS, values)

  def _scc_control_msg(self, bus, acc_mode=1, main=1):
    values = {"ACCMode": acc_mode, "MainMode_ACC": main}
    return self.packer.make_can_msg_safety("SCC_CONTROL", bus, values)

  def test_allow_engage_with_gas_pressed(self):
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(1, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_no_disengage_on_gas(self):
    self._rx(self._user_gas_msg(0, self.safety.get_controls_allowed()))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1, self.safety.get_controls_allowed()))
    # Test we allow lateral, but not longitudinal
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    # Make sure we can re-gain longitudinal actuation
    self._rx(self._user_gas_msg(0, self.safety.get_controls_allowed()))
    self.assertTrue(self.safety.get_longitudinal_allowed())

  def test_button_sends(self):
    """
      No cruise button sends allowed on non-SCC cars, on any bus.
    """
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      for bus in range(3):
        for btn in range(8):
          self.assertFalse(self._tx(self._button_msg(btn, bus=bus)))
          for msg in ("CRUISE_BUTTONS", "CRUISE_BUTTONS_ALT"):
            self.assertFalse(self._tx(self.packer.make_can_msg_safety(msg, bus, {"CRUISE_BUTTONS": btn})))

  def test_acc_cancel(self):
    """
      There is no SCC_CONTROL to cancel with, so it may never be sent.
    """
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      for bus in range(3):
        for acc_mode in range(8):
          self.assertFalse(self._tx(self._scc_control_msg(bus, acc_mode=acc_mode)))

  def test_scc_control_rx_ignored(self):
    """
      A spoofed SCC_CONTROL must not affect cruise state.
    """
    for bus in range(3):
      self._rx(self._acc_state_msg(False))
      self.safety.set_controls_allowed(False)
      self._rx(self._button_msg(hyundai_common.Buttons.SET))
      self._rx(self._scc_control_msg(bus))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertFalse(self.safety.get_acc_main_on())

  def test_cruise_state_from_accelerator_brake_alt(self):
    # cruise main (bit 104) must never be fed to acc_main_on: it is only a speed limiter switch on these cars
    for main in (True, False, True):
      self._rx(self._acc_state_msg(main))
      self.assertFalse(self.safety.get_acc_main_on())

    # engaged from bit 68, with a recent button press (the main button engages on these cars)
    for _ in range(hyundai_common.PREV_BUTTON_SAMPLES):
      self._rx(self._button_msg(hyundai_common.Buttons.NONE))
    self._rx(self._button_msg(hyundai_common.Buttons.NONE, main_button=1))
    self._rx(self._user_gas_msg(0, controls_allowed=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_acc_main_on())
    self._rx(self._user_gas_msg(0, controls_allowed=False))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_acc_main_on())

  def test_rx_checks_valid_without_scc_control(self):
    """
      All rx checks are satisfied by ECAN messages alone, SCC_CONTROL is not required.
    """
    self.assertFalse(self.safety.safety_config_valid())
    for _ in range(5):
      self._rx(self._user_gas_msg(0, controls_allowed=False))
      self._rx(self._user_brake_msg(False))
      self._rx(self._speed_msg(0))
      self._rx(self._torque_driver_msg(0))
      self._rx(self._button_msg(hyundai_common.Buttons.NONE))
    self.assertTrue(self.safety.safety_config_valid())

  def test_longitudinal_param_ignored(self):
    """
      Openpilot longitudinal is never enabled on non-SCC cars, even if requested.
    """
    self.safety.set_current_safety_param_sp(HyundaiSafetyFlagsSP.NON_SCC)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | HyundaiSafetyFlags.LONG)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._scc_control_msg(0, acc_mode=1)))
    self.assertFalse(self._tx(self._scc_control_msg(1, acc_mode=1)))
    self.assertTrue(self._tx(self._torque_cmd_msg(0)))

  # ---- MADS (lateral) behavior on non-SCC cars: cruise main is fully decoupled from lateral ----

  def _engage_cruise(self):
    # PCM engages on the rising edge of bit 68 with a recent button press
    for _ in range(hyundai_common.PREV_BUTTON_SAMPLES):
      self._rx(self._button_msg(hyundai_common.Buttons.NONE))
    self._rx(self._button_msg(hyundai_common.Buttons.SET))
    self._rx(self._button_msg(hyundai_common.Buttons.NONE))
    self._rx(self._user_gas_msg(0, controls_allowed=True))

  def _press_lfa_button(self):
    self._rx(self._lkas_button_msg(True))
    self._rx(self._lkas_button_msg(False))

  def _openpilot_drops_lateral(self):
    # openpilot stops reporting MADS engaged (LFA pressed again / disengage), panda follows after 3 heartbeat mismatches
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(4):
      self.safety.mads_heartbeat_check()

  def test_enable_control_allowed_with_manual_acc_main_on_state(self):
    """Cruise main on must never engage lateral on non-SCC cars, with MADS on or off."""
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self._rx(self._acc_state_msg(True))
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_acc_main_on())

  def test_enable_control_allowed_with_mads_button_and_disable_with_main_cruise(self):
    """Sequence: main on -> LFA engages lateral -> main off does NOT drop lateral -> main on again -> still engaged."""
    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self._rx(self._acc_state_msg(True))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

        self._press_lfa_button()
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        for main in (False, True, False, False, True):
          self._rx(self._acc_state_msg(main))
          self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_boot_does_not_engage_lateral(self):
    """No lateral on boot / safety init, no matter what cruise main or the MADS button start as."""
    for main in (False, True):
      with self.subTest(main=main):
        self.safety.set_mads_params(True, False, False)
        self.safety.set_mads_button_press(-1)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_acc_main_on())
        for _ in range(10):
          self._rx(self._acc_state_msg(main))
          self._rx(self._user_gas_msg(0, controls_allowed=False))
          self._rx(self._speed_msg(0))
          self._rx(self._lkas_button_msg(False))
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_acc_main_on())

  def test_main_cruise_off_keeps_lateral_all_states(self):
    """Main cruise off does not drop lateral whether cruise is engaged, disengaged by brake or gas, or idle."""
    self.safety.set_mads_params(True, False, False)
    self._rx(self._acc_state_msg(True))
    self._press_lfa_button()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # cruise engaged, lateral stays on when main is turned off (cruise drops, lateral does not)
    self._engage_cruise()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_state_msg(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._user_gas_msg(0, controls_allowed=False))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # cruise disengaged without main change (e.g. brake): lateral stays on
    self._rx(self._acc_state_msg(True))
    self._engage_cruise()
    self._rx(self._user_gas_msg(0, controls_allowed=False))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_lfa_button_toggles_lateral(self):
    """LFA press engages, openpilot drops it on the next LFA press (heartbeat), LFA press engages again."""
    self.safety.set_mads_params(True, False, False)
    for _ in range(3):
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.safety.set_heartbeat_engaged_mads(True)
      self._press_lfa_button()
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      # held engaged while openpilot reports engaged
      for _ in range(4):
        self.safety.mads_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self._openpilot_drops_lateral()
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      # cruise state is untouched by the LFA button
      self.assertFalse(self.safety.get_controls_allowed())

  def test_lfa_button_ignored_when_mads_disabled(self):
    self.safety.set_mads_params(False, False, False)
    self._press_lfa_button()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_engaging_cruise_engages_lateral(self):
    """Engaging cruise (set button) requests lateral with MADS on, never without MADS. Disengaging cruise keeps it."""
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self.safety.set_controls_allowed_lateral(False)
        self._rx(self._acc_state_msg(True))
        self._engage_cruise()
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self._rx(self._user_gas_msg(0, controls_allowed=False))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self._openpilot_drops_lateral()
        self.safety.set_heartbeat_engaged_mads(True)


class TestHyundaiCanfdLFASteeringNonSCC(HyundaiCanfdNonSccMixin, TestHyundaiCanfdLFASteeringBase):
  pass


class TestHyundaiCanfdLFASteeringAltButtonsNonSCC(HyundaiCanfdNonSccMixin, TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass


class TestHyundaiCanfdLKASteeringEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4)}  # LKAS, CAM_0x2A4
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
# TODO: Handle ICE and HEV configurations once we see cars that use the new messages
class TestHyundaiCanfdLKASteeringAltEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}  # LKAS_ALT, CAM_0x362
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
class HyundaiCanfdLKASteeringAltButtonsMixin:
  packer: common.CANPackerSafety
  PT_BUS: int

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS if bus is None else bus, values)

  def _lkas_button_msg(self, enabled):
    values = {"LDA_BTN": enabled}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)
class TestHyundaiCanfdLKASteeringAltButtonsHybrid(HyundaiCanfdLKASteeringAltButtonsMixin, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CANFD_ALT_BUTTONS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x1AA, 1]]
  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")
class TestHyundaiCanfdLKASteeringAltAltButtonsHybrid(HyundaiCanfdLKASteeringAltButtonsMixin, TestHyundaiCanfdLKASteeringAltEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT | \
                 HyundaiSafetyFlags.CANFD_ALT_BUTTONS

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0], [0x1AA, 1]]
  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")
class TestHyundaiCanfdLKASteeringLongEV(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x51, 0], [0x730, 1], [0x12a, 1], [0x160, 1],
             [0x1e0, 1], [0x1a0, 1], [0x1ea, 1], [0x200, 1], [0x345, 1], [0x1da, 1]]

  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4), 1: (0x1a0,)}  # LKAS, CAM_0x2A4, SCC_CONTROL

  DISABLED_ECU_UDS_MSG = (0x730, 1)

  STEER_MSG = "LFA"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  STEER_BUS = 1

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)
# Tests longitudinal for ICE, hybrid, EV cars with LFA steering
class TestHyundaiCanfdLFASteeringLongBase(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLFASteeringBase):

  FWD_BLACKLISTED_ADDRS = {2: [0x12a, 0x1e0, 0x1a0, 0x160]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1a0, 0x160)}  # LFA, LFAHDA_CLUSTER, SCC_CONTROL, ADRV_0x160

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def _tx_acc_state_msg(self, enable):
    values = {"MainMode_ACC": enable}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=not self.EXTRA_SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC)
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLong(TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLong":
      raise unittest.SkipTest
@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongAltButtons(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass


CAMERA_SCC_COMBOS = [c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 2]


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNC(TestHyundaiCanfdLFASteeringBase):

  TX_MSGS = [[0x12A, 0], [0x1E0, 0], [0x1CF, 2], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x161, 0x162), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0x12A, 0x1E0, 0x161, 0x162]}

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNC":
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.CCNC
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def test_ccnc_tx_msgs(self):
    for msg, bus in (("CCNC_0x161", 0), ("CCNC_0x162", 0), ("MDPS", 2)):
      self.assertTrue(self._tx(self.packer.make_can_msg_safety(msg, bus, {})))


@parameterized_class(CAMERA_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNCLong(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringCCNC):

  TX_MSGS = [[0x12A, 0], [0x1E0, 0], [0x1CF, 2], [0x1A0, 0], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1A0, 0x161, 0x162), 2: (0x1CF, 0xEA)}
  FWD_BLACKLISTED_ADDRS = {0: [0x1CF, 0xEA], 2: [0x12A, 0x1E0, 0x1A0, 0x161, 0x162]}

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNCLong":
      raise unittest.SkipTest

  def test_button_sends(self):
    for btn in range(8):
      for main_btn in (0, 1):
        self.assertTrue(self._tx(self._button_msg(btn, main_button=main_btn, bus=self.BUTTONS_TX_BUS)))


RADAR_SCC_COMBOS = [c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 0]


@parameterized_class(RADAR_SCC_COMBOS)
class TestHyundaiCanfdLFASteeringCCNCRadarLong(TestHyundaiCanfdLFASteeringLongBase):

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCCNCRadarLong":
      raise unittest.SkipTest

  def setUp(self):
    self._safety_param_sp = HyundaiSafetyFlagsSP.CCNC
    libsafety_py.libsafety.set_current_safety_param_sp(self._safety_param_sp)
    super().setUp()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

if __name__ == "__main__":
  unittest.main()
