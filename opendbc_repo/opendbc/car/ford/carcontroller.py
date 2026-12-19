import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, structs
from opendbc.car.ford import fordcan
from opendbc.car.ford.lead import FOLLOW_TABLE, LEAD_MAX_SPEED, LOW_SPEED, LostLead, lead_azimuth, lead_holds, lead_request, ramp_set_speed
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX
from opendbc.bluepilot_lateral.hosts.sunnypilot.lateral import BluePilotLateral  # BluePilot
from opendbc.sunnypilot.car.ford.bluepilot import fordcan_ext  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import LongitudinalExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.icbm import IcbmExt  # BluePilot (bp-full)
from opendbc.sunnypilot.car.ford.bluepilot.hud_ext import HudExt  # BluePilot (bp-full)

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

# TRON ACC cancel via Personality_Data_FD1 (0x3E0, feature 0x81F): restore window once PCM cruise drops
ACC_RESTORE_MIN_FRAMES = round(0.20 / DT_CTRL)  # 0.20 s minimum so 0x18A's ~43 ms lag cannot cut restore short
ACC_RESTORE_MAX_FRAMES = round(1.00 / DT_CTRL)  # 1.00 s cap on restore retries if camera does not ack
# TRON cancel source: the HS2 ICBM daemon presses the real SCCM Cancel button (0x083 CcAslButtnCnclPress on HS2) for
# an openpilot or lost-lead cancel; the camera 0x3E0 0x81F toggle is only a fallback held back for this grace window
ACC_CANCEL_HS2_GRACE_FRAMES = round(0.40 / DT_CTRL)  # 0.40 s

# TRON unibody platforms whose camera ACC calibration zeroes the low-speed distance-margin offset table
# (Maverick, Bronco Sport, Mustang); body-on-frame platforms (F-150, Expedition, Super Duty) keep the offset
NO_DISTANCE_MARGIN_CARS = {
  CAR.FORD_MAVERICK_MK1_5,
  CAR.FORD_BRONCO_SPORT_MK1_5,
  CAR.FORD_MUSTANG_MK7,
}

# TRON radar mounting orientation sign for curved-path lead_azimuth: -1 puts positive radar azimuth to the right
# (F-150, Bronco Sport, Mach-E), +1 puts positive azimuth to the left (Maverick, Explorer, Expedition, Super Duty,
# Mustang); unverified platforms fall back to 0 (straight-ahead)
RADAR_AZIMUTH_ORIENT = {
  CAR.FORD_F_150_MK14_5: -1,
  CAR.FORD_BRONCO_SPORT_MK1_5: -1,
  CAR.FORD_MUSTANG_MACH_E_MK1_5: -1,
  CAR.FORD_MAVERICK_MK1_5: 1,
  CAR.FORD_EXPLORER_MK6_5: 1,
  CAR.FORD_EXPEDITION_MK5_5: 1,
  CAR.FORD_F_SUPER_DUTY_MK5: 1,
  CAR.FORD_MUSTANG_MK7: 1,
}

def anti_overshoot(apply_curvature, apply_curvature_last, v_ego):
  diff = 0.1
  tau = 5  # 5s smooths over the overshoot
  dt = DT_CTRL * CarControllerParams.STEER_STEP
  alpha = 1 - np.exp(-dt / tau)

  lataccel = apply_curvature * (v_ego ** 2)
  last_lataccel = apply_curvature_last * (v_ego ** 2)
  last_lataccel = apply_hysteresis(lataccel, last_lataccel, diff)
  last_lataccel = alpha * lataccel + (1 - alpha) * last_lataccel

  output_curvature = last_lataccel / (max(v_ego, 1) ** 2)

  return float(np.interp(v_ego, [5, 10], [apply_curvature, output_curvature]))


def apply_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [0., 0.2], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.CAN = fordcan.CanBus(CP)
    self.bp = BluePilotLateral(CP, CP_SP, self.packer, self.CAN)  # BluePilot
    self.bp_long = LongitudinalExt()  # BluePilot (bp-full)
    self.bp_icbm = IcbmExt()  # BluePilot (bp-full)
    self.bp_hud = HudExt(CP)  # BluePilot (bp-full)

    self.apply_curvature_last = 0
    self.anti_overshoot_curvature_last = 0
    self.accel = 0.0
    self.gas = 0.0
    self.brake_request = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0
    self.lead = None
    self.lost_lead = LostLead()
    self.lost_lead_cancel = False
    self.engaged_last = False
    self.v_cruise_ramp: float | None = None  # camera's ramped internal set speed (m/s) when v_ego > v_cruise
    self.acc_restore_mode: int | None = None  # saved 0x81F value (1=Adaptive, 2=IACC) to restore after 0x3E0 cancel
    self.acc_cancel_grace_frames = 0  # 100 Hz frames the HS2 SCCM Cancel press has been left to drop PCM ACC
    self.acc_cancel_frames = 0   # 100 Hz frames elapsed during current 0x3E0 cancel
    self.acc_restore_frames = 0  # 100 Hz frames elapsed during current 0x3E0 restore
    self.acc_stale_frames = 0    # 100 Hz frames PCM stayed engaged after a transient cancel stopped

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []
    bp_active = self.bp.update(CC_SP, self.frame)  # BluePilot

    actuators = CC.actuators
    hud_control = CC.hudControl

    main_on = CS.out.cruiseState.available
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw

    # TRON alpha longitudinal: the vehicle follows a synthetic radar lead while the camera signs ACCDATA (0x186)
    if self.CP.openpilotLongitudinalControl and self.CP.flags & FordFlags.TRON:
      can_sends.extend(self.tron_lead(CC, CS))

    ### acc buttons ###
    if CC.cruiseControl.cancel or self.lost_lead_cancel:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, cancel=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, cancel=True))
    elif CC.cruiseControl.resume and (self.frame % CarControllerParams.BUTTONS_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, resume=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, resume=True))
    # if stock lane centering isn't off, send a button press to toggle it off
    # the stock system checks for steering pressed, and eventually disengages cruise control
    elif CS.acc_tja_status_stock_values["Tja_D_Stat"] != 0 and (self.frame % CarControllerParams.ACC_UI_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, tja_toggle=True))
    if self.CP.flags & FordFlags.TRON:  # bus-2 0x3E0 cancel/restore via camera (needed when 0x083 sits on HS2)
      can_sends.extend(self.tron_acc_cancel(CC, CS))
    if not self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.bp_icbm.update(CC_SP, CS, self.packer, self.CAN, self.frame))  # BluePilot (bp-full): ICBM set-speed presses
    can_sends.extend(CS.bp_mads_main_off.update_controller(CC, CC_SP, CS, self.packer, self.CAN, self.frame))  # BluePilot (bp-full): TRON main ends MADS

    ### lateral control ###
    # send steer msg at 20Hz
    if bp_active and (self.frame % CarControllerParams.STEER_STEP) == 0:  # BluePilot
      lat_sends, self.apply_curvature_last = self.bp.step_lateral(CC, CS, actuators, self.apply_curvature_last)
      can_sends.extend(lat_sends)
    elif (self.frame % CarControllerParams.STEER_STEP) == 0:
      # Bronco and some other cars consistently overshoot curv requests
      # Apply some deadzone + smoothing convergence to avoid oscillations
      if self.CP.carFingerprint in (CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_BRONCO_SPORT_MK1_5, CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5):
        self.anti_overshoot_curvature_last = anti_overshoot(actuators.curvature, self.anti_overshoot_curvature_last, CS.out.vEgoRaw)
        apply_curvature = self.anti_overshoot_curvature_last
      else:
        apply_curvature = actuators.curvature

      # apply rate limits, curvature error limit, and clip to signal range
      current_curvature = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
      # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
      if CS.out.vEgoRaw > 9:
        apply_curvature = float(np.clip(apply_curvature, current_curvature - CarControllerParams.CURVATURE_ERROR,
                                        current_curvature + CarControllerParams.CURVATURE_ERROR))
      apply_curvature = CarControllerParams.CURVATURE_LIMITS.apply_limits(apply_curvature, self.apply_curvature_last, CS.out.vEgoRaw,
                                                                          0., CC.latActive, CarControllerParams.STEER_STEP)
      self.apply_curvature_last = apply_curvature

      if self.CP.flags & FordFlags.CANFD:
        # TODO: extended mode
        # Ford uses four individual signals to dictate how to drive to the car. Curvature alone (limited to 0.02 m^-1)
        # can actuate the steering for a large portion of any lateral movements. However, in order to get further control on
        # steer actuation, the other three signals are necessary. Ford controls vehicles differently than most other makes.
        # A detailed explanation on ford control can be found here:
        # https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
        mode = 1 if CC.latActive else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        can_sends.append(fordcan.create_lat_ctl2_msg(self.packer, self.CAN, mode, 0., 0., -self.apply_curvature_last, 0., counter))
      else:
        can_sends.append(fordcan.create_lat_ctl_msg(self.packer, self.CAN, CC.latActive, 0., 0., -self.apply_curvature_last, 0.))

    # send lka msg at 33Hz
    if bp_active and (self.frame % CarControllerParams.LKA_STEP) == 0:  # BluePilot
      can_sends.append(self.bp.step_lka(CC, hud_control))
    elif (self.frame % CarControllerParams.LKA_STEP) == 0:
      can_sends.append(fordcan.create_lka_msg(self.packer, self.CAN))

    ### longitudinal control ###
    # send acc msg at 50Hz (non-TRON only; TRON alpha longitudinal uses Lead_Request on bus 3 via tron_lead above)
    if self.CP.openpilotLongitudinalControl and not (self.CP.flags & FordFlags.TRON) and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      accel = actuators.accel
      gas = accel

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # Both gas and accel are in m/s^2, accel is used solely for braking
      if not CC.longActive or gas < CarControllerParams.MIN_GAS:
        gas = CarControllerParams.INACTIVE_GAS

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3:
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      if accel_pitch_compensated > 0.3 or not CC.longActive:
        self.brake_request = False
      elif accel_pitch_compensated < 0.0:
        self.brake_request = True

      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      # TODO: look into using the actuators packet to send the desired speed
      # BluePilot (bp-full): BP longitudinal and its own brake/pre-charge requests replace brake_request above
      accel, gas, brake_actuate, precharge_actuate = self.bp_long.update(CC, CC_SP, CS, accel, gas, accel_due_to_pitch)
      can_sends.append(fordcan_ext.create_acc_msg(self.packer, self.CAN, CC.longActive, gas, accel, stopping,
                                                  brake_actuate, precharge_actuate, v_ego_kph=V_CRUISE_MAX))

      self.accel = accel
      self.gas = gas

    ### ui ###
    # BluePilot (bp-full): BP7's cluster display replaces upstream's UI block (sunnypilot/car/ford/bluepilot/hud_ext.py)
    can_sends.extend(self.bp_hud.update(CC, CC_SP, CS, main_on, steer_alert, fcw_alert, self.packer, self.CAN, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.curvature = self.apply_curvature_last
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends

  # ---- plain-English guide ----
  # Compute openpilot's synthetic radar lead (Lead_Request, 0x540 on bus 3) at 100 Hz for TRON alpha longitudinal.
  # Keeps the lead parked when disengaged, tracks the camera's 0.1562 m/s^2 downward set-speed ramp and PCM's
  # requested set speed (0x202), applies platform distance-margin and radar-azimuth sign, and latches lost_lead_cancel
  # if Ford ACC stops tracking openpilot's deceleration command.
  # ---------------------------------
  def tron_lead(self, CC, CS):
    # TRON hybrid: the synthetic lead is only for the empty-road low-speed stop. Above LEAD_MAX_SPEED (23.5 mph, the
    # safety mode's ceiling) no Lead_Request is sent and the camera's stock ACC holds the driver's set speed (HS2 ICBM)
    engaged = CC.enabled and CS.out.cruiseState.enabled and not CS.out.brakePressed
    # engaging slow behind a kept lead farther than the following gap for it: a new one is born in its place
    if engaged and not self.engaged_last and CS.out.vEgo < LOW_SPEED and not lead_holds(self.lead, CS.out.vEgo, CS.acc_gap):
      self.lead = None
    self.engaged_last = engaged
    # use PCM's requested set speed (EngVehicleSpThrottle2, 0x202) to match the camera's set-speed controller (m/s)
    v_set = CS.acc_set_speed if CS.acc_set_speed > 0.0 else CS.out.cruiseState.speed
    # mirror the camera's 0.1562 m/s^2 downward set-speed ramp so slowing from above set speed closes the lead
    self.v_cruise_ramp = ramp_set_speed(self.v_cruise_ramp, CS.out.vEgo, v_set, engaged, not CC.longActive)
    v_cruise = max(v_set, self.v_cruise_ramp)  # effective camera set speed (m/s)

    if CS.out.vEgo > LEAD_MAX_SPEED:  # above the band: no lead, but keep the state above in sync for re-entry
      self.lead = None
      lost = self.lost_lead.update(False, CC.actuators.accel, CS.ford_accel, CS.out.vEgo, v_cruise, not CC.longActive)
      self.lost_lead_cancel = (self.lost_lead_cancel or lost) and CS.out.cruiseState.enabled
      return []

    lead = None
    if CS.pca_off and CS.acc_adaptive and CS.acc_gap in FOLLOW_TABLE and not self.lost_lead_cancel:
      lead = lead_request(CC.actuators.accel, CS.out.vEgo, v_cruise, self.lead, CS.acc_gap, CS.gtw_unavailable,
                          not CC.longActive, engaged, self.CP.carFingerprint not in NO_DISTANCE_MARGIN_CARS)
    self.lead = lead

    # cancel cruise on a lost lead or no lead (Pre-Collision Assist on, no gap setting, too slow for a new one),
    # until cruise drops off so openpilot disengages
    lost = self.lost_lead.update(lead is not None, CC.actuators.accel, CS.ford_accel, CS.out.vEgo, v_cruise,
                                 not CC.longActive)
    lost = lost or (CC.longActive and lead is None)
    self.lost_lead_cancel = (self.lost_lead_cancel or lost) and CS.out.cruiseState.enabled
    if lead is None:  # no valid lead this frame: emit nothing on Lead_Request (0x540)
      return []
    orient = RADAR_AZIMUTH_ORIENT.get(self.CP.carFingerprint, 0)  # platform radar azimuth sign (-1, +1, or 0 fallback)
    azimuth = lead_azimuth(lead.range, CS.out.vEgo, CS.out.yawRate, orient)  # curved-path target azimuth (rad)
    return [fordcan.create_lead_request_msg(self.packer, self.CAN, lead, azimuth)]

  # ---- plain-English guide ----
  # Cancel Ford ACC via the camera (IPMA) on bus 2 using Personality_Data_FD1 (0x3E0, feature 0x81F), then restore
  # the driver's Adaptive (1) or Intelligent ACC (2) mode once PCM drops out of cruise. Needed on TRON cars where
  # SCCM sits on HS2 so 0x083 cancel frames on FD-CAN3 never reach PCM.
  # ---------------------------------
  def tron_acc_cancel(self, CC, CS):
    can_sends = []
    # openpilot cancel, lost-lead cancel, or MadsMainOffExt on HS2-SCCM cars asks to drop PCM ACC
    hs2_cancel = bool(CC.cruiseControl.cancel or self.lost_lead_cancel)
    mads_cancel = bool(CS.bp_mads_main_off.cancel_acc)
    canceling = hs2_cancel or mads_cancel
    pcm_engaged = getattr(CS, "pcm_cruise_enabled", CS.out.cruiseState.enabled)  # raw PCM cruise state (0x165)
    acc_adaptive = getattr(CS, "acc_adaptive", False)  # camera adaptive cruise enabled (0x18A)
    # for an openpilot or lost-lead cancel the HS2 ICBM daemon presses the SCCM Cancel button (0x083 on HS2), which
    # drops PCM ACC the way the driver's button does; hold the camera 0x3E0 0x81F toggle back as the fallback
    if hs2_cancel and not mads_cancel and self.acc_restore_mode is None:
      self.acc_cancel_grace_frames += 1
      camera_cancel = self.acc_cancel_grace_frames > ACC_CANCEL_HS2_GRACE_FRAMES
    else:
      self.acc_cancel_grace_frames = 0
      camera_cancel = canceling
    if camera_cancel and pcm_engaged and (acc_adaptive or self.acc_restore_mode is not None):
      if self.acc_restore_mode is None:  # first frame of cancel: save whether driver had IACC (2) or Adaptive (1)
        self.acc_restore_mode = 2 if getattr(CS, "iacc_on", False) else 1
        self.acc_cancel_frames = 0
      elif self.acc_restore_frames > 0:  # re-entering cancel mid-restore: send 0x81F=0 immediately
        self.acc_cancel_frames = 0
      if (self.acc_cancel_frames % CarControllerParams.BUTTONS_STEP) == 0:  # send 0x3E0 0x81F=0 at 20 Hz to camera
        can_sends.append(fordcan.create_acc_mode_msg(self.packer, self.CAN, 0, getattr(CS, "pers_index", 0)))
      self.acc_cancel_frames += 1
      self.acc_restore_frames = 0
      self.acc_stale_frames = 0
    elif not pcm_engaged and self.acc_restore_mode is not None:  # PCM cruise dropped: restore saved 0x81F mode
      if (self.acc_restore_frames % CarControllerParams.BUTTONS_STEP) == 0:  # send saved 0x81F=1/2 at 20 Hz to camera
        can_sends.append(fordcan.create_acc_mode_msg(self.packer, self.CAN, self.acc_restore_mode, getattr(CS, "pers_index", 0)))
      self.acc_restore_frames += 1
      if (self.acc_restore_frames >= ACC_RESTORE_MIN_FRAMES and acc_adaptive) or self.acc_restore_frames >= ACC_RESTORE_MAX_FRAMES:
        # camera confirmed adaptive mode after minimum hold (or retry cap reached): finish restore
        self.acc_restore_mode = None
        self.acc_restore_frames = 0
    elif pcm_engaged and not canceling and self.acc_restore_mode is not None:
      # driver re-engaged mid-restore, or a transient cancel never dropped PCM within 1.0 s: clear stale latch
      self.acc_stale_frames += 1
      if self.acc_restore_frames > 0 or self.acc_stale_frames >= ACC_RESTORE_MAX_FRAMES:
        self.acc_restore_mode = None
        self.acc_restore_frames = 0
        self.acc_stale_frames = 0
    return can_sends
