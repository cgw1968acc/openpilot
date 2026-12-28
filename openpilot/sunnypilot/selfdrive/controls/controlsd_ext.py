"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.highway_plan_curvature import HighwayPlanCurvature
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.model_switch import ModelHandover, SmallModelWeight
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_split import LatControlTorqueSplit, SPLIT_ENABLED
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.sunnypilot.selfdrive.controls.lib.engage_gas_onset import EngageGasOnset
from opendbc.sunnypilot.car.toyota.car_variant import is_altis
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.controls_hooks import AltisControls, pcm_from_sp
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis import AltisLateral
from openpilot.sunnypilot.selfdrive.controls.lib.stop_end import CreepStop, EndGapTrim, GlideIn, StopEndHold, mid_brake_add


# cap how fast the commanded curvature builds at the start of a lane change so the switch eases in instead of
# snapping over (ported from tncr18 / Corolla Cross feedback 2026-09-23). The cap ramps with time-in-lane-change:
# gentle for the first second, then opening up so the move still completes. 1/m per second, interpolated over seconds
# since the start. The ramp is also speed dependent (feedback 2026-09-24: at 70-80 km/h the gentle ramp left too
# little steering to finish the change): at or below 50 km/h the original flat 0.004 cap applies, at or above 100 km/h
# the 0.001->0.003 ramp applies, and each ramp point is interpolated linearly with speed in between.
LANE_CHANGE_START_CURV_RATE_T = (1.0, 3.0)                    # seconds since laneChangeStarting began
LANE_CHANGE_START_CURV_RATE_BP = (50. * CV.KPH_TO_MS, 100. * CV.KPH_TO_MS)  # m/s
LANE_CHANGE_START_CURV_RATE_V1 = (0.004, 0.001)              # 1/m per second at t <= 1 s, low / high speed
LANE_CHANGE_START_CURV_RATE_V3 = (0.004, 0.003)              # 1/m per second at t >= 3 s, low / high speed

# tncrb, owner 2026-12-17: off together with the lateral_path corrections (latcontrol_torque_ext.py) - above 90 km/h it
# replaced the model's action by its planned curvature, tuned on tncr1 for the earlier model; not driven with the big
# model. The eased curvature at the start of a lane change (above) stays.
# -> 2026-12-18: on for the small model only, faded with lateral_path/model_switch.py.


def _lane_change_start_curv_rate(t: float, v_ego: float) -> float:
  t1, t3 = LANE_CHANGE_START_CURV_RATE_T
  r1 = float(np.interp(v_ego, LANE_CHANGE_START_CURV_RATE_BP, LANE_CHANGE_START_CURV_RATE_V1))
  r3 = float(np.interp(v_ego, LANE_CHANGE_START_CURV_RATE_BP, LANE_CHANGE_START_CURV_RATE_V3))
  if t <= t1:
    return r1
  if t >= t3:
    return r3
  return r1 + (r3 - r1) * (t - t1) / (t3 - t1)


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    self.lane_change_start_t = 0.0
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})
    self.highway_plan_curvature = HighwayPlanCurvature()  # highway curvature swing, see highway_plan_curvature.py
    self.small_model_weight = SmallModelWeight(DT_CTRL)  # tncr1 tune for the small model only
    self.model_handover = ModelHandover(DT_CTRL)
    self.stop_end = StopEndHold()  # stop end below 5 kph, see stop_end.py
    self.creep_stop = CreepStop()  # the soft stop after the driver's gas creep, same file
    self.creep_cmd = None
    self.end_gap_trim = EndGapTrim()  # the 15-5 kph force trimmed to the stop distance, same file
    self.glide_in = GlideIn()  # a stop that would end far back rolls on to the stop position, same file
    self.engage_gas_onset = EngageGasOnset()  # soft acceleration start after SET / RES above 30 km/h

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")
    self.altis_long = AltisControls(CP) if is_altis(self.CP_SP) else None  # the Altis Hybrid's own stop (dppb's), altis_long/controls_hooks.py
    self.altis_lateral = AltisLateral(DT_CTRL) if is_altis(self.CP_SP) else None  # the Altis's lateral chain, lateral_path/altis

    self.sm_services_ext = ['radarState', 'selfdriveStateSP'] + (['carStateSP'] if self.altis_long is not None else [])
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    if self.CP.lateralTuning.which() == 'torque' and self.params.get("TorqueControlTune") == 0.0:
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    if SPLIT_ENABLED and self.CP.lateralTuning.which() == 'torque':
      # tnpb2: v1 below 55 km/h, v0 above 65 km/h, cross-faded in between (latcontrol_torque_split.py)
      return LatControlTorqueSplit(lac, LatControlTorqueV0(self.CP, self.CP_SP, CI, dt), self.CP, self.CP_SP, CI, dt)
    return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm)

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)

  def lane_change_start_rate_sp(self, new_desired_curvature: float, desired_curvature: float, lane_change_state,
                                v_ego: float) -> float:
    """tnpb2: called by stock controlsd after it takes the model's new desired curvature; limits how fast it moves
    away from the previous one during laneChangeStarting."""
    if lane_change_state == log.LaneChangeState.laneChangeStarting:
      self.lane_change_start_t += DT_CTRL
      max_lc_delta = _lane_change_start_curv_rate(self.lane_change_start_t, v_ego) * DT_CTRL
      return min(max(new_desired_curvature, desired_curvature - max_lc_delta), desired_curvature + max_lc_delta)
    self.lane_change_start_t = 0.0
    return new_desired_curvature

  @staticmethod
  def _radar_lead(sm: messaging.SubMaster):
    return sm['radarState'].leadOne if sm.alive['radarState'] and sm.valid['radarState'] else None

  def long_target_sp(self, long_plan, CS, long_active: bool, accel_limits, sm: messaging.SubMaster) -> float:
    """the target longcontrol tracks: the plan's; on the Altis Hybrid through dppb's steady-cruise smoother
    (altis_long/controls_hooks.py), which also notes longcontrol's state from before its update"""
    if self.altis_long is None:
      return long_plan.aTarget
    return self.altis_long.long_target(self.LoC, long_plan, CS, long_active, self._radar_lead(sm), accel_limits)

  def stop_end_accel_sp(self, accel: float, CS, long_active: bool, sm: messaging.SubMaster) -> float:
    """what goes to the car after longcontrol: the soft acceleration start after an engagement (engage_gas_onset.py),
    the soft stop after the driver's gas creep, and the stop end below 5 kph (both stop_end.py).
    The Altis Hybrid runs dppb's chain instead (altis_long/controls_hooks.py)."""
    if self.altis_long is not None:
      pcm = pcm_from_sp(sm['carStateSP'] if sm.alive['carStateSP'] else None)
      return self.altis_long.long_accel(self.LoC, accel, CS, sm['longitudinalPlan'], long_active, self.calibrated_pose,
                                        pcm, self.engage_gas_onset)
    state = self.LoC.long_control_state
    accel = self.engage_gas_onset.update(accel, CS, state == LongCtrlState.off, state == LongCtrlState.pid)
    lead = sm['radarState'].leadOne
    gap = lead.dRel if lead.present else None
    creep = self.creep_stop.update(accel, CS.vEgo, CS.standstill, CS.gasPressed, long_active, gap, CS.aEgo)
    if creep is not None:  # the soft stop after the driver's gas creep decides until the car stands
      self.stop_end.reset()
      self.creep_cmd = creep
      return creep
    if self.creep_cmd is not None:
      if long_active and CS.standstill and accel < 0.0:
        self.stop_end.take_over(self.creep_cmd)  # standing: its last value is kept, then built to the holding force
      self.creep_cmd = None
    if long_active and not CS.gasPressed and not CS.standstill:
      accel = mid_brake_add(accel, CS.vEgo)  # +0.08 brake between 20 and 40 kph, 0.03 less from 12 kph down
      accel = self.end_gap_trim.update(accel, CS.vEgo, gap, lead.vLead if lead.present else 0.0)  # 15-5 kph: to the stop distance
      glide = self.glide_in.update(accel, CS.vEgo, gap, lead.vLead if lead.present else 0.0)  # a stop that would end far rolls on
      if glide is not None:
        self.stop_end.reset()
        self.creep_cmd = glide  # kept at standstill like the soft stop's last value
        return glide
    else:
      self.glide_in.reset()
    return self.stop_end.update(accel, CS.vEgo, CS.standstill, CS.gasPressed, long_active, gap, CS.aEgo)

  def desired_curvature_sp(self, new_desired_curvature: float, model_v2, v_ego: float, model_lat_active: bool,
                           CS=None, lat_active: bool = False, curvature: float = 0.0) -> float:
    """sunnypilot hook after stock controlsd picks the new desired curvature: lane-change start rate, then the
    highway plan-curvature smoothing (model path only, not in a lane change).
    The Altis Hybrid runs its own chain instead (lateral_path/altis: outward bias, lane centring, lane-change rate)."""
    if self.altis_lateral is not None and CS is not None:
      return self.altis_lateral.update(new_desired_curvature, self.desired_curvature, model_v2, CS, lat_active,
                                       model_lat_active or not lat_active, curvature)
    lane_change_state = model_v2.meta.laneChangeState
    new_desired_curvature = self.lane_change_start_rate_sp(new_desired_curvature, self.desired_curvature,
                                                           lane_change_state, v_ego)
    # a model that has just taken over (big model failure) is eased in, see ModelHandover
    new_desired_curvature = self.model_handover.update(new_desired_curvature, self.desired_curvature, model_v2, v_ego, model_lat_active)
    # the tncr1 highway plan curvature belongs to the small model's tune (lateral_path/model_switch.py)
    w = self.small_model_weight.update(model_v2, model_lat_active)
    plan_curvature = self.highway_plan_curvature.update(new_desired_curvature, model_v2, v_ego, model_lat_active and w > 0.0,
                                                        lane_change_state == log.LaneChangeState.off)
    return new_desired_curvature + w * (plan_curvature - new_desired_curvature)
