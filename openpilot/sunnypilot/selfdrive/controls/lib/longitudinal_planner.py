"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.accel_profile import AccelProfile, ECO
from openpilot.sunnypilot.selfdrive.controls.lib.cruise_decel import CruiseDecel
from openpilot.sunnypilot.selfdrive.controls.lib.ev_glide import EvGlide
from openpilot.sunnypilot.selfdrive.controls.lib.launch_start import LaunchStart
from openpilot.sunnypilot.selfdrive.controls.lib.model_accel import lead_stop_limit, model_accel_candidate
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.controls.lib.stop_line import StopLine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle
from opendbc.sunnypilot.car.toyota.car_variant import is_altis
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.planner_hooks import AltisPlanner

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver()
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()
    self.accel_profile = AccelProfile(mpc.dt, 2.0)  # ceiling by the ECO / NORMAL / SPORT switch, see accel_profile.py
    self.cruise_decel = CruiseDecel(high_ease=is_altis(CP_SP))  # deceleration to a lowered set speed by drive mode, see cruise_decel.py
    self.ev_glide = EvGlide(mpc.dt)  # eco: a light lift that lets the hybrid stop its engine, see ev_glide.py
    self.stop_line = StopLine(mpc.dt)  # a stop with no lead ends a little before the model's stop point, see stop_line.py
    self.launch_start = LaunchStart(mpc.dt)  # leave the standstill hold when the lead drives off, see launch_start.py
    self.altis_planner = AltisPlanner(mpc.dt) if is_altis(CP_SP) else None  # the Altis Hybrid's own modules, altis_long/

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def model_accel_candidate_sp(self, candidates: list, e2e_source, curve_offset: float, v_ego: float, lead=None,
                               model_v2=None, gas_pressed: bool = False) -> list:
    """the model's entry in the 'lowest wins' list: it counts when it asks to slow down, not when it only declines to
    speed up, behind a lead at low speed it does not brake much more than the distance asks for (model_accel.py), and
    a stop it makes with no lead ends a little before its own stop point (stop_line.py)"""
    others = min(c[0] for c in candidates if c[1] != e2e_source)
    gap, v_lead = (lead.dRel, lead.vLead) if lead is not None and lead.present else (None, 0.0)

    def model(c):
      a = lead_stop_limit(model_accel_candidate(c[0], others, curve_offset, c[2], v_ego), others, v_ego, gap, v_lead)
      a, should_stop = self.stop_line.update(a, c[2], v_ego, model_v2, gas_pressed, gap)
      return a, c[1], should_stop
    return [model(c) if c[1] == e2e_source else c for c in candidates]

  def accel_profile_candidate_sp(self, sm: messaging.SubMaster, v_ego: float) -> tuple:
    """one more candidate for the planner's 'lowest wins' list: the drive-mode acceleration ceiling, and in eco the
    EV glide lift (ev_glide.py) on top"""
    cs, cc, cs_sp = sm['carState'], sm['carControl'], sm['carStateSP']
    cap = self.accel_profile.update(cs_sp.driveModeValid, cs_sp.driveModeProfile, v_ego, cs_sp.engineOff)
    glide = self.ev_glide.update(
      cs_sp.driveModeValid and cs_sp.driveModeProfile == ECO, cc.longActive, cs.gasPressed or cs.brakePressed,
      cs.vEgo, cs.aEgo, cs.vCruise * CV.KPH_TO_MS, cs_sp.engineOff, cs_sp.engineRpm, cs_sp.hvSoc,
      cc.orientationNED[1] if len(cc.orientationNED) == 3 else 0.0, cs.steeringAngleDeg, sm['radarState'].leadOne)
    return (cap if glide is None else min(cap, glide)), LongitudinalPlanSource.cruise, False

  def altis_v_cruise_sp(self, sm: messaging.SubMaster, v_ego: float, v_cruise: float) -> float:
    """the Altis slows a little before a sharp bend (altis_long/curve_speed.py); any other car = unchanged"""
    return self.altis_planner.v_cruise(sm['modelV2'], v_ego, v_cruise) if self.altis_planner is not None else v_cruise

  def altis_a_target_sp(self, a_target: float, v_ego: float, sm: messaging.SubMaster, off: bool) -> float:
    """the Altis's stop slope, closer low-speed following and urgent brake on the chosen target; any other car = unchanged"""
    if self.altis_planner is None:
      return a_target
    # dppb's experimental-mode flag stays off: this base's selfdriveState has no experimentalMode (reading it killed plannerd)
    return self.altis_planner.a_target(a_target, v_ego, sm['radarState'].leadOne, off, False, sm['carState'].aEgo)

  def altis_should_stop_sp(self, stop: bool, v_ego: float, a_target: float) -> bool:
    """the Altis also counts as stopping when the target it is given holds the brake below walking pace (dppb's rule:
    the stop slope keeps its end value while the MPC, still short of its own stop point, would roll on); any other car
    = unchanged"""
    return stop or (self.altis_planner is not None and should_stop(v_ego, a_target))

  def cruise_decel_sp(self, sm: messaging.SubMaster, v: float, v_cruise: float, a_min: float, a_min_default: float) -> tuple[float, float]:
    """the cruise law's target speed and lower bound while slowing to a lowered set speed (cruise_decel.py)"""
    cs_sp, ned = sm['carStateSP'], sm['carControl'].orientationNED
    return self.cruise_decel.update(cs_sp.driveModeValid, cs_sp.driveModeProfile, v, v_cruise, a_min, a_min_default,
                                    ned[1] if len(ned) == 3 else None)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    pm.send('longitudinalPlanSP', plan_sp_send)
