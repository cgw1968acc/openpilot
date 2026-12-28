"""the hooks called with the real messages they get on the device (a wrong field name only shows there)"""
from types import SimpleNamespace as N

from opendbc.car import structs
from opendbc.sunnypilot.car.toyota.urgent_switch import UrgentSend, lead_present
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.planner_hooks import AltisPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.radar_hooks import guard_leads_sp, lead_guards_sp, match_tracks_sp

ALTIS = N(flags=256)
CROSS = N(flags=0)


def radar_lead(d_rel, v_lead, a_lead=0.0, present=True):
  rs = log.RadarState.new_message()
  rs.leadOne.present, rs.leadOne.dRel, rs.leadOne.vLead, rs.leadOne.aLeadK = present, d_rel, v_lead, a_lead
  return rs.as_reader().leadOne


def test_planner_hooks_read_radar_state():
  p = AltisPlanner(DT_MDL)
  # 58 km/h, lead 22 m at 35 km/h braking -3.5: the urgent brake takes the plan firmer
  out = -2.0
  for _ in range(40):
    out = p.a_target(-2.0, 16.0, radar_lead(22.0, 9.7, -3.5), False, False, -2.0)
  assert out < -2.0
  # no lead, and off: the plan is returned as it is
  p = AltisPlanner(DT_MDL)
  assert p.a_target(-0.5, 16.0, radar_lead(0.0, 0.0, present=False), False, False, -0.5) == -0.5
  assert p.a_target(0.3, 5.0, radar_lead(8.0, 5.0), True, False, 0.0) == 0.3


def test_stop_slope_reads_radar_state():
  # 30 km/h, a standing lead 16 m ahead, the plan still light: the slope takes the stop over and asks more than the plan
  p = AltisPlanner(DT_MDL)
  out = -0.2
  for _ in range(30):
    out = p.a_target(-0.2, 30.0 / 3.6, radar_lead(16.0, 0.0), False, False, -0.2)
  assert p.stop_approach.phase == 'release' and out < -0.8
  # the same lead not present: the plan is returned as it is
  p = AltisPlanner(DT_MDL)
  assert p.a_target(-0.2, 30.0 / 3.6, radar_lead(16.0, 0.0, present=False), False, False, -0.2) == -0.2


def test_planner_hook_methods_read_the_real_messages():
  # the hook lines of longitudinal_planner.py with the messages plannerd really gets (2026-12-28: a field this base's
  # selfdriveState does not have was read here and plannerd died on the car; the closed-loop sim used stand-ins)
  import pytest
  try:
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
  except ImportError:   # a host without the compiled messaging library; runs on the device
    pytest.skip('messaging not built')
  ev = lambda which: getattr(log.Event.new_message(**{which: {}}), which)
  rs = log.RadarState.new_message()
  rs.leadOne.present, rs.leadOne.dRel, rs.leadOne.vLead = True, 16.0, 0.0
  cs = ev('carState'); cs.vEgo, cs.aEgo = 30.0 / 3.6, -0.2
  sm = {'radarState': rs.as_reader(), 'carState': cs.as_reader(), 'selfdriveState': ev('selfdriveState').as_reader(),
        'modelV2': ev('modelV2').as_reader()}
  me = N(altis_planner=AltisPlanner(DT_MDL))
  out = -0.2
  for _ in range(30):
    out = LongitudinalPlannerSP.altis_a_target_sp(me, -0.2, 30.0 / 3.6, sm, False)
  assert out < -0.8
  assert LongitudinalPlannerSP.altis_v_cruise_sp(me, sm, 20.0, 25.0) == 25.0
  assert LongitudinalPlannerSP.altis_should_stop_sp(me, False, 0.1, -0.32) is True
  assert LongitudinalPlannerSP.altis_should_stop_sp(me, False, 2.0, -0.32) is False
  assert LongitudinalPlannerSP.altis_should_stop_sp(N(altis_planner=None), False, 0.1, -0.32) is False   # any other car


def test_controls_hooks_read_the_real_messages():
  from openpilot.cereal import custom
  from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
  from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.controls_hooks import AltisControls, pcm_from_sp
  from openpilot.sunnypilot.selfdrive.controls.lib.engage_gas_onset import EngageGasOnset
  cs_sp = custom.CarStateSP.new_message()
  assert pcm_from_sp(cs_sp.as_reader()) is None and pcm_from_sp(None) is None
  cs_sp.pcmValid, cs_sp.pcmAccelNet, cs_sp.pcmNeutralForce = True, -0.5, 900.0
  assert pcm_from_sp(cs_sp.as_reader()) == (-0.5, 900.0)

  CP = N(stopAccel=-2.0, longitudinalTuning=N(kpBP=[0.], kpV=[0.], kiBP=[0.], kiV=[0.]))
  LoC = LongControl(CP, N(enableGasInterceptor=False))
  c, onset, limits = AltisControls(CP), EngageGasOnset(), (-3.5, 2.0)
  plan = log.LongitudinalPlan.new_message()
  plan.aTarget, plan.shouldStop, plan.hasLead = -0.6, False, True
  plan = plan.as_reader()
  v, lead, outs = 8.0 / 3.6, radar_lead(6.0, 0.0), []
  for _ in range(400):   # 4 s behind a standing lead, the car slowing as asked
    CS = N(vEgo=v, aEgo=-0.6 if v > 0.0 else 0.0, standstill=v <= 0.0, gasPressed=False, brakePressed=False,
           cruiseState=N(standstill=False, enabled=True), vCruise=40.0)
    a_t = c.long_target(LoC, plan, CS, True, lead, limits)
    accel = float(LoC.update(True, CS, a_t, plan.shouldStop, limits))
    outs.append(c.long_accel(LoC, accel, CS, plan, True, None, pcm_from_sp(cs_sp.as_reader()), onset))
    v = max(v - 0.6 * 0.01, 0.0)
  assert all(-3.5 <= o <= 0.0 for o in outs) and LoC.long_control_state in (LongCtrlState.pid, LongCtrlState.stopping)
  # long control off: nothing is sent
  CS = N(vEgo=5.0, aEgo=0.0, standstill=False, gasPressed=False, brakePressed=False, cruiseState=N(standstill=False, enabled=False), vCruise=40.0)
  a_t = c.long_target(LoC, plan, CS, False, None, limits)
  assert c.long_accel(LoC, float(LoC.update(False, CS, a_t, False, limits)), CS, plan, False, None, None, onset) == 0.0


def test_curve_speed_reads_the_model_message():
  p = AltisPlanner(DT_MDL)
  model = log.ModelDataV2.new_message().as_reader()   # empty model: no lane lines, no path
  assert p.v_cruise(model, 20.0, 25.0) == 25.0


def test_urgent_send_reads_car_control_sp():
  lead = structs.LeadData(status=True, dRel=22.0, vLead=9.7, aLeadK=-3.5)
  assert lead_present(lead) and lead_present(radar_lead(10.0, 5.0))
  assert not lead_present(structs.LeadData()) and not lead_present(radar_lead(0.0, 0.0, present=False))
  send = UrgentSend(0.03, True)
  assert send.update(16.0, lead, True, -2.0, -3.5) is True          # the switch is on and the plan brakes
  assert send.update(16.0, lead, False, -2.0, -3.5) is False         # not while long control is off
  assert UrgentSend(0.03, True).update(16.0, structs.LeadData(), True, -3.5, -3.5) is True   # full brake, no lead needed
  assert UrgentSend(0.03, True).update(4.0, lead, True, -3.5, -3.5) is False                 # not below 20 km/h
  assert UrgentSend(0.03, False).update(16.0, lead, True, -3.5, -3.5) is False               # never on the Cross


def test_radar_hooks_leave_the_cross_alone_and_fit_the_message():
  tracks = {1: N(dRel=30.0, yRel=0.0, vRel=0.0, vLead=10.0, cnt=50)}
  assert match_tracks_sp(CROSS, 10.0, None, tracks) is tracks
  assert lead_guards_sp(CROSS, DT_MDL) == []
  leads = [{"present": False}, {"present": False}]
  assert guard_leads_sp([], 10.0, leads, tracks, [0.0, 0.0]) is leads
  out = guard_leads_sp(lead_guards_sp(ALTIS, DT_MDL), 10.0, leads, tracks, [0.0, 0.0])
  rs = log.RadarState.new_message()
  rs.leadOne, rs.leadTwo = out          # radard assigns the dicts to the message like this
  assert rs.leadOne.present is False
