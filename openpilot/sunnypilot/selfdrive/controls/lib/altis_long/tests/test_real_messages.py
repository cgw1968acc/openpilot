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
    out = p.a_target(-2.0, 16.0, radar_lead(22.0, 9.7, -3.5), False)
  assert out < -2.0
  # no lead, and off: the plan is returned as it is
  p = AltisPlanner(DT_MDL)
  assert p.a_target(-0.5, 16.0, radar_lead(0.0, 0.0, present=False), False) == -0.5
  assert p.a_target(0.3, 5.0, radar_lead(8.0, 5.0), True) == 0.3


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
