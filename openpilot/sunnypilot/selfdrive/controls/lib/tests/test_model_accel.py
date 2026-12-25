import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.model_accel import model_accel_candidate, MODEL_BP, lead_stop_limit, LEAD_MARGIN, \
  LEAD_GAP_MAX

V = 50 / 3.6
KPH = 1 / 3.6


def test_model_that_only_declines_to_speed_up_does_not_hold_back():
  assert model_accel_candidate(0.2, 0.65, 0.0, False, V) == pytest.approx(0.65)
  assert model_accel_candidate(0.5, 0.65, 0.0, False, V) == pytest.approx(0.65)
  assert 0.4 < model_accel_candidate(0.0, 0.65, 0.0, False, V) < 0.65        # route median at 50 kph: model about 0


def test_model_that_slows_is_unchanged():
  for a in (-0.5, -0.8, -2.0, -3.5):
    assert model_accel_candidate(a, 0.65, 0.0, False, V) == a
  assert model_accel_candidate(0.1, 0.65, 0.0, True, V) == 0.1               # shouldStop
  assert model_accel_candidate(0.1, 0.65, -0.25, False, V) == 0.1            # slowing for a curve
  assert model_accel_candidate(0.1, 0.65, -0.5, False, V) == 0.1


def test_never_below_the_model_never_above_the_others_and_continuous():
  prev = None
  for i in range(-100, 61):
    a = i / 100.
    for others in (-1.0, 0.0, 0.41, 0.65, 2.0):
      c = model_accel_candidate(a, others, 0.0, False, V)
      assert min(a, others) - 1e-9 <= c <= max(a, others) + 1e-9
      assert c >= a - 1e-9
    c = model_accel_candidate(a, 0.65, 0.0, False, V)
    if prev is not None:
      assert 0.0 <= c - prev <= 0.01 * (0.65 - MODEL_BP[0]) / (MODEL_BP[1] - MODEL_BP[0]) + 0.011   # monotonic, bounded slope
    prev = c


def test_lead_or_cruise_lower_than_the_model_wins_as_before():
  assert model_accel_candidate(0.1, -0.8, 0.0, False, V) == 0.1   # the planner's min() then takes -0.8


def test_unchanged_below_20_kph_and_fading_in_to_35():
  for v in (0.0, 1.0, 19.9 / 3.6):
    assert model_accel_candidate(0.2, 1.8, 0.0, False, v) == 0.2
  assert 0.2 < model_accel_candidate(0.2, 1.8, 0.0, False, 27.5 / 3.6) < 1.8
  assert model_accel_candidate(0.2, 1.8, 0.0, False, 35 / 3.6) == pytest.approx(1.8)


# ---- behind a lead at low speed the model does not brake much more than the distance asks for ----
def test_model_over_braking_behind_a_standing_lead_is_held_to_what_the_distance_needs():
  # route 80: 6.7 kph, lead standing 9.9 m ahead, model -1.1, lead MPC about -0.4, -0.27 would do
  out = lead_stop_limit(-1.1, -0.4, 6.7 * KPH, 9.9, 0.0)
  assert out == pytest.approx(-0.4 - LEAD_MARGIN)
  # the distance needs more than the others ask: the need decides
  v = 10 * KPH
  need = -v ** 2 / (2 * (5.5 - 3.5))
  assert lead_stop_limit(-3.0 + 1.6, -0.3, v, 5.5, 0.0) == pytest.approx(max(-1.4, need - LEAD_MARGIN))


def test_lead_limit_leaves_everything_else_alone():
  v = 10 * KPH
  assert lead_stop_limit(-1.1, -0.4, v, None) == -1.1                       # no lead
  assert lead_stop_limit(-1.1, -0.4, v, LEAD_GAP_MAX + 1.0, 0.0) == -1.1    # far lead
  assert lead_stop_limit(-1.1, -0.4, v, 9.0, v + 1.0) == -1.1               # lead pulling away
  assert lead_stop_limit(-0.3, -0.4, v, 9.0, 0.0) == -0.3                   # the model is not the lowest
  assert lead_stop_limit(-1.1, -0.4, 25 * KPH, 9.0, 0.0) == -1.1            # 25 kph and faster
  assert lead_stop_limit(-0.45, -0.4, v, 9.0, 0.0) == -0.45                 # inside the margin
  assert lead_stop_limit(-2.0, -0.4, v, 9.0, 0.0) == -2.0                   # urgent: the model keeps its say
  assert lead_stop_limit(-3.0, -0.4, v, 9.0, 0.0) == -3.0


def test_lead_limit_is_never_below_the_model_never_above_the_margin_and_fades():
  v = 10 * KPH
  prev = None
  for i in range(-300, 1):
    a = i / 100.
    out = lead_stop_limit(a, -0.4, v, 9.0, 0.0)
    assert a - 1e-9 <= out <= max(a, -0.4 - LEAD_MARGIN) + 1e-9
    if prev is not None:
      assert abs(out - prev) < 0.04   # continuous through the urgency fade
    prev = out
  mid = lead_stop_limit(-1.1, -0.4, 22.5 * KPH, 28.0, 0.0)                  # the distance needs -0.80 -> floor -0.90
  assert mid == pytest.approx(-1.0, abs=0.01)                                      # half way between 20 and 25 kph
  assert -2.0 < lead_stop_limit(-1.75, -0.4, v, 9.0, 0.0) < -0.5 - 0.5      # half way through the urgency fade


def test_planner_hook_reads_the_real_messages():
  """the hook is handed radarState.leadOne and modelV2: a wrong field name there stops plannerd on the car"""
  from openpilot.cereal import log
  from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
  from openpilot.sunnypilot.selfdrive.controls.lib.stop_line import StopLine, LINE_MARGIN
  p = LongitudinalPlannerSP.__new__(LongitudinalPlannerSP)
  p.stop_line = StopLine(0.05)
  lead = log.RadarState.new_message().leadOne
  lead.present, lead.dRel, lead.vLead = True, 9.9, 0.0
  cands = [(-0.4, "mpc", False), (0.5, "cruise", False), (-1.1, "e2e", False)]
  out = p.model_accel_candidate_sp(cands, "e2e", 0.0, 6.7 * KPH, lead)
  assert out[2][0] == pytest.approx(-0.4 - LEAD_MARGIN) and out[:2] == cands[:2]
  lead.present = False
  assert p.model_accel_candidate_sp(cands, "e2e", 0.0, 6.7 * KPH, lead) == cands
  assert p.model_accel_candidate_sp(cands, "e2e", 0.0, 6.7 * KPH) == cands
  md = log.ModelDataV2.new_message()                         # a real model message that plans a stop 15 m ahead
  md.position.x, md.velocity.x = [0.0, 8.0, 15.0, 15.0], [5.0, 2.5, 0.0, 0.0]
  v = 20 * KPH
  out = None
  for k in range(100):
    md.frameId = k + 1
    p.stop_line.odo = 0.0
    out = p.model_accel_candidate_sp([(0.5, "cruise", False), (-1.0, "e2e", False)], "e2e", 0.0, v, lead, md, False)
  assert out[1][0] == pytest.approx(-v ** 2 / (2 * (15.0 - LINE_MARGIN)), abs=1e-3)
