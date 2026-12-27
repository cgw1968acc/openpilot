from types import SimpleNamespace as N

from openpilot.sunnypilot.selfdrive.controls.lib.altis_long import urgent_brake as U

DT = 0.05
KPH = 1 / 3.6


def lead(d, v_kph, a=0.0, present=True):
  return N(present=present, dRel=d, vLead=v_kph * KPH, aLeadK=a)


def test_a_real_emergency_switches_on_soft_then_builds_to_the_maximum():
  # 58 km/h, lead 22 m at 35 km/h braking -3.5 -> need ~5.3 (NEED_ON 4.0 since 2026-12-16)
  ub = U.UrgentBrake(DT)
  first = ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -2.07, False)
  assert ub.active and first > U.ACCEL_MIN                          # soft start first (owner: every brake starts soft)
  outs = [first] + [ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -2.07, False) for _ in range(20)]
  assert ub.switch.need >= U.NEED_FULL and outs[-1] == U.ACCEL_MIN
  steps = [outs[i] - outs[i + 1] for i in range(len(outs) - 1)]
  assert max(steps) <= U.J_NEED_V[-1] * DT + 1e-9                   # built at <= J(need), no jump


def test_1658_a_lead_braking_rather_hard_leaves_the_plan_alone():
  # dppb 12-16 16:58:50-52 (48 km/h, 21 m; lead 47 -> 25 km/h in 2 s, need 2.54 / 3.59 / 3.41 / 2.34): switched on at
  # NEED_ON 2.5 and sent -3.5 (the car -4.25); and the Cross's f8 00:39 (need ~2.7). The MPC's own brake handles these.
  for v, d, vl, al in ((48.0, 20.6, 39.1, -2.44), (46.7, 19.0, 34.0, -3.15), (41.5, 17.2, 29.8, -3.06), (57.6, 27.4, 45.6, -2.54)):
    ub = U.UrgentBrake(DT)
    ub.switch.prev_d = d + 0.2
    assert ub.update(v * KPH, lead(d, vl, al), -2.07, False) == -2.07 and not ub.active
    assert 2.4 < ub.switch.need < 4.0


def test_normal_following_and_a_firm_lead_brake_do_not_switch():
  ub = U.UrgentBrake(DT)
  # 58 km/h, 2.5 s gap (40.3 m), lead braking -2.0 from the same speed: need ~1.3 
  assert ub.update(58 * KPH, lead(40.3, 58, -2.0), -1.2, False) == -1.2
  # steady following / lead faster
  assert ub.update(58 * KPH, lead(29.5, 58, 0.0), 0.1, False) == 0.1
  # below 40 km/h never
  ub = U.UrgentBrake(DT)
  ub.switch.prev_d = 8.3                                                  # tracked before (not a cut-in)
  assert ub.update(35 * KPH, lead(8.0, 10, -3.0), -2.5, False) == -2.5
  assert not ub.active


def test_stopped_lead_needs_more():
  ub = U.UrgentBrake(DT)
  v = 50 * KPH  # need = v^2 / 2 / (d - 3.2 - v 0.5)
  assert ub.update(v, lead(45.0, 0), -2.0, False) == -2.0          # need ~2.8 < 3.0: the stop target's job
  ub.update(v, lead(38.0, 0), -2.0, False)
  assert ub.active                                                 # need ~3.5 > 3.0


def test_off_and_smooth_handback():
  ub = U.UrgentBrake(DT)
  for _ in range(4):
    ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -2.07, False)
  a_on = ub.a
  assert a_on < -2.07
  out = ub.update(30 * KPH, lead(30.0, 30, 0.0), -1.0, False)     # need gone -> hand back at J_HANDBACK
  assert not ub.active and abs(out - (a_on + U.J_HANDBACK * DT)) < 1e-9
  for _ in range(100):
    out = ub.update(30 * KPH, lead(30.0, 30, 0.0), -1.0, False)
  assert out == -1.0
  ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -2.07, False)
  assert ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), 0.3, True) == 0.3   # disengaged: untouched


def test_a_lead_that_only_slows_leaves_the_plan_alone():
  # dppb 12-16 15:33 (the old f8 "regime" rule switched on here at need 1.9-2.2 and sent -2.7): the plan stays the MPC's
  for v, d, vl, al in ((64.1, 28.8, 55.7, -1.78), (63.9, 28.1, 53.8, -2.07), (58.4, 28.2, 51.0, -1.75)):
    ub = U.UrgentBrake(DT)
    ub.switch.prev_d = d + 0.2
    assert ub.update(v * KPH, lead(d, vl, al), -0.5, False) == -0.5 and not ub.active


def test_cut_in_skips_the_soft_start():
  # following 40 m back at 60 km/h; a car cuts in 12 m ahead at 40 km/h (0.72 s, need ~2.6): full brake at once
  ub = U.UrgentBrake(DT)
  ub.update(60 * KPH, lead(40.0, 60), 0.0, False)
  assert ub.update(60 * KPH, lead(12.0, 40), -0.5, False) == U.ACCEL_MIN
  # the same jump but the new car is faster (no need): nothing
  ub = U.UrgentBrake(DT)
  ub.update(60 * KPH, lead(40.0, 60), 0.0, False)
  assert ub.update(60 * KPH, lead(12.0, 65), 0.1, False) == 0.1
  # a lead closing in normally (no jump) starts soft
  ub = U.UrgentBrake(DT)
  ub.switch.prev_d = 22.3
  ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -0.5, False)       # need ~5.3, tracked closing in (no jump)
  assert ub.active and ub.a > U.ACCEL_MIN



def test_need_falling_eases_off_to_the_need():
  # once on, a need that falls below NEED_FULL is followed in proportion (K_NEED x need), eased at J_EASE
  ub = U.UrgentBrake(DT)
  ub.switch.prev_d = 22.3
  for _ in range(20):
    ub.update(57.6 * KPH, lead(22.0, 35.0, -3.5), -0.21, False)    # need ~5.3: on, at the maximum
  a0 = ub.a
  assert a0 == U.ACCEL_MIN
  out = ub.update(57.6 * KPH, lead(22.0, 35.0, -1.0), -0.21, False)  # need ~2.2: still on, lighter target
  assert ub.active and a0 < out <= a0 + U.J_EASE * DT + 1e-9
  for _ in range(40):
    out = ub.update(57.6 * KPH, lead(22.0, 35.0, -1.0), -0.21, False)
  assert ub.active and 1.5 < ub.switch.need < 2.5 and abs(out + U.K_NEED * ub.switch.need) < 0.05
