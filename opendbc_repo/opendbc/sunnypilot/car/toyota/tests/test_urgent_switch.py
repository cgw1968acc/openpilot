from types import SimpleNamespace as N

from opendbc.sunnypilot.car.toyota.urgent_switch import UrgentSwitch, need_decel

KPH = 1 / 3.6


def lead(d, v_kph, a=0.0):
  return N(present=True, dRel=d, vLead=v_kph * KPH, aLeadK=a)


def test_need_on_and_off_with_hysteresis():
  sw = UrgentSwitch(0.03)
  sw.prev_d = 27.5
  assert not sw.update(57.6 * KPH, lead(27.4, 45.6, -2.54), False)     # need ~2.7: below NEED_ON (4.0 since 2026-12-16)
  sw.prev_d = 22.1
  assert sw.update(57.6 * KPH, lead(22.0, 35.0, -3.5), False)          # need ~5.3 >= NEED_ON
  assert sw.active and not sw.cutin
  sw.update(55 * KPH, lead(27.0, 44, -2.0), False)                     # need ~2.0: still on (off below 1.5)
  assert sw.active
  sw.update(48 * KPH, lead(26.0, 44, -0.3), False)
  assert not sw.active


def test_a_lead_that_only_slows_does_not_switch_it_on():
  # dppb 12-16 15:33:19 (63.9 km/h, 28.1 m = 1.6 s, lead 53.8 km/h, aLeadK -2.07, need 2.2), 12-01 20:41:37 and the
  # Cross's fe 14:17: the old "regime" rule switched on at once here, whatever the need
  for v, d, vl, al in ((63.9, 28.1, 53.8, -2.07), (56.6, 25.1, 44.5, -1.76), (100.8, 43.8, 94.1, -1.93)):
    sw = UrgentSwitch(0.03)
    sw.prev_d = d + 0.2
    assert not sw.update(v * KPH, lead(d, vl, al), False) and not sw.active and sw.need < 2.5


def test_1658_a_lead_braking_rather_hard_does_not_switch_it_on():
  # dppb 12-16 16:58:50-52 (48 km/h, 21 m, lead 47 -> 25 km/h in 2 s): need 2.54 / 3.59 / 3.41
  for v, d, vl, al in ((48.0, 20.6, 39.1, -2.44), (46.7, 19.0, 34.0, -3.15), (41.5, 17.2, 29.8, -3.06)):
    sw = UrgentSwitch(0.03)
    sw.prev_d = d + 0.2
    assert not sw.update(v * KPH, lead(d, vl, al), False) and 2.4 < sw.need < 4.0


def test_disengaged_and_need():
  sw = UrgentSwitch(0.03)
  assert not sw.update(100 * KPH, lead(43.8, 94.1, -1.93), True)
  assert need_decel(20.0, 30.0, 20.0, 0.0) == 0.0
