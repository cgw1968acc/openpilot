from types import SimpleNamespace as N

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import lead_distance as L


def radar(present, d_rel=0.0):
  return N(leadOne=N(present=present, dRel=d_rel))


def test_one_decimal_below_ten_metres_whole_metres_above():
  assert L.text(L.shown_distance(3.46, None)) == "3.5"
  assert L.text(L.shown_distance(9.94, None)) == "9.9"
  assert L.text(L.shown_distance(10.4, None)) == "10"
  assert L.text(L.shown_distance(37.6, None)) == "38"


def test_number_does_not_flicker_between_two_neighbours():
  shown = L.shown_distance(24.4, None)
  assert shown == 24.0
  assert L.shown_distance(24.6, shown) == 24.0 and L.shown_distance(24.7, shown) == 24.0  # inside the hysteresis
  assert L.shown_distance(24.9, shown) == 25.0
  assert L.shown_distance(31.0, shown) == 31.0                                           # a jump is followed at once
  near = L.shown_distance(3.5, None)
  assert L.shown_distance(3.57, near) == 3.5 and L.shown_distance(3.6, near) == 3.6


def test_only_while_a_lead_is_tracked():
  ld = L.LeadDistance()
  ld.update(radar(False, 12.0))
  assert ld.shown is None
  ld.update(radar(True, 12.2))
  assert ld.shown == 12.0
  ld.update(None)
  assert ld.shown is None
