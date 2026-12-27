from types import SimpleNamespace as NS

from openpilot.selfdrive.ui.sunnypilot.onroad.lead_distance import LeadDistanceBig, label


def _rs(present, d_rel=0.0):
  return NS(leadOne=NS(present=present, dRel=d_rel))


def test_label_carries_the_unit():
  assert label(3.5) == "3.5 m"
  assert label(9.9) == "9.9 m"
  assert label(23.0) == "23 m"


def test_shown_only_while_a_lead_is_tracked():
  d = LeadDistanceBig()
  d.update(None)
  assert d.shown is None
  d.update(_rs(True, 3.52))
  assert d.shown == 3.5
  d.update(_rs(True, 3.56))      # inside the hysteresis: the number does not flicker
  assert d.shown == 3.5
  d.update(_rs(False))
  assert d.shown is None
