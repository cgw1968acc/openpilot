from types import SimpleNamespace as N

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import dial_speed as D
from openpilot.sunnypilot.selfdrive.car.cruise_ext import TOYOTA_DIAL_SLOPE, TOYOTA_DIAL_OFFSET_KPH


def test_dial_speed_matches_the_set_speed_scale():
  assert D.dial_kph(0.0) == 0.0                                   # the dial reads 0 at a standstill
  assert abs(D.dial_kph(15.0) - (TOYOTA_DIAL_SLOPE * 15.0 + TOYOTA_DIAL_OFFSET_KPH / 2)) < 1e-9
  for v in (30.0, 60.0, 100.0):
    assert abs(D.dial_kph(v) - (TOYOTA_DIAL_SLOPE * v + TOYOTA_DIAL_OFFSET_KPH)) < 1e-9


def test_number_does_not_flicker_between_two_integers():
  shown = D.shown_value(79.4, 0)
  assert shown == 79
  assert D.shown_value(79.55, shown) == 79 and D.shown_value(79.45, shown) == 79   # inside the hysteresis
  assert D.shown_value(79.7, shown) == 80
  assert D.shown_value(0.2, 80) == 0


def test_only_with_the_toyota_software_set_speed():
  cp = N(brand="toyota", pcmCruise=True, openpilotLongitudinalControl=True)
  assert D.software_set_speed(cp, N(pcmCruiseSpeed=False))
  assert not D.software_set_speed(cp, N(pcmCruiseSpeed=True))
  assert not D.software_set_speed(N(brand="honda", pcmCruise=True, openpilotLongitudinalControl=True), N(pcmCruiseSpeed=False))
  assert not D.software_set_speed(None, None)


def test_sizes_and_colour_as_on_dpcr():
  assert D.SPEED_LABEL_SIZE == 54 and D.SPEED_LABEL_RGB == (0, 230, 90) and D.SET_SPEED_SIZE == 112
