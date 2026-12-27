import pytest

from opendbc.sunnypilot.car.toyota.brake_onset import DeliveryMakeUp

DT = 0.03


def settle(m, cmd, v, active=True, n=40):
  out = cmd
  for _ in range(n):
    out = m.apply_sp(cmd, cmd, v, active)
  return out


def test_the_cross_is_never_touched():
  m = DeliveryMakeUp(DT, False)
  for v in (1.0, 2.0, 3.0, 5.0, 10.0):
    for cmd in (-0.2, -0.6, -1.2, -2.5, 0.5):
      assert settle(m, cmd, v) == cmd


def test_altis_values_by_speed():
  m = DeliveryMakeUp(DT, True)
  assert settle(m, -0.8, 12 / 3.6) == pytest.approx(-1.0)          # hand-over: 25 % of the request, at most 0.20
  m.reset()
  assert settle(m, -0.6, 12 / 3.6) == pytest.approx(-0.75)
  m.reset()
  assert settle(m, -0.6, 7 / 3.6) == pytest.approx(-0.6 - 0.25 * 0.15 - 0.15)   # hand-over fading in + LOW_EXTRA
  m.reset()
  assert settle(m, -0.6, 3 / 3.6) == -0.6                          # nothing at 3 km/h: the car delivers there
  m.reset()
  assert settle(m, -0.6, 25 / 3.6) == -0.6


def test_not_for_a_light_touch_a_firm_brake_or_fcw():
  m = DeliveryMakeUp(DT, True)
  assert settle(m, -0.2, 12 / 3.6) == -0.2
  m.reset()
  assert settle(m, -1.6, 12 / 3.6) == -1.6
  m.reset()
  assert settle(m, -0.8, 12 / 3.6, active=False) == -0.8


def test_comes_and_goes_at_one_metre_per_second_cubed():
  m = DeliveryMakeUp(DT, True)
  first = m.apply_sp(-0.8, -0.8, 12 / 3.6, True)
  assert first == pytest.approx(-0.8 - 1.0 * DT)
  settle(m, -0.8, 12 / 3.6)
  assert m.apply_sp(-0.8, -0.8, 30 / 3.6, True) == pytest.approx(-1.0 + 1.0 * DT)
