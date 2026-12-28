"""a late catch by the end line builds gently (route 00000204 11:13:13); everything else is as before"""
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long.stopping_controller import StoppingController

PID = car.CarControl.Actuators.LongControlState.pid
LIM = (-3.5, 2.0)


def _run(sc, plan, v, gaps, last=None):
  last, out = plan if last is None else last, []
  for d in gaps:
    cs = SimpleNamespace(vEgo=v, aEgo=0.05, standstill=False)
    _, last = sc.update(PID, PID, cs, plan, last, plan, LIM, True, lead_d=d, lead_v=0.0)
    out.append(last)
  return out


def test_the_floating_car_is_caught_at_the_late_rate_not_in_a_step():
  sc, v = StoppingController(-1.0), 1.45 / 3.6
  out = _run(sc, -0.28, v, [3.7] * 100)                      # the line (-0.45 at 1.45 km/h) arms at once
  assert sc.end_active
  steps = [a - b for a, b in zip([-0.28] + out, out)]
  assert max(steps) <= sc.END_LATE_RATE * 0.01 + 1e-9        # was 0.02 per frame (2 m/s^3)
  assert abs(out[9] - (-0.28 - 0.03)) < 1e-6                 # 0.1 s later: 0.03 firmer (was the whole 0.17)
  assert abs(out[-1] - sc._blend(v)) < 1e-6 and min(out) >= sc._blend(v) - 1e-9   # ends on the line, never past it


def test_a_plan_firmer_than_the_line_is_followed_at_the_full_rate():
  sc, v = StoppingController(-1.0), 1.45 / 3.6
  out = _run(sc, -1.5, v, [3.0] * 30, last=-0.28)
  assert abs(out[9] - (-0.28 - 0.20)) < 1e-6                 # 2 m/s^3


def test_above_the_late_speed_the_line_is_reached_at_the_full_rate():
  sc, v = StoppingController(-1.0), 6.0 / 3.6
  out = _run(sc, -0.30, v, [4.0] * 30)
  assert sc.end_active and abs(out[9] - (-0.30 - 0.20)) < 1e-6


def test_easing_along_the_line_is_unchanged():
  sc, last, out = StoppingController(-1.0), -0.65, []
  for k in range(80):                                        # 3 -> 1 km/h on the line
    v = (3.0 - 0.025 * k) / 3.6
    cs = SimpleNamespace(vEgo=v, aEgo=-0.5, standstill=False)
    _, last = sc.update(PID, PID, cs, -0.3, last, -0.3, LIM, True, lead_d=3.6, lead_v=0.0)
    out.append((last, sc._blend(v)))
  assert all(abs(o - l) < 0.03 for o, l in out[10:])
