from openpilot.sunnypilot.modeld_v2.big_model_retry import BigModelRetry, PARK_T

DT = 0.05


def run(r, n, park, engaged=False):
  return [r.update(park, engaged) for _ in range(n)]


def test_nothing_without_a_failure():
  r = BigModelRetry(DT)
  assert not any(run(r, 400, True))


def test_one_cycle_after_two_seconds_in_park():
  r = BigModelRetry(DT)
  r.failed()
  assert not any(run(r, 400, False))                 # driving on with the small model: nothing
  out = run(r, 100, True)
  assert out.count(True) == 1 and out.index(True) == round(PARK_T / DT) - 1
  assert not any(run(r, 400, True))                  # only once


def test_park_must_be_continuous_and_not_engaged():
  r = BigModelRetry(DT)
  r.failed()
  assert not any(run(r, 30, True)) and not any(run(r, 5, False)) and not any(run(r, 30, True))
  assert not any(run(r, 200, True, engaged=True))
  assert run(r, 60, True).count(True) == 1


def test_a_second_failure_arms_again():
  r = BigModelRetry(DT)
  r.failed()
  assert any(run(r, 60, True))
  r.failed()
  assert run(r, 60, True).count(True) == 1
