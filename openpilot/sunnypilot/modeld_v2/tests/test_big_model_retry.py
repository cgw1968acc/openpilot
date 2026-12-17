from openpilot.sunnypilot.modeld_v2.big_model_retry import BigModelRetry, PARK_T, RECOVER_T, recover_in_place

DT = 0.05


def run(r, n, park, engaged=False):
  return [r.update(park, engaged) for _ in range(n)]


def failed(r):
  # a failure whose in-place recovery was tried and did not work
  r.failed()
  assert [r.recover_due(True) for _ in range(20)].count(True) == 1


def test_nothing_without_a_failure():
  r = BigModelRetry(DT)
  assert not any(run(r, 400, True))


def test_one_cycle_after_two_seconds_in_park():
  r = BigModelRetry(DT)
  failed(r)
  assert not any(run(r, 400, False))                 # driving on with the small model: nothing
  out = run(r, 100, True)
  assert out.count(True) == 1 and out.index(True) == round(PARK_T / DT) - 1
  assert not any(run(r, 400, True))                  # only once


def test_park_must_be_continuous_and_not_engaged():
  r = BigModelRetry(DT)
  failed(r)
  assert not any(run(r, 30, True)) and not any(run(r, 5, False)) and not any(run(r, 30, True))
  assert not any(run(r, 200, True, engaged=True))
  assert run(r, 60, True).count(True) == 1


def test_a_second_failure_arms_again():
  r = BigModelRetry(DT)
  failed(r)
  assert any(run(r, 60, True))
  failed(r)
  assert run(r, 60, True).count(True) == 1


def test_in_place_recovery_is_tried_once_when_disengaged():
  r = BigModelRetry(DT)
  assert not any(r.recover_due(True) for _ in range(100))        # no failure: never
  r.failed()
  assert not any(r.recover_due(False) for _ in range(100))       # still engaged (soft disable running): wait
  out = [r.recover_due(True) for _ in range(100)]
  assert out.count(True) == 1 and abs(out.index(True) - RECOVER_T / DT) <= 1


def test_park_cycle_only_after_a_failed_recovery():
  r = BigModelRetry(DT)
  r.failed()
  assert not any(run(r, 200, True))                              # recovery not tried yet: no cycle
  assert any(r.recover_due(True) for _ in range(20))
  r.recovered()
  assert not any(run(r, 200, True))                              # it worked: no cycle


class _Model:
  DEV = "CPU"

  def __init__(self, ok):
    self.ok, self.runs = ok, 0

  def warmup(self):
    self.runs += 1
    if not self.ok:
      raise RuntimeError("model output not finite")


def test_recover_in_place_reports_the_warmup_result():
  good, bad = _Model(True), _Model(False)
  assert recover_in_place(good) is True and good.runs == 1
  assert recover_in_place(bad) is False and bad.runs == 1


def test_main_off_requests_the_cycle_while_driving():
  r = BigModelRetry(DT)
  assert not any(r.update(False, False, True) for _ in range(200))   # MAIN off without a failure: nothing
  failed(r)
  assert not any(r.update(False, False, False) for _ in range(200))  # driving on with MAIN on: nothing
  assert not any(r.update(False, True, True) for _ in range(200))    # still steering: nothing
  out = [r.update(False, False, True) for _ in range(100)]
  assert out.count(True) == 1 and abs(out.index(True) - PARK_T / DT) <= 1
