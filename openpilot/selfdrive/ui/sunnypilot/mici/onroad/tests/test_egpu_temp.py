from types import SimpleNamespace as N

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import egpu_temp as E


def state(gpu, mem):
  return N(tempC=gpu, memoryTempC=mem)


def test_nothing_at_the_temperatures_driven():
  t = E.EgpuTemp()
  for gpu, mem in ((60, 73), (73, 84), (75, 86), (68, 80)):   # median, 90th percentile, highest of December, 12-31 noon
    t.update(state(gpu, mem))
    assert t.label is None and t.level == E.NONE


def test_warning_shows_the_reading_nearer_to_its_limit():
  t = E.EgpuTemp()
  t.update(state(78, 90))
  assert (t.label, t.level) == ("MEM 90°C", E.WARN)
  t.update(state(91, 80))
  assert (t.label, t.level) == ("GPU 91°C", E.WARN)
  t.update(state(92, 91))                                     # both warn: memory is 4 under its limit, the GPU 8
  assert t.label == "MEM 91°C"
  t.update(state(101, 91))                                    # the one at its limit comes first
  assert (t.label, t.level) == ("GPU 101°C", E.LIMIT)
  t.update(state(101, 96))
  assert (t.label, t.level) == ("MEM 96°C", E.LIMIT)


def test_no_flicker_at_an_edge_and_gone_when_cool_or_stale():
  t = E.EgpuTemp()
  t.update(state(70, 89.4))
  assert t.label is None
  t.update(state(70, 90.0))
  assert t.level == E.WARN
  t.update(state(70, 88.5))                                   # inside the hysteresis
  assert t.level == E.WARN
  t.update(state(70, 87.9))
  assert t.label is None
  t.update(state(70, 95.0))
  assert t.level == E.LIMIT
  t.update(state(70, 93.5))
  assert t.level == E.LIMIT
  t.update(state(70, 92.9))
  assert t.level == E.WARN
  t.update(None)                                              # chestnutState missing or stale
  assert t.label is None and t.level == E.NONE
  t.update(state(70, 88.5))                                   # and the hysteresis does not survive that
  assert t.label is None


def test_limits_are_the_stock_overheat_limits():
  from openpilot.system.hardware.chestnut import status
  assert E.GPU_WARN == status.GPU_TEMP_LIMIT - 10.0 and E.MEM_WARN == status.MEMORY_TEMP_LIMIT - 5.0
