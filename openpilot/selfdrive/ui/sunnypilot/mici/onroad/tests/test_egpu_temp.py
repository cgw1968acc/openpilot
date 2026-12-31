from types import SimpleNamespace as N

from openpilot.selfdrive.ui.sunnypilot.mici.onroad import egpu_temp as E


def state(gpu, mem):
  return N(tempC=gpu, memoryTempC=mem)


def test_always_shown_and_plain_at_the_temperatures_driven():
  t = E.EgpuTemp()
  for gpu, mem in ((60, 73), (73, 84), (75, 86), (68, 80)):   # median, 90th percentile, highest of December, 12-31 noon
    t.update(state(gpu, mem))
    assert t.parts == [(f"G{gpu}°", E.NONE), (f"M{mem}°", E.NONE)] and t.level == E.NONE


def test_each_reading_takes_its_own_colour():
  t = E.EgpuTemp()
  t.update(state(78, 90))
  assert t.parts == [("G78°", E.NONE), ("M90°", E.WARN)] and t.level == E.WARN
  t.update(state(91, 80))
  assert t.parts == [("G91°", E.WARN), ("M80°", E.NONE)]
  t.update(state(101, 91))
  assert t.parts == [("G101°", E.LIMIT), ("M91°", E.WARN)] and t.level == E.LIMIT
  t.update(state(101, 96))
  assert t.parts == [("G101°", E.LIMIT), ("M96°", E.LIMIT)]


def test_no_colour_flicker_at_an_edge_and_gone_when_stale():
  t = E.EgpuTemp()
  t.update(state(70, 89.4))
  assert t.mem == E.NONE
  t.update(state(70, 90.0))
  assert t.mem == E.WARN
  t.update(state(70, 88.5))                                   # inside the hysteresis
  assert t.mem == E.WARN
  t.update(state(70, 87.9))
  assert t.mem == E.NONE
  t.update(state(70, 95.0))
  assert t.mem == E.LIMIT
  t.update(state(70, 93.5))
  assert t.mem == E.LIMIT
  t.update(state(70, 92.9))
  assert t.mem == E.WARN
  t.update(None)                                              # chestnutState missing or stale
  assert t.parts == [] and t.level == E.NONE
  t.update(state(70, 88.5))                                   # and the hysteresis does not survive that
  assert t.mem == E.NONE and t.parts[1] == ("M88°", E.NONE)


def test_limits_are_the_stock_overheat_limits():
  from openpilot.system.hardware.chestnut import status
  assert E.GPU_WARN == status.GPU_TEMP_LIMIT - 10.0 and E.MEM_WARN == status.MEMORY_TEMP_LIMIT - 5.0
