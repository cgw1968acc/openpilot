import pytest

from openpilot.cereal import log
from openpilot.sunnypilot.modeld_v2.supply_guard import SupplyFault, SupplyGuard


def feed(g, volts, dt=0.1, t0=0.0):
  """readings at 10 Hz; returns the index of the first fault or None"""
  for i, v in enumerate(volts):
    if g.fault(t0 + i * dt, int(round(v * 1000))) is not None:
      return i
  return None


def test_the_recorded_dips_do_not_trip():
  # the worst recorded: 8.8 V for 0.3 s (three readings in a row under 9.0 V), over and over
  assert feed(SupplyGuard(), [12.4, 9.6, 8.8, 8.9, 8.8, 9.3, 12.1] * 200) is None
  # five readings under 9 V = 0.4 s from the first to the last: still not
  assert feed(SupplyGuard(), [12.0] + [8.5] * 5 + [9.1]) is None


def test_half_a_second_under_nine_volts_trips_once_it_is_half_a_second():
  assert feed(SupplyGuard(), [12.0] + [8.9] * 10) == 6          # readings at 0.1 .. 0.6 s: the sixth is 0.5 s after the first
  g = SupplyGuard()
  assert feed(g, [8.9] * 4 + [9.0] + [8.9] * 5) is None          # one reading back at 9.0 V starts the count again
  assert feed(SupplyGuard(), [7.0, 7.0]) is None                  # however deep: not on single readings


def test_above_sixteen_volts_trips_at_once_and_not_at_sixteen():
  assert feed(SupplyGuard(), [13.9, 14.5, 16.0]) is None
  assert feed(SupplyGuard(), [13.9, 16.1]) == 1


def test_an_unread_supply_is_not_a_fault():
  assert feed(SupplyGuard(), [0.0] * 50) is None


class SM:
  def __init__(self):
    self.updated, self.valid, self.logMonoTime, self.msg = {'chestnutState': True}, {'chestnutState': True}, {'chestnutState': 0}, None

  def __getitem__(self, k):
    return self.msg

  def put(self, t, mv, valid=True, updated=True):
    m = log.Event.new_message()
    m.init('chestnutState').supplyVoltage = mv
    self.msg, self.logMonoTime['chestnutState'] = m.as_reader().chestnutState, int(t * 1e9)
    self.valid['chestnutState'], self.updated['chestnutState'] = valid, updated


def test_hook_with_the_real_message_only_while_the_big_model_runs():
  g, sm = SupplyGuard(), SM()
  for i in range(5):
    sm.put(i * 0.1, 8700)
    g.check_sp(sm, True)
  sm.put(0.5, 8700)
  with pytest.raises(SupplyFault, match="under 9000 mV"):
    g.check_sp(sm, True)
  # small model running: never, and the count does not carry over
  g = SupplyGuard()
  for i in range(20):
    sm.put(i * 0.1, 8700)
    g.check_sp(sm, False)
  sm.put(2.0, 8700)
  g.check_sp(sm, True)
  # the same message seen again (modeld runs at 20 Hz, the bridge is read at 10 Hz) and invalid messages do not count
  g = SupplyGuard()
  for i in range(40):
    sm.put(0.0, 8700, updated=(i == 0))
    g.check_sp(sm, True)
  for i in range(40):
    sm.put(i * 0.1, 8700, valid=False)
    g.check_sp(sm, True)
  sm.put(9.0, 16500)
  with pytest.raises(SupplyFault, match="above 16000 mV"):
    g.check_sp(sm, True)
