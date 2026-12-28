# the Altis's long PID is tncr1's TSS2 table (dppb), and send.py's copies of the stock carcontroller numbers are its numbers
from opendbc.car.toyota import carcontroller as stock
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, CarControllerParams
from opendbc.sunnypilot.car.toyota.altis_send import send


def test_altis_uses_tncr1_long_tuning():
  CP = CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2)
  pid = send.altis_long_tune(CarControllerParams(CP))
  assert list(pid._k_i[0]) == [0., 0.3, 5.0, 12., 27., 36.]
  assert list(pid._k_i[1]) == [0.50, 0.52, 0.25, 0.23, 0.10, 0.09]


def test_stock_numbers_are_the_same():
  for name in ('ACCEL_WINDUP_LIMIT', 'ACCEL_WINDDOWN_LIMIT', 'ACCEL_PID_UNWIND', 'MAX_PITCH_COMPENSATION'):
    assert getattr(send, name) == getattr(stock, name), name
