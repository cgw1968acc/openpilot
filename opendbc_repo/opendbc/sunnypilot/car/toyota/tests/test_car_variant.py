from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.toyota.car_variant import ALTIS_HYBRID, CROSS_HYBRID, car_variant, is_altis, select, variant_from_can

Ecu = CarParams.Ecu


def _fw(*pairs):
  return [CarParams.CarFw(ecu=e, fwVersion=v) for e, v in pairs]


# as reported on the comma 3X, route 00000220 (2026-12-27)
ALTIS = _fw((Ecu.abs, b'F152612800\x00\x00\x00\x00\x00\x00'), (Ecu.srs, b'8917F02D71\x00\x00\x00\x00\x00\x00'),
            (Ecu.eps, b'\x018965B12470\x00\x00\x00\x00\x00\x00'),
            (Ecu.fwdCamera, b'\x028646F1202100\x00\x00\x00\x008646G2601400\x00\x00\x00\x00'),
            (Ecu.fwdRadar, b'\x018821F3301200\x00\x00\x00\x00'))
# the Taiwan Corolla Cross Hybrid (fingerprints_ext.py)
CROSS = _fw((Ecu.engine, b'\x02896630A67000\x00\x00\x00\x008966A4703000\x00\x00\x00\x00'),
            (Ecu.eps, b'8965B16210\x00\x00\x00\x00\x00\x00'), (Ecu.abs, b'F152616070\x00\x00\x00\x00\x00\x00'),
            (Ecu.fwdCamera, b'\x028646F1619000\x00\x00\x00\x008646G2601400\x00\x00\x00\x00'))


def test_the_altis_is_recognised_from_its_firmware():
  assert car_variant(ALTIS) == ALTIS_HYBRID


def test_the_altis_with_one_ecu_missing_is_still_the_altis():
  assert car_variant([f for f in ALTIS if f.ecu != Ecu.abs]) == ALTIS_HYBRID
  assert car_variant([f for f in ALTIS if f.ecu != Ecu.eps]) == ALTIS_HYBRID


def test_everything_else_keeps_the_cross_numbers():
  assert car_variant(CROSS) == CROSS_HYBRID
  assert car_variant([]) == CROSS_HYBRID       # fixed platform, no firmware query (the Cross)
  assert car_variant(None) == CROSS_HYBRID
  assert car_variant([f for f in ALTIS if f.ecu == Ecu.eps]) == CROSS_HYBRID  # one match alone is not enough
  # the shared second camera version (8646G2601400) and the radar must not count
  assert car_variant(_fw((Ecu.fwdCamera, b'\x028646F1619000\x00\x00\x00\x008646G2601400'), (Ecu.fwdRadar, b'\x018821F3301200'))) == CROSS_HYBRID


def test_select():
  assert select(CROSS_HYBRID, -0.34, -0.32) == -0.34
  assert select(ALTIS_HYBRID, -0.34, -0.32) == -0.32


def test_only_the_cross_tracks_the_set_speed_in_software():
  from opendbc.car import structs
  from opendbc.car.toyota.interface import CarInterface
  from opendbc.car.toyota.values import CAR
  fp = {0: {0x127: 8, 0x245: 5}, 1: {}, 2: {}}

  def sp(car_fw):
    cp = CarInterface.get_params(CAR.TOYOTA_COROLLA_TSS2, fp, car_fw, True, False, False)
    return CarInterface.get_params_sp(cp, CAR.TOYOTA_COROLLA_TSS2, fp, car_fw, True, False, False)

  assert sp(CROSS).pcmCruiseSpeed is False   # the ceiling mode: short press +/-5 in software
  assert sp([]).pcmCruiseSpeed is False      # the Cross on its fixed platform (no firmware list)
  assert sp(ALTIS).pcmCruiseSpeed is True    # stock: the set speed is the PCM's


ALTIS_CAN = {0: {0x127: 8, 0x245: 5, 0x3AE: 8}, 1: {}, 2: {}}
CROSS_CAN = {0: {0x127: 8, 0x245: 5, 0x32C: 8, 0x3FD: 8, 0x639: 8}, 1: {}, 2: {}}


def test_the_car_is_known_from_its_own_broadcasts():
  assert variant_from_can(ALTIS_CAN) == ALTIS_HYBRID
  assert variant_from_can(CROSS_CAN) == CROSS_HYBRID
  # no firmware answer at all (a failed query, or the Cross's fixed platform): the broadcasts still decide
  assert car_variant([], ALTIS_CAN) == ALTIS_HYBRID
  assert car_variant(None, CROSS_CAN) == CROSS_HYBRID
  # and they outrank the firmware
  assert car_variant(CROSS, ALTIS_CAN) == ALTIS_HYBRID
  assert car_variant(ALTIS, CROSS_CAN) == CROSS_HYBRID


def test_unclear_broadcasts_fall_back_to_the_firmware():
  mixed = {0: {0x3AE: 8, 0x32C: 8}}
  partial = {0: {0x32C: 8, 0x3FD: 8}}
  for fp in (None, {}, {0: {}}, {0: {0x127: 8}}, mixed, partial):
    assert variant_from_can(fp) is None
    assert car_variant(ALTIS, fp) == ALTIS_HYBRID
    assert car_variant(CROSS, fp) == CROSS_HYBRID
  assert variant_from_can({0: {}, 2: {0x3AE: 8}}) is None   # bus 0 only


def test_the_altis_without_any_firmware_keeps_the_stock_set_speed():
  from opendbc.car.toyota.interface import CarInterface
  from opendbc.car.toyota.values import CAR
  for fp, want in ((ALTIS_CAN, True), (CROSS_CAN, False)):
    cp = CarInterface.get_params(CAR.TOYOTA_COROLLA_TSS2, fp, [], True, False, False)
    sp = CarInterface.get_params_sp(cp, CAR.TOYOTA_COROLLA_TSS2, fp, [], True, False, False)
    assert sp.pcmCruiseSpeed is want
    assert is_altis(sp) is want          # the flag the tuned modules read


def test_another_toyota_is_never_the_altis():
  from opendbc.car.toyota.interface import CarInterface
  from opendbc.car.toyota.values import CAR
  cp = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2, ALTIS_CAN, [], True, False, False)
  assert not is_altis(CarInterface.get_params_sp(cp, CAR.TOYOTA_RAV4_TSS2, ALTIS_CAN, [], True, False, False))
