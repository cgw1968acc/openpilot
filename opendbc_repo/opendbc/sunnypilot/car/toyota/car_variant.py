"""Which of the owner's two cars this is, for a branch that serves both.

Both the Corolla Cross Hybrid and the Corolla Altis Hybrid fingerprint as TOYOTA_COROLLA_TSS2 and get the same
CarParams (mass, wheelbase, steer ratio), but they brake, creep and steer differently, so the tuning that this
branch adds needs two sets of numbers. The firmware versions tell them apart:

                 EPS (0x7a1)     ABS (0x7b0)    camera (0x750 / 0x6d)
  Cross Hybrid   8965B16210      F152616070     8646F1619000   (Taiwan, VIN RKLKCAAG..., fingerprints_ext.py)
  Altis Hybrid   8965B12470      F152612800     8646F1202100   (rlogs of 2026-12-27, comma 3X)

Firmware needs a diagnostic query, and that query is not dependable (the Altis lost its hybrid ECU answer on 6 of 16
boots, 2026-12-27; the Cross runs on a fixed platform and is never queried). So the first answer comes from what the
car broadcasts by itself on bus 0 during the fingerprint second (owner 2026-12-27: "every time, 100 % the right
car"). First second of every route in the November / December backups, 204 Altis boots and 220 Cross boots:

  0x3AE                  Altis 204 / 204     Cross   0 / 220
  0x32C, 0x3FD, 0x639    Altis   0 / 204     Cross 220 / 220   (each of the three)

variant_from_can() answers only when both sides agree (the car's own address there, none of the other car's);
anything else falls through to the firmware.

car_variant() returns ALTIS_HYBRID only when the Altis is positively recognised. Everything else - the Cross, a
car with no firmware list (the Cross runs on a fixed platform and sends no diagnostic frames) or an unknown car -
returns CROSS_HYBRID, so the numbers this branch was built with stay the default and nothing changes for the
Cross. This is the single place that names a car; modules take their numbers from select().
"""
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu

CROSS_HYBRID = "crossHybrid"
ALTIS_HYBRID = "altisHybrid"

# each entry is a substring of the version the ECU reports (the reports carry length bytes and padding around it)
ALTIS_FW = {
  Ecu.eps: (b'8965B12470',),
  Ecu.abs: (b'F152612800',),
  Ecu.fwdCamera: (b'8646F1202100',),
}
ALTIS_MIN_MATCHES = 2  # two of the three ECUs: one answer may be missing, one alone is not enough


# bus 0 broadcasts, see the table above
ALTIS_ONLY_ADDRS = (0x3AE,)
CROSS_ONLY_ADDRS = (0x32C, 0x3FD, 0x639)


def variant_from_can(fingerprint) -> str | None:
  """the car from its own bus 0 broadcasts; None when they do not give one clear answer"""
  bus0 = fingerprint.get(0, {}) if fingerprint else {}
  altis = sum(a in bus0 for a in ALTIS_ONLY_ADDRS)
  cross = sum(a in bus0 for a in CROSS_ONLY_ADDRS)
  if altis == len(ALTIS_ONLY_ADDRS) and cross == 0:
    return ALTIS_HYBRID
  if cross == len(CROSS_ONLY_ADDRS) and altis == 0:
    return CROSS_HYBRID
  return None


def car_variant(car_fw, fingerprint=None) -> str:
  from_can = variant_from_can(fingerprint)
  if from_can is not None:
    return from_can
  matches = 0
  for ecu, versions in ALTIS_FW.items():
    if any(fw.ecu == ecu and any(v in bytes(fw.fwVersion) for v in versions) for fw in (car_fw or [])):
      matches += 1
  return ALTIS_HYBRID if matches >= ALTIS_MIN_MATCHES else CROSS_HYBRID


def select(variant: str, cross, altis):
  """The number (or table) for this car: `cross` unless the car is the Altis."""
  return altis if variant == ALTIS_HYBRID else cross


def is_altis(CP_SP) -> bool:
  """for the modules that run after the car is known: ToyotaFlagsSP.ALTIS_HYBRID in CarParamsSP, set by interface.py"""
  from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
  return bool(getattr(CP_SP, "flags", 0) & ToyotaFlagsSP.ALTIS_HYBRID.value)
