"""Which of the owner's two cars this is, for a branch that serves both.

Both the Corolla Cross Hybrid and the Corolla Altis Hybrid fingerprint as TOYOTA_COROLLA_TSS2 and get the same
CarParams (mass, wheelbase, steer ratio), but they brake, creep and steer differently, so the tuning that this
branch adds needs two sets of numbers. The firmware versions tell them apart:

                 EPS (0x7a1)     ABS (0x7b0)    camera (0x750 / 0x6d)
  Cross Hybrid   8965B16210      F152616070     8646F1619000   (Taiwan, VIN RKLKCAAG..., fingerprints_ext.py)
  Altis Hybrid   8965B12470      F152612800     8646F1202100   (rlogs of 2026-12-27, comma 3X)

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


def car_variant(car_fw) -> str:
  matches = 0
  for ecu, versions in ALTIS_FW.items():
    if any(fw.ecu == ecu and any(v in bytes(fw.fwVersion) for v in versions) for fw in (car_fw or [])):
      matches += 1
  return ALTIS_HYBRID if matches >= ALTIS_MIN_MATCHES else CROSS_HYBRID


def select(variant: str, cross, altis):
  """The number (or table) for this car: `cross` unless the car is the Altis."""
  return altis if variant == ALTIS_HYBRID else cross
