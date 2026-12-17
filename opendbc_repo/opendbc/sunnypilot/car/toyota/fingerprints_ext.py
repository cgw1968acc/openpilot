from opendbc.car.structs import CarParams
from opendbc.car.toyota.values import CAR

Ecu = CarParams.Ecu

FW_VERSIONS_EXT = {
  # Corolla Cross Hybrid, Taiwan market (VIN RKLKCAAG..., 2026 firmware query on the comma four): none of its engine,
  # EPS, ABS and camera versions were in the table, so the car came up as MOCK / dashcam mode unless the platform was
  # fixed by hand. The radar version (8821F3301400) is already listed upstream.
  CAR.TOYOTA_COROLLA_TSS2: {
    (Ecu.engine, 0x700, None): [
      b'\x02896630A67000\x00\x00\x00\x008966A4703000\x00\x00\x00\x00',
    ],
    (Ecu.eps, 0x7a1, None): [
      b'8965B16210\x00\x00\x00\x00\x00\x00',
    ],
    (Ecu.abs, 0x7b0, None): [
      b'F152616070\x00\x00\x00\x00\x00\x00',
    ],
    (Ecu.fwdCamera, 0x750, 0x6d): [
      b'\x028646F1619000\x00\x00\x00\x008646G2601400\x00\x00\x00\x00',
    ],
  },
}


# The firmware query alone is not a reliable hybrid detector: on the Corolla Altis Hybrid (comma 3X) the hybrid
# ECU (0x7e2) answered in only 23 of 42 boots in the 2026-09-27 backup and not on the 2026-09-29 08:12 drive,
# and every miss ran the car as a petrol Corolla (stopAccel -0.02, 0.15 s actuator delay, no engine state).
# The CAN broadcast set is deterministic: hybrids send GEAR_PACKET_HYBRID (0x127) and GAS_PEDAL_HYBRID (0x245)
# and never GAS_PEDAL (0x2C1); petrol cars send 0x2C1 and neither of the others (openpilot v0.8.5 CAN
# fingerprints: Prius, Camry/Corolla/RX hybrids vs Camry, Highlander, RAV4 TSS2, Lexus IS; the Altis matched the
# hybrid pattern in all 42 boots). A petrol car therefore cannot match this rule, and the flag is set when either
# source says hybrid.


def hybrid_can_messages(fingerprint: dict[int, dict[int, int]]) -> bool:
  """True when CAN carries the hybrid-only gear/gas messages and not the petrol gas pedal message.

  Called next to the stock firmware check."""
  bus0 = fingerprint.get(0, {})
  return 0x127 in bus0 and 0x245 in bus0 and 0x2C1 not in bus0
