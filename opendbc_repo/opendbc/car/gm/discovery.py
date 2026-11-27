"""Conservative GM query-family and legacy CAN alias discovery."""
from opendbc.car.gm.values import CAR, CanBus
from opendbc.car.fingerprints import all_legacy_fingerprint_cars, eliminate_incompatible_cars
from opendbc.car.can_definitions import CanData
from opendbc.car.vin import is_valid_vin


def automatic_trax_candidate(candidate, fingerprint, candidates, vin):
  # This recorded 2025 Trax shares its CAN layout with Equinox and Silverado.
  compatible = set(candidates.get(CanBus.POWERTRAIN, ()))
  if (candidate is not None or CAR.CHEVROLET_TRAX not in compatible or
      not compatible <= {CAR.CHEVROLET_TRAX, CAR.CHEVROLET_EQUINOX, CAR.CHEVROLET_SILVERADO}):
    return candidate
  if (not isinstance(vin, str) or not is_valid_vin(vin) or
      not vin.startswith('KL77L') or vin[5] not in 'FGHJK' or
      vin[6] != 'E' or vin[7] not in '2P' or vin[9:11] != 'SC'):
    return candidate
  pt = fingerprint.get(CanBus.POWERTRAIN, {})
  if any(pt.get(address) != size for address, size in
         ((0xBE, 6), (0xD3, 2), (0x130, 3), (0x1C4, 8), (0x1E1, 7))):
    return candidate
  return CAR.CHEVROLET_TRAX


# GM VIN standards for MY2019 (USG 4698) and MY2020 (USG 4817), filed with NHTSA:
# 1GNS = Chevrolet MPV, position 5 C/K = 4x2/4x4, position 6 G/H/J/K = Suburban 1500
# LS/LT/Premier/FL (the Tahoe uses A-F), position 10 K/L = 2019/2020.
SUBURBAN_CAMERA_PT_SOURCES = {0xBE: 6, 0xF1: 6, 0xC9: 8, 0x184: 8, 0x1C4: 8, 0x1E1: 7, 0x34A: 5, 0x3D1: 8}


def automatic_suburban_camera_candidate(candidate, fingerprint, candidates, vin):
  # The K2 Suburban/Yukon camera layout collides with the Yukon and the union of
  # the recorded no-ACC Suburban fingerprints, so CAN alone never resolves it.
  compatible = set(candidates.get(CanBus.POWERTRAIN, ()))
  if (candidate is not None or CAR.GMC_YUKON not in compatible or
      not compatible <= {CAR.GMC_YUKON, CAR.CHEVROLET_SUBURBAN_CC}):
    return candidate
  if (not isinstance(vin, str) or not is_valid_vin(vin) or not vin.startswith('1GNS') or
      vin[4] not in 'CK' or vin[5] not in 'GHJK' or vin[9] not in 'KL'):
    return candidate
  pt = fingerprint.get(CanBus.POWERTRAIN, {})
  camera = fingerprint.get(CanBus.CAMERA, {})
  # Stock camera present (AEB and LKAS frames), and no camera ACC status: the alternate ACC layout.
  if (any(pt.get(address) != size for address, size in SUBURBAN_CAMERA_PT_SOURCES.items()) or
      camera.get(0x320) != 6 or camera.get(0x180) != 4 or 0x370 in camera or 0x370 in pt):
    return candidate
  return CAR.CHEVROLET_SUBURBAN_CAMERA


def automatic_volt_candidate(candidate, fingerprint, candidates):
  # Never replace an identified vehicle, firmware result, or explicit choice.
  # Only the known gateway/CC CAN collision can enter this refinement.
  if candidate is not None or set(candidates.get(CanBus.POWERTRAIN, ())) != {
      CAR.CHEVROLET_VOLT, CAR.CHEVROLET_VOLT_CC}:
    return candidate
  pt = fingerprint.get(CanBus.POWERTRAIN, {})
  camera = fingerprint.get(CanBus.CAMERA, {})
  required = {0xD3: 2, 0x130: 1, 0x17D: 6, 0x210: 4, 0x236: 5,
              0x184: 8, 0x34A: 5, 0x1C4: 8, 0xC9: 8, 0x1E1: 7, 0xF1: 6}
  # This recorded F1-brake installation mirrors PT on buses 0 and 2. A live
  # camera, interceptor, SASCM, radar bus, or another DLC/layout remains outside
  # this rule and retains normal discovery/manual configuration ownership.
  if (not pt or pt != camera or
      any(messages for bus, messages in fingerprint.items() if bus not in (CanBus.POWERTRAIN, CanBus.CAMERA)) or
      any(pt.get(address) != size for address, size in required.items()) or
      any(address in pt for address in (0xBE, 0x201, 0x2FF, 0x320))):
    return candidate
  # CAN topology cannot establish ECU programming. Keep automatic selection
  # conventional; a flashed direct-long installation selects plain Volt OBD
  # explicitly and opts into alpha long. Never override that manual selection.
  return CAR.CHEVROLET_VOLT_CC


def automatic_volt_ascm_candidate(candidate, fingerprint, candidates, vin):
  # The recorded 2018 SASCM Volt falls out of both legacy CAN candidate lists.
  if (candidate is not None or any(candidates.values()) or not isinstance(vin, str) or not is_valid_vin(vin) or
      not vin.startswith('1G1RD6S5') or vin[9] != 'J'):
    return candidate

  pt = fingerprint.get(CanBus.POWERTRAIN, {})
  camera = fingerprint.get(CanBus.CAMERA, {})
  radar = fingerprint.get(CanBus.OBSTACLE, {})
  required = {0xC9: 8, 0x180: 4, 0x184: 8, 0x1C4: 8, 0x1E1: 7,
              0x2FF: 4, 0x348: 5, 0x34A: 5, 0x370: 6}
  if (pt != camera or any(pt.get(address) != size for address, size in required.items()) or
      radar.get(0x460) != 8 or radar.get(0x474) != 8 or
      any(address in pt for address in (0xBE, 0x201)) or pt.get(0x320) not in (None, 3) or
      any(messages for bus, messages in fingerprint.items() if bus not in (CanBus.POWERTRAIN, CanBus.OBSTACLE, CanBus.CAMERA))):
    return candidate
  return CAR.CHEVROLET_VOLT_ASCM


# Frequent normal-bus frames observed on mirrored pedal installations. This is
# only diagnostic query-family evidence, never a vehicle/control fingerprint.
PEDAL_NORMAL_BUS_LAYOUT = {0xD3: 2, 0xBE: 6, 0xC9: 8, 0x1C4: 8,
                           0xF1: 6, 0x1E1: 7, 0x201: 6}


def pedal_normal_bus0_topology(fingerprint):
  if any(messages for bus, messages in fingerprint.items() if bus not in (0, 2)):
    return False
  return all(fingerprint.get(bus, {}).get(address) == size
             for bus in (0, 2) for address, size in PEDAL_NORMAL_BUS_LAYOUT.items())


def normal_bus0_topology(fingerprint):
  """Recognize the GM query family without choosing a vehicle or actuator owner."""
  if pedal_normal_bus0_topology(fingerprint):
    return True
  pt = {address: size for address, size in fingerprint.get(CanBus.POWERTRAIN, {}).items()
        if address < 0x800 and address not in (0x7DF, 0x7E0, 0x7E8)}
  if len(pt) < 8:
    return False
  # Common Global A driver/steering state is shared by gateway, ASCM, SDGM,
  # camera, CC and interceptor installations. Camera presence and pedal presence
  # are deliberately not query-family requirements. Both ECM DLCs are in GM's
  # existing legacy inventory; they do not select a parser or control profile.
  if (pt.get(0xC9) in (6, 8) and pt.get(0x184) == 8 and
      pt.get(0x1C4) == 8 and pt.get(0x1E1) == 7):
    return True
  # Older GM architectures use different state messages. Reuse the existing
  # all-brand CAN inventory only when every surviving identity belongs to GM.
  candidates = all_legacy_fingerprint_cars()
  for address, size in pt.items():
    candidates = eliminate_incompatible_cars(CanData(address, bytes(size), CanBus.POWERTRAIN), candidates)
    if not candidates:
      return False
  return bool(candidates) and all(candidate in CAR for candidate in candidates)
