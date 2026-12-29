/*
 * ChirpStack JavaScript payload codec for the node FPort=3 summary.
 *
 * The firmware sends little-endian fixed-point values. Battery runtime data is
 * intentionally not present in this frame.
 */

function readU16(bytes, offset) {
  return bytes[offset] | (bytes[offset + 1] << 8);
}

function readI16(bytes, offset) {
  var value = readU16(bytes, offset);
  return value & 0x8000 ? value - 0x10000 : value;
}

function readU32(bytes, offset) {
  return (bytes[offset] |
    (bytes[offset + 1] << 8) |
    (bytes[offset + 2] << 16) |
    (bytes[offset + 3] << 24)) >>> 0;
}

function readI32(bytes, offset) {
  return readU32(bytes, offset) | 0;
}

function hasField(mask, field) {
  return (mask & field) !== 0;
}

function crc16(bytes, length) {
  var crc = 0xffff;
  for (var index = 0; index < length; index += 1) {
    crc ^= bytes[index];
    for (var bit = 0; bit < 8; bit += 1) {
      crc = (crc & 1) !== 0 ? ((crc >>> 1) ^ 0xa001) : (crc >>> 1);
    }
  }
  return crc & 0xffff;
}

function optional(mask, field, value) {
  return hasField(mask, field) ? value : null;
}

function decodeUplink(input) {
  var bytes = input && input.bytes ? input.bytes : [];

  /*
   * The device still uses FPort=2 for the existing encrypted, fragmented
   * node protocol. ChirpStack invokes the application codec for every
   * uplink, so leave that legacy traffic visible without trying to parse it
   * as the public 50-byte summary.
   */
  if (input && typeof input.fPort === "number" && input.fPort !== 3) {
    return {
      data: {
        codec_ignored: true,
        f_port: input.fPort,
        payload_bytes: bytes.length
      }
    };
  }

  if (bytes.length !== 50) {
    return { errors: ["FPort=3 payload must be exactly 50 bytes"] };
  }
  if (bytes[0] !== 0xc3) {
    return { errors: ["invalid ChirpStack summary magic"] };
  }
  if (bytes[1] !== 1) {
    return { errors: ["unsupported ChirpStack summary version"] };
  }

  var expectedCrc = readU16(bytes, 48);
  var actualCrc = crc16(bytes, 48);
  if (expectedCrc !== actualCrc) {
    return { errors: ["ChirpStack summary CRC16 mismatch"] };
  }

  var validMask = readU16(bytes, 2);
  var epoch = readU32(bytes, 8);
  var temperature = readI16(bytes, 16) / 100;
  var pressure = readI32(bytes, 18);
  var pm1 = readU16(bytes, 22) / 10;
  var pm25 = readU16(bytes, 24) / 10;
  var pm4 = readU16(bytes, 26) / 10;
  var pm10 = readU16(bytes, 28) / 10;
  var sdpPressure = readI32(bytes, 30) / 1000;
  var sdpTemperature = readI16(bytes, 34) / 100;
  var co = readI32(bytes, 36) / 1000;
  var no2 = readI32(bytes, 40) / 1000;
  var so2 = readI32(bytes, 44) / 1000;

  return {
    data: {
      sample_sequence: readU32(bytes, 4),
      epoch_s: epoch === 0 ? null : epoch,
      error_flags: readU32(bytes, 12),
      valid_mask: validMask,
      temperature_c: optional(validMask, 1 << 0, temperature),
      pressure_pa: optional(validMask, 1 << 1, pressure),
      pm1_0_ug_m3: optional(validMask, 1 << 2, pm1),
      pm2_5_ug_m3: optional(validMask, 1 << 3, pm25),
      pm4_0_ug_m3: optional(validMask, 1 << 4, pm4),
      pm10_ug_m3: optional(validMask, 1 << 5, pm10),
      sdp33_pressure_pa: optional(validMask, 1 << 6, sdpPressure),
      sdp33_temperature_c: optional(validMask, 1 << 7, sdpTemperature),
      co_ppm: optional(validMask, 1 << 8, co),
      no2_ppm: optional(validMask, 1 << 9, no2),
      so2_ppm: optional(validMask, 1 << 10, so2)
    }
  };
}

/* Keep the file directly loadable by Node-based regression tests. ChirpStack
 * does not define `module`, so this has no effect in the device-profile VM. */
if (typeof module !== "undefined") {
  module.exports = { decodeUplink: decodeUplink };
}
