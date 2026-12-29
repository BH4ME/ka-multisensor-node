const assert = require("assert");
const fs = require("fs");
const path = require("path");
const codec = require("./payload_codec.js");
const compactCodec = require("./payload_codec.compact.js");

function crc16(bytes, length) {
  let crc = 0xffff;
  for (let index = 0; index < length; index += 1) {
    crc ^= bytes[index];
    for (let bit = 0; bit < 8; bit += 1) {
      crc = (crc & 1) !== 0 ? ((crc >>> 1) ^ 0xa001) : (crc >>> 1);
    }
  }
  return crc & 0xffff;
}

function putU16(bytes, offset, value) {
  bytes[offset] = value & 0xff;
  bytes[offset + 1] = (value >>> 8) & 0xff;
}

function putU32(bytes, offset, value) {
  bytes[offset] = value & 0xff;
  bytes[offset + 1] = (value >>> 8) & 0xff;
  bytes[offset + 2] = (value >>> 16) & 0xff;
  bytes[offset + 3] = (value >>> 24) & 0xff;
}

function assertEquivalent(input) {
  assert.deepStrictEqual(
    compactCodec.decodeUplink(input),
    codec.decodeUplink(input),
  );
}

const payload = new Array(50).fill(0);
payload[0] = 0xc3;
payload[1] = 1;
putU16(payload, 2, (1 << 0) | (1 << 8));
putU32(payload, 4, 42);
putU32(payload, 8, 1770000123);
putU32(payload, 12, 0);
putU16(payload, 16, 2378);
putU32(payload, 18, 101177);
putU32(payload, 36, 0);
putU16(payload, 48, crc16(payload, 48));

const decoded = codec.decodeUplink({ fPort: 3, bytes: payload });
assert.deepStrictEqual(decoded.errors, undefined);
assert.strictEqual(decoded.data.sample_sequence, 42);
assert.strictEqual(decoded.data.temperature_c, 23.78);
assert.strictEqual(decoded.data.co_ppm, 0);
assert.strictEqual(decoded.data.no2_ppm, null);
assertEquivalent({ fPort: 3, bytes: payload });

const legacy = codec.decodeUplink({ fPort: 2, bytes: [0xf3, 0x7a, 0x01] });
assert.deepStrictEqual(legacy.errors, undefined);
assert.strictEqual(legacy.data.codec_ignored, true);
assert.strictEqual(legacy.data.f_port, 2);
assertEquivalent({ fPort: 2, bytes: [0xf3, 0x7a, 0x01] });

assertEquivalent({ fPort: 3, bytes: [] });
const badMagic = payload.slice();
badMagic[0] = 0;
assertEquivalent({ fPort: 3, bytes: badMagic });
const badVersion = payload.slice();
badVersion[1] = 2;
assertEquivalent({ fPort: 3, bytes: badVersion });
const badCrc = payload.slice();
badCrc[20] ^= 1;
assertEquivalent({ fPort: 3, bytes: badCrc });

let seed = 0x4d494e45;
function randomU32() {
  seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
  return seed;
}

for (let sample = 0; sample < 1000; sample += 1) {
  const frame = new Array(50).fill(0);
  frame[0] = 0xc3;
  frame[1] = 1;
  putU16(frame, 2, randomU32() & 0x07ff);
  putU32(frame, 4, randomU32());
  putU32(frame, 8, sample % 7 === 0 ? 0 : randomU32());
  putU32(frame, 12, randomU32());
  putU16(frame, 16, randomU32());
  putU32(frame, 18, randomU32());
  putU16(frame, 22, randomU32());
  putU16(frame, 24, randomU32());
  putU16(frame, 26, randomU32());
  putU16(frame, 28, randomU32());
  putU32(frame, 30, randomU32());
  putU16(frame, 34, randomU32());
  putU32(frame, 36, randomU32());
  putU32(frame, 40, randomU32());
  putU32(frame, 44, randomU32());
  putU16(frame, 48, crc16(frame, 48));
  assertEquivalent({ fPort: 3, bytes: frame });
}

const compactBytes = fs.statSync(
  path.join(__dirname, "payload_codec.compact.js"),
).size;
assert.ok(compactBytes < 2000, `compact codec is ${compactBytes} bytes`);

console.log(
  `chirpstack payload codec: reference/compact equivalence passed (${compactBytes} bytes)`,
);
