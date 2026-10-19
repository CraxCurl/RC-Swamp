// Test Suite: Swarm Telemetry, Parsing, Leaky Velocity Integration & Relative Kinematics
const assert = require('assert');

// 1. Leaky Integration with 0.04g deadband
function computeVelocity(vPrev, a, dt = 0.04) {
  const deadband = 0.04;
  const aEff = Math.abs(a) < deadband ? 0.0 : a;
  let v = (vPrev * 0.95) + (aEff * 9.81 * dt);
  if (aEff === 0.0 && Math.abs(v) < 0.008) v = 0.0;
  return v;
}

// Test stationary deadband: when acceleration is within +/- 0.04g, velocity leaks to 0.00 m/s
let v = 0.5; // initial velocity
for (let i = 0; i < 100; i++) {
  v = computeVelocity(v, 0.02, 0.04); // a = 0.02g (within 0.04g deadband)
}
assert.strictEqual(v, 0.0, 'Stationary noise within deadband must leak to 0.00 m/s');

// Test active acceleration: when acceleration exceeds deadband, velocity accumulates
let vActive = 0.0;
vActive = computeVelocity(vActive, 0.15, 0.04);
assert(vActive > 0.05, `Velocity should accumulate on acceleration: ${vActive}`);

// 2. Line parsing verification
function parseSerialLine(line) {
  const trimmed = line.trim();
  if (trimmed.startsWith('IMU:')) {
    return { type: 'IMU', data: JSON.parse(trimmed.slice(4)) };
  } else if (trimmed.startsWith('PEER_IMU:')) {
    return { type: 'PEER_IMU', data: JSON.parse(trimmed.slice(9)) };
  } else if (trimmed.startsWith('STATUS:')) {
    const kvStr = trimmed.slice(7);
    const pairs = kvStr.split(',');
    const statusObj = {};
    for (const p of pairs) {
      const [k, v] = p.split('=');
      if (k && v) statusObj[k.trim().toUpperCase()] = v.trim();
    }
    return { type: 'STATUS', data: statusObj };
  } else if (trimmed.startsWith('SWARM_SYNC:')) {
    return { type: 'SWARM_SYNC', enabled: trimmed.includes('ENABLED') };
  }
  return { type: 'UNKNOWN' };
}

// Test Master Node 1 telemetry
const masterLine = 'IMU:{"node":1,"pitch":0.00,"roll":0.00,"yaw":0.00,"ax":0.00,"ay":0.00,"az":1.00,"gx":0.00,"gy":0.00,"gz":0.00,"temp":36.5,"peerOnline":1}';
const resMaster = parseSerialLine(masterLine);
assert.strictEqual(resMaster.type, 'IMU');
assert.strictEqual(resMaster.data.node, 1);
assert.strictEqual(resMaster.data.pitch, 0.00);
assert.strictEqual(resMaster.data.az, 1.00);
assert.strictEqual(resMaster.data.temp, 36.5);
assert.strictEqual(resMaster.data.peerOnline, 1);

// Test Slave Node 2 telemetry with relative drift
const peerLine = 'PEER_IMU:{"node":2,"pitch":0.00,"roll":0.00,"yaw":0.00,"ax":0.00,"ay":0.00,"az":1.00,"gx":0.00,"gy":0.00,"gz":0.00,"temp":36.5,"dPitch":0.00,"dRoll":0.00}';
const resPeer = parseSerialLine(peerLine);
assert.strictEqual(resPeer.type, 'PEER_IMU');
assert.strictEqual(resPeer.data.node, 2);
assert.strictEqual(resPeer.data.pitch, 0.00);
assert.strictEqual(resPeer.data.dPitch, 0.00);
assert.strictEqual(resPeer.data.dRoll, 0.00);

// Relative Kinematics drift priority verification
const deltaPitch = (typeof resPeer.data.dPitch === 'number') ? resPeer.data.dPitch : (resMaster.data.pitch - resPeer.data.pitch);
const deltaRoll = (typeof resPeer.data.dRoll === 'number') ? resPeer.data.dRoll : (resMaster.data.roll - resPeer.data.roll);
assert.strictEqual(deltaPitch, 0.00);
assert.strictEqual(deltaRoll, 0.00);

// Test Status parsing for Master, Slave Connection (SLAVE_LINK), and ESP-NOW Mesh status
const statusLine = 'STATUS:NODE=MASTER,WIFI=CONNECTED,RSSI=-55,DRONE_IP=192.168.1.1,ESP_IP=192.168.1.100,BT=1,SLAVE_LINK=ONLINE,SWARM_SYNC=ON,DRONE=READY,CAM=LINKED';
const resStatus = parseSerialLine(statusLine);
assert.strictEqual(resStatus.type, 'STATUS');
assert.strictEqual(resStatus.data.NODE, 'MASTER');
assert.strictEqual(resStatus.data.SLAVE_LINK, 'ONLINE');
assert.strictEqual(resStatus.data.SWARM_SYNC, 'ON');
assert.strictEqual(resStatus.data.WIFI, 'CONNECTED');
assert.strictEqual(resStatus.data.BT, '1');

// Test Swarm Sync lines
assert.strictEqual(parseSerialLine('SWARM_SYNC:ENABLED').enabled, true);
assert.strictEqual(parseSerialLine('SWARM_SYNC:DISABLED').enabled, false);

// 3. Binary FPV Video Frame Parser Verification
function parseBinaryStreamBuffer(buffer) {
  const frames = [];
  const textChunks = [];
  let rxBuffer = buffer;

  while (rxBuffer.length > 0) {
    let magicIdx = -1;
    for (let i = 0; i <= rxBuffer.length - 4; i++) {
      if (rxBuffer[i] === 0xDE && rxBuffer[i+1] === 0xAD && rxBuffer[i+2] === 0xBE && rxBuffer[i+3] === 0xEF) {
        magicIdx = i;
        break;
      }
    }

    if (magicIdx === -1) {
      textChunks.push(rxBuffer);
      break;
    }

    if (magicIdx > 0) {
      textChunks.push(rxBuffer.subarray(0, magicIdx));
      rxBuffer = rxBuffer.subarray(magicIdx);
    }

    if (rxBuffer.length < 8) break;

    const frameLen = ((rxBuffer[4] << 24) >>> 0) + (rxBuffer[5] << 16) + (rxBuffer[6] << 8) + rxBuffer[7];
    if (frameLen <= 0 || frameLen > 200000) {
      rxBuffer = rxBuffer.subarray(4);
      continue;
    }

    if (rxBuffer.length < 8 + frameLen) break;

    const jpegBytes = rxBuffer.slice(8, 8 + frameLen);
    frames.push(jpegBytes);
    rxBuffer = rxBuffer.subarray(8 + frameLen);
  }

  return { frames, textChunks };
}

// Create a synthetic stream with: Text line + Binary Video Packet + Text line
const rawJpeg = Buffer.from([0xFF, 0xD8, 0x12, 0x34, 0x56, 0x78, 0xFF, 0xD9]); // 8 bytes JPEG
const header = Buffer.from([0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0x00, rawJpeg.length]);
const preText = Buffer.from('IMU:{"node":1,"pitch":0.00}\n');
const postText = Buffer.from('STATUS:NODE=MASTER,SLAVE_LINK=ONLINE\n');

const streamBuffer = Buffer.concat([preText, header, rawJpeg, postText]);
const parseResult = parseBinaryStreamBuffer(streamBuffer);

assert.strictEqual(parseResult.frames.length, 1, 'Should extract exactly 1 binary video frame');
assert.deepStrictEqual(parseResult.frames[0], rawJpeg, 'Extracted JPEG payload should match original');
assert.strictEqual(parseResult.textChunks.length, 2, 'Should extract 2 text chunks');
assert.strictEqual(parseResult.textChunks[0].toString(), 'IMU:{"node":1,"pitch":0.00}\n');
assert.strictEqual(parseResult.textChunks[1].toString(), 'STATUS:NODE=MASTER,SLAVE_LINK=ONLINE\n');

// 4. Command & Control character mapping
const COMMAND_KEYS = {
  takeoff: 'T',
  land: 'L',
  emergency_stop: 'S',
  calibrate_gyro: 'G',
  status_query: 'P',
  swarm_sync: 'M'
};

assert.strictEqual(COMMAND_KEYS.takeoff, 'T');
assert.strictEqual(COMMAND_KEYS.land, 'L');
assert.strictEqual(COMMAND_KEYS.emergency_stop, 'S');
assert.strictEqual(COMMAND_KEYS.calibrate_gyro, 'G');
assert.strictEqual(COMMAND_KEYS.status_query, 'P');
assert.strictEqual(COMMAND_KEYS.swarm_sync, 'M');

// 5. Applied Thrust physics calculation assertions
function calculateAppliedThrust(state, masterDrone) {
  const rawThr = state.throttle || 0;
  const isAirborne = !!state.isAirborne;
  const isFastFly = !!state.is_fast_fly;
  const isEstop = !!state.is_emergency_stop || !!state.is_fast_drop;
  const massGf = 90.0;
  const hoverThr = 128.0;

  if (isEstop || (!isAirborne && !isFastFly && rawThr < 15)) {
    return { pct: 0.0, thrustGf: 0.0, thrustN: 0.0, twr: 0.0, status: 'IDLE' };
  }

  const baseThrustGf = massGf * Math.pow(Math.max(0.01, rawThr / hoverThr), 1.25);
  const rollDeg = Math.abs(masterDrone.roll || 0);
  const pitchDeg = Math.abs(masterDrone.pitch || 0);
  const cosTilt = Math.max(0.35, Math.cos((rollDeg * Math.PI) / 180.0) * Math.cos((pitchDeg * Math.PI) / 180.0));
  const totalThrustGf = isAirborne ? (baseThrustGf / cosTilt) : baseThrustGf;
  const thrustN = (totalThrustGf * 9.80665) / 1000.0;
  const twr = totalThrustGf / massGf;
  const pct = Math.min(100.0, Math.max(0.0, (totalThrustGf / 185.0) * 100.0));

  let status = 'HOVER';
  if (!isAirborne && rawThr < 135) status = 'SPOOL';
  else if (twr > 1.6) status = 'MAX POWER';
  else if (twr > 1.1) status = 'ASCENT';
  else if (twr < 0.9) status = 'DESCENT';

  return { pct, thrustGf: totalThrustGf, thrustN, twr, status };
}

// Case A: Disarmed / Idle on ground
const idleThrust = calculateAppliedThrust({ throttle: 0, isAirborne: false }, { roll: 0, pitch: 0 });
assert.strictEqual(idleThrust.thrustGf, 0.0);
assert.strictEqual(idleThrust.twr, 0.0);
assert.strictEqual(idleThrust.status, 'IDLE');

// Case B: Hover equilibrium at throttle 128 (level orientation)
const hoverThrust = calculateAppliedThrust({ throttle: 128, isAirborne: true }, { roll: 0, pitch: 0 });
assert.strictEqual(Math.round(hoverThrust.thrustGf), 90, 'Hover thrust must equal drone weight (90 gf)');
assert.strictEqual(hoverThrust.twr.toFixed(2), '1.00', 'Hover TWR must be 1.00x');
assert.strictEqual(hoverThrust.thrustN.toFixed(2), '0.88', 'Hover thrust must be ~0.88 N');
assert.strictEqual(hoverThrust.status, 'HOVER');

// Case C: Maximum punchout at throttle 255
const maxThrust = calculateAppliedThrust({ throttle: 255, isAirborne: true }, { roll: 0, pitch: 0 });
assert(maxThrust.thrustGf > 180, 'Full throttle must produce over 180 gf');
assert(maxThrust.twr > 2.0, 'Full throttle TWR must exceed 2.0x');
assert.strictEqual(maxThrust.status, 'MAX POWER');

// Case D: Emergency Stop must immediately cut thrust to 0
const estopThrust = calculateAppliedThrust({ throttle: 200, isAirborne: true, is_emergency_stop: true }, { roll: 0, pitch: 0 });
assert.strictEqual(estopThrust.thrustGf, 0.0);
assert.strictEqual(estopThrust.twr, 0.0);

console.log('✅ All Swarm Telemetry, Binary JPEG parser, Kinematics, Command, and Applied Thrust assertions passed successfully!');

