const fs = require('node:fs');
const { randomBytes } = require('node:crypto');
const assert = require('node:assert/strict');

function validate({ hubs, drones }) {
  const used = new Set();
  for (const b of [...hubs, ...drones]) {
    assert.match(b.mac, /^([0-9a-f]{2}:){5}[0-9a-f]{2}$/i);
    const mac = b.mac.toUpperCase();
    assert(!used.has(mac) && !(parseInt(mac, 16) & 1), 'Need a unique station MAC per board');
    used.add(mac);
    assert(Number.isInteger(b.channel) && b.channel >= 1 && b.channel <= 13, 'Invalid channel');
  }
  assert.equal(new Set(hubs.map((b) => b.channel)).size, hubs.length, 'Use one hub per channel');
  assert.equal(new Set(drones.map((b) => b.id)).size, drones.length, 'Duplicate drone ID');
  assert.equal(new Set(drones.map((b) => b.ssid)).size, drones.length, 'Use distinct drone hotspots');
  for (const d of drones) {
    assert(Number.isInteger(d.id) && d.id >= 1 && d.id <= 255, 'Drone IDs must be 1–255');
    assert(
      hubs.some((h) => h.channel === d.channel),
      'Missing hub on drone channel',
    );
    assert(
      typeof d.ssid === 'string' &&
        d.ssid.length &&
        Buffer.byteLength(d.ssid) <= 32 &&
        d.ssid !== 'REPLACE_ME',
      'Set drone SSID',
    );
    assert(typeof (d.password ?? '') === 'string', 'Invalid password');
    assert(
      [
        [32, 33],
        [21, 22],
      ].some(([a, b]) => a === (d.sda ?? 32) && b === (d.scl ?? 33)),
      'Use SDA/SCL 32/33 or 21/22',
    );
  }
  for (const h of hubs) {
    const n = drones.filter((d) => d.channel === h.channel).length;
    assert(n >= 1 && n <= 7, 'Configure 1–7 encrypted peers per hub');
  }
}

function generate(config, target, keys) {
  validate(config);
  const { hubs, drones } = config;
  const hub = hubs.find((h) => target === 'hub-' + h.channel);
  const board = hub || drones.find((d) => target === String(d.id));
  assert(board, 'Choose a hub by channel (hub-1) or a drone by ID (1)');
  const peers = hub
    ? drones.filter((d) => d.channel === hub.channel)
    : hubs.filter((h) => h.channel === board.channel);
  const bytes = (hex) =>
    '{' +
    hex
      .replaceAll(':', '')
      .match(/../g)
      .map((x) => '0x' + x)
      .join(',') +
    '}';
  function key(name) {
    keys[name] ??= randomBytes(16).toString('hex');
    assert.match(keys[name], /^[a-f0-9]{32}$/);
    return bytes(keys[name]);
  }
  return [
    '// Generated locally for ' + target + '. Contains private keys.',
    '#define CONFIGURED_BOARD 1',
    'constexpr uint8_t ID = ' + (hub ? 0 : board.id) + ', CHANNEL = ' + board.channel + ';',
    'constexpr uint8_t OWN[6] = ' + bytes(board.mac) + ';',
    'constexpr uint8_t MPU_SDA = ' + (board.sda ?? 32) + ', MPU_SCL = ' + (board.scl ?? 33) + ';',
    'constexpr uint8_t PMK[16] = ' + key('pmk') + ';',
    'constexpr char SSID[] = ' + JSON.stringify(board.ssid || '') + ';',
    'constexpr char PASSWORD[] = ' + JSON.stringify(board.password || '') + ';',
    'constexpr Peer peers[] = {',
    ...peers.map(
      (p) => '  {' + (p.id || 0) + ',' + bytes(p.mac) + ',' + key('drone-' + (p.id || board.id)) + '},',
    ),
    '};',
    '',
  ].join('\n');
}

if (require.main === module) {
  if (process.argv[2] === 'identify') {
    fs.writeFileSync('Swamp/Board.h', '// Identify board only\n');
  } else {
    assert(
      fs.existsSync('fleet.local.json'),
      'Copy fleet.example.json to fleet.local.json and enter actual MACs, channels and SSIDs',
    );
    const keys = fs.existsSync('fleet.keys.json') ? JSON.parse(fs.readFileSync('fleet.keys.json')) : {};
    const header = generate(JSON.parse(fs.readFileSync('fleet.local.json')), process.argv[2], keys);
    fs.writeFileSync('fleet.keys.json', JSON.stringify(keys, null, 2), { mode: 0o600 });
    fs.writeFileSync('Swamp/Board.h', header, { mode: 0o600 });
  }
  console.log('Swamp/Board.h ready for', process.argv[2], '— compile Swamp/Swamp.ino for this board.');
}
module.exports = { generate, validate };
