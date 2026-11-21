const { execFileSync } = require('node:child_process');
function picture(color) {
  return execFileSync('python', [
    '-c',
    'from PIL import Image;import sys;Image.new("RGB",(320,176),sys.argv[1]).save(sys.stdout.buffer,"JPEG")',
    color,
  ]);
}
function packet(kind, id, body, opts = {}) {
  const data = Buffer.isBuffer(body) ? body : Buffer.from(JSON.stringify(body));
  const b = Buffer.alloc(16);
  b.write('SWMP');
  b.writeUInt16LE(10 + data.length, 4);
  b.set([kind, id, opts.lens || 0, opts.token || 0], 6);
  b.writeUInt16LE(opts.seq || 1, 10);
  b.writeUInt16LE(opts.offset || 0, 12);
  b.writeUInt16LE(opts.total || data.length, 14);
  return Buffer.concat([b, data]);
}
const hello = (channel) => packet(0, 0, { hub: '02:00:00:00:01:01', channel });
function sample(id, values = {}) {
  return packet(1, id, {
    channel: 1,
    ms: 15000,
    wifi: true,
    ip: '192.168.1.1',
    rssi: -56,
    camera: 1,
    drops: 0,
    feedback: [90, 1, 2, 0, 0, 0, 1],
    imu: {
      model: id === 1 ? 6500 : 9250,
      address: 104,
      cal: true,
      accel: [0, 0, 1],
      gyro: [id, -3.3, 0],
      bias: [0.1, 0.2, 0.3],
      temp: 25.5,
      angles: [2, 3, 4],
      mag: [1, 2, 3],
    },
    ...values,
  });
}
function frame(id, lens, token, jpg, kind = 2) {
  const parts = [];
  for (let offset = 0; offset < jpg.length; offset += 700)
    parts.push(
      packet(kind, id, jpg.subarray(offset, offset + 700), { offset, lens, token, total: jpg.length }),
    );
  return parts;
}
module.exports = { packet, hello, sample, frame, picture };
