#!/usr/bin/env node
// Batch-decode raw Basis Universal textures to PNG using three.js's
// basis_transcoder WebAssembly module.
// Usage: node decode_basis_batch.js <mesh_dir>
const path = require('path');
const fs = require('fs');
const BASIS = require(path.join(__dirname, '..', '.tools', 'node', 'basis', 'basis_transcoder.js'));
const { PNG } = require(path.join(__dirname, '..', '.tools', 'node', 'node_modules', 'pngjs'));

const meshDir = process.argv[2];
if (!meshDir) { console.error('usage: decode_basis_batch.js <mesh_dir>'); process.exit(2); }
const manifest = JSON.parse(fs.readFileSync(path.join(meshDir, 'basis_manifest.json'), 'utf8'));

BASIS({
  locateFile: (f) => path.join(__dirname, '..', '.tools', 'node', 'basis', f),
}).then((m) => {
  m.initializeBasis();
  let ok = 0, fail = 0;
  const RGBA32 = 13;
  for (const item of manifest) {
    try {
      const data = new Uint8Array(fs.readFileSync(path.join(meshDir, item.basis)));
      const f = new m.BasisFile(data);
      if (!f.startTranscoding()) throw new Error('startTranscoding failed');
      const w = f.getImageWidth(0, 0), h = f.getImageHeight(0, 0);
      const size = f.getImageTranscodedSizeInBytes(0, 0, RGBA32);
      const dst = new Uint8Array(size);
      const res = f.transcodeImage(dst, 0, 0, RGBA32, 0, 0);
      f.close();
      if (!res) throw new Error('transcodeImage failed');
      const png = new PNG({ width: w, height: h });
      // Basis KTX rows decode bottom-up relative to glTF UV space; flip
      // vertically so the PNG matches the glTF texture orientation.
      const src = Buffer.from(dst.buffer, dst.byteOffset, w * h * 4);
      const flipped = Buffer.alloc(w * h * 4);
      for (let y = 0; y < h; y++) src.copy(flipped, (h - 1 - y) * w * 4, y * w * 4, (y + 1) * w * 4);
      png.data = flipped;
      fs.writeFileSync(path.join(meshDir, item.png), PNG.sync.write(png));
      ok++;
    } catch (e) {
      fail++;
      console.error(`FAIL ${item.basis}: ${e.message}`);
    }
  }
  console.log(JSON.stringify({ decoded: ok, failed: fail }));
  process.exit(fail === 0 ? 0 : 1);
}).catch((e) => { console.error('transcoder init failed', e); process.exit(1); });
