/**
 * Minimal decoder for 16-bit grayscale PNGs (rtabmap compressed-depth format).
 * Returns raw depth values in millimeters as Uint16Array.
 *
 * Browser canvas decodes 16-bit PNGs to 8-bit RGBA (losing the low byte →
 * only ~23 usable depth levels across a 6m range), which is unusable for
 * visualization. This decoder preserves full 16-bit precision by parsing
 * PNG chunks manually and using the native DecompressionStream API for
 * zlib inflation.
 */

interface Png16Result {
  width: number;
  height: number;
  depthMm: Uint16Array;
}

export async function decodePng16Gray(bytes: Uint8Array): Promise<Png16Result | null> {
  // PNG magic
  if (bytes.length < 8 || bytes[0] !== 0x89 || bytes[1] !== 0x50) return null;

  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let pos = 8;
  let width = 0;
  let height = 0;
  let bitDepth = 0;
  let colorType = 0;
  const idatChunks: Uint8Array[] = [];

  while (pos + 8 <= bytes.byteLength) {
    const len = dv.getUint32(pos);
    const type =
      String.fromCharCode(bytes[pos + 4]) +
      String.fromCharCode(bytes[pos + 5]) +
      String.fromCharCode(bytes[pos + 6]) +
      String.fromCharCode(bytes[pos + 7]);
    const dataStart = pos + 8;
    if (type === 'IHDR') {
      width = dv.getUint32(dataStart);
      height = dv.getUint32(dataStart + 4);
      bitDepth = bytes[dataStart + 8];
      colorType = bytes[dataStart + 9];
    } else if (type === 'IDAT') {
      idatChunks.push(bytes.subarray(dataStart, dataStart + len));
    } else if (type === 'IEND') {
      break;
    }
    pos = dataStart + len + 4; // skip CRC
  }

  // Only support 16-bit grayscale (rtabmap depth format)
  if (bitDepth !== 16 || colorType !== 0 || width === 0 || height === 0) return null;

  // Concatenate IDAT chunks
  const totalLen = idatChunks.reduce((s, c) => s + c.byteLength, 0);
  const compressed = new Uint8Array(totalLen);
  let cOff = 0;
  for (const c of idatChunks) {
    compressed.set(c, cOff);
    cOff += c.byteLength;
  }

  // Inflate via native DecompressionStream (zlib wrapping → 'deflate')
  const ds = new DecompressionStream('deflate');
  const writer = ds.writable.getWriter();
  writer.write(compressed);
  writer.close();
  const inflated = new Uint8Array(
    await new Response(ds.readable).arrayBuffer(),
  );

  // Unfilter PNG scanlines. 16-bit grayscale = 2 bytes per pixel.
  const bpp = 2;
  const stride = width * bpp;
  const unfiltered = new Uint8Array(height * stride);
  let inPos = 0;
  let prevRowOff = -1;

  for (let y = 0; y < height; y++) {
    const filter = inflated[inPos++];
    const rowOff = y * stride;
    for (let x = 0; x < stride; x++) {
      const a = x >= bpp ? unfiltered[rowOff + x - bpp] : 0;
      const b = prevRowOff >= 0 ? unfiltered[prevRowOff + x] : 0;
      const c = prevRowOff >= 0 && x >= bpp ? unfiltered[prevRowOff + x - bpp] : 0;
      let recon = inflated[inPos++];
      switch (filter) {
        case 0: break; // None
        case 1: recon = (recon + a) & 0xff; break; // Sub
        case 2: recon = (recon + b) & 0xff; break; // Up
        case 3: recon = (recon + Math.floor((a + b) / 2)) & 0xff; break; // Average
        case 4: { // Paeth
          const p = a + b - c;
          const pa = Math.abs(p - a);
          const pb = Math.abs(p - b);
          const pc = Math.abs(p - c);
          const pred = pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
          recon = (recon + pred) & 0xff;
          break;
        }
      }
      unfiltered[rowOff + x] = recon;
    }
    prevRowOff = rowOff;
  }

  // Convert big-endian 16-bit pairs to Uint16Array
  const depthMm = new Uint16Array(width * height);
  for (let i = 0; i < depthMm.length; i++) {
    depthMm[i] = (unfiltered[i * 2] << 8) | unfiltered[i * 2 + 1];
  }

  return { width, height, depthMm };
}
