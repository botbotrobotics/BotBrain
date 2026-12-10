/**
 * Helpers for normalizing binary payloads that arrive through rosbridge.
 * Depending on transport, a `uint8[]` message field shows up as a Uint8Array
 * (CBOR), ArrayBuffer, plain number[], or base64 string (JSON).
 */

export type RosBinaryField = Uint8Array | ArrayBuffer | number[] | string;

export function toUint8(data: RosBinaryField): Uint8Array {
  if (data instanceof Uint8Array) return data;
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  if (Array.isArray(data)) return Uint8Array.from(data);
  if (typeof data === 'string') {
    const bin = atob(data);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return new Uint8Array(0);
}

/**
 * Prepare a binary field for postMessage transfer to a worker.
 *
 * CBOR-decoded byte strings (roslib 2.x bundles cbor2) are Uint8Array *views*
 * into the whole websocket frame buffer: their byteOffset is arbitrary (so a
 * Float32Array view over them may be misaligned) and the underlying buffer is
 * shared with the rest of the decoded message, including TopicManager's cached
 * lastMessage — transferring it would detach that cache. Slicing produces a
 * tight, offset-0, transfer-safe copy (~tens of µs for a lidar frame).
 *
 * Base64 strings pass through untouched — decode them in the worker to keep
 * the main thread free.
 */
export function toTransferableBytes(data: RosBinaryField): Uint8Array | string {
  if (typeof data === 'string') return data;
  const u8 = toUint8(data);
  return u8.byteOffset === 0 && u8.byteLength === u8.buffer.byteLength
    ? u8
    : u8.slice();
}
