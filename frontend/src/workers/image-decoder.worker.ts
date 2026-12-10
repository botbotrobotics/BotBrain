/**
 * Web Worker for decoding camera image data off the main thread.
 * Handles base64 string → ImageBitmap conversion using transferable objects.
 */
export {};

interface DecodeRequest {
  id: number;
  data: string | ArrayBuffer | Uint8Array | number[];
  robotId: string;
}

interface DecodeResponse {
  id: number;
  bitmap?: ImageBitmap;
  error?: string;
  robotId: string;
}

// Track latest request per robot to drop stale frames
const latestRequestId = new Map<string, number>();

self.onmessage = async (e: MessageEvent<DecodeRequest>) => {
  const { id, data, robotId } = e.data;

  // Track latest request - drop stale frames
  latestRequestId.set(robotId, id);

  try {
    let blob: Blob;

    if (typeof data === 'string') {
      // Base64 string → Blob
      const dataUrl = data.startsWith('data:')
        ? data
        : `data:image/jpeg;base64,${data}`;
      const response = await fetch(dataUrl);
      blob = await response.blob();
    } else if (data instanceof Uint8Array) {
      blob = new Blob([data as BlobPart], { type: 'image/jpeg' });
    } else if (data instanceof ArrayBuffer) {
      blob = new Blob([data], { type: 'image/jpeg' });
    } else if (Array.isArray(data)) {
      // Plain number[] — typically from CBOR decoder
      blob = new Blob([new Uint8Array(data) as BlobPart], { type: 'image/jpeg' });
    } else {
      throw new Error('Unsupported image data format');
    }

    // Check if this request is still the latest for this robot
    if (latestRequestId.get(robotId) !== id) {
      return; // Stale frame, skip
    }

    const bitmap = await createImageBitmap(blob);

    // Check again after async decode
    if (latestRequestId.get(robotId) !== id) {
      bitmap.close();
      return;
    }

    const response: DecodeResponse = { id, bitmap, robotId };
    (self as unknown as Worker).postMessage(response, [bitmap]);
  } catch (error) {
    const response: DecodeResponse = {
      id,
      error: error instanceof Error ? error.message : 'Decode failed',
      robotId,
    };
    (self as unknown as Worker).postMessage(response);
  }
};
