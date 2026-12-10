'use client';

import { useState, useEffect, useCallback, useMemo, useRef } from 'react';
import { Widget } from './Widget';
import { Circle, Camera, Check, X, Download, Plus, Trash2, Search } from 'lucide-react';
import { useRobotConnection } from '@/contexts/RobotConnectionContext';
import useVideoRecorder from '@/hooks/useVideoRecorder';
import useRosTopics from '@/hooks/ros/useRosTopics';
import { getConfig } from '@/utils/config';
import { auditLogger } from '@/utils/audit-logger';

interface RecorderWidgetProps {
  id: string;
  onRemove: (id: string) => void;
  onStartDrag?: (id: string) => void;
  onEndDrag?: (id: string) => void;
  initialPosition?: { x: number; y: number };
  initialSize?: { width: number; height: number };
  props?: {
    selectedStreams?: string[];
  };
}

type StreamCategory = 'camera' | 'rgb' | 'depth' | 'other';
type StreamMessageType = 'sensor_msgs/CompressedImage' | 'sensor_msgs/Image';

interface StreamInfo {
  id: string;
  name: string;
  topic: string;
  messageType: StreamMessageType;
  category: StreamCategory;
}

const PRESET_STREAMS: StreamInfo[] = [
  { id: 'front-hd-raw', name: 'Front HD (RealSense raw)', topic: '/front_camera/color/image_raw', messageType: 'sensor_msgs/Image', category: 'camera' },
  { id: 'back-hd-raw', name: 'Back HD (RealSense raw)', topic: '/back_camera/color/image_raw', messageType: 'sensor_msgs/Image', category: 'camera' },
  { id: 'yolo-hd', name: 'YOLO HD (compressed)', topic: '/yolo/image_hd', messageType: 'sensor_msgs/CompressedImage', category: 'camera' },
  { id: 'yolo-compressed', name: 'YOLO Detection', topic: '/yolo/image_compressed', messageType: 'sensor_msgs/CompressedImage', category: 'camera' },
  { id: 'compressed-front', name: 'Front (compressed)', topic: '/compressed_camera', messageType: 'sensor_msgs/CompressedImage', category: 'camera' },
  { id: 'compressed-back', name: 'Back (compressed)', topic: '/compressed_back_camera', messageType: 'sensor_msgs/CompressedImage', category: 'camera' },
  { id: 'main-camera', name: 'Main Embedded', topic: '/camera_embedded/image_raw/compressed', messageType: 'sensor_msgs/CompressedImage', category: 'camera' },
];

// Normalize ROS msg type strings ("sensor_msgs/msg/Image" vs "sensor_msgs/Image")
function normalizeMsgType(t: string): string {
  return t.replace('/msg/', '/');
}

function isImageTopicType(t: string): StreamMessageType | null {
  const n = normalizeMsgType(t);
  if (n === 'sensor_msgs/CompressedImage') return 'sensor_msgs/CompressedImage';
  if (n === 'sensor_msgs/Image') return 'sensor_msgs/Image';
  return null;
}

function categorize(topic: string): StreamCategory {
  const l = topic.toLowerCase();
  if (l.includes('depth')) return 'depth';
  if (l.includes('rgb')) return 'rgb';
  if (l.includes('camera') || l.includes('image') || l.includes('yolo')) return 'camera';
  return 'other';
}

// ---------- image decoding helpers ----------

function coerceData(data: unknown): Uint8Array | null {
  if (!data) return null;
  if (data instanceof Uint8Array) return data;
  if (Array.isArray(data)) return new Uint8Array(data);
  if (typeof data === 'string') {
    try {
      const bin = atob(data);
      const out = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
      return out;
    } catch {
      return null;
    }
  }
  return null;
}

// Persistent pipeline per canvas for compressed JPEG decoding.
function makeCompressedRenderer(canvas: HTMLCanvasElement) {
  const ctx = canvas.getContext('2d');
  let lastUrl: string | null = null;
  const img = new Image();
  img.onload = () => {
    if (!ctx) return;
    if (canvas.width !== img.naturalWidth) canvas.width = img.naturalWidth;
    if (canvas.height !== img.naturalHeight) canvas.height = img.naturalHeight;
    ctx.drawImage(img, 0, 0);
  };
  return (msg: { format?: string; data: unknown }) => {
    const bytes = coerceData(msg.data);
    if (!bytes) return;
    const format = (msg.format || 'jpeg').split(';')[0].trim() || 'jpeg';
    try {
      // Copy into a standalone ArrayBuffer to satisfy Blob's BlobPart type (avoids SharedArrayBuffer ambiguity).
      const buf = new ArrayBuffer(bytes.byteLength);
      new Uint8Array(buf).set(bytes);
      const blob = new Blob([buf], { type: `image/${format}` });
      const url = URL.createObjectURL(blob);
      if (lastUrl) URL.revokeObjectURL(lastUrl);
      lastUrl = url;
      img.src = url;
    } catch {
      // ignore
    }
  };
}

// Draw raw sensor_msgs/Image. Supports rgb8, bgr8, rgba8, bgra8, mono8, mono16.
function makeRawRenderer(canvas: HTMLCanvasElement) {
  const ctx = canvas.getContext('2d');
  return (msg: { width: number; height: number; encoding: string; step?: number; data: unknown }) => {
    if (!ctx) return;
    const { width, height, encoding } = msg;
    if (!width || !height) return;
    const bytes = coerceData(msg.data);
    if (!bytes) return;
    const enc = (encoding || '').toLowerCase();
    if (canvas.width !== width) canvas.width = width;
    if (canvas.height !== height) canvas.height = height;

    const rgba = new Uint8ClampedArray(width * height * 4);
    const px = width * height;

    switch (enc) {
      case 'rgb8': {
        for (let i = 0, j = 0; i < px; i++, j += 3) {
          rgba[i * 4] = bytes[j];
          rgba[i * 4 + 1] = bytes[j + 1];
          rgba[i * 4 + 2] = bytes[j + 2];
          rgba[i * 4 + 3] = 255;
        }
        break;
      }
      case 'bgr8': {
        for (let i = 0, j = 0; i < px; i++, j += 3) {
          rgba[i * 4] = bytes[j + 2];
          rgba[i * 4 + 1] = bytes[j + 1];
          rgba[i * 4 + 2] = bytes[j];
          rgba[i * 4 + 3] = 255;
        }
        break;
      }
      case 'rgba8': {
        rgba.set(bytes.subarray(0, px * 4));
        break;
      }
      case 'bgra8': {
        for (let i = 0, j = 0; i < px; i++, j += 4) {
          rgba[i * 4] = bytes[j + 2];
          rgba[i * 4 + 1] = bytes[j + 1];
          rgba[i * 4 + 2] = bytes[j];
          rgba[i * 4 + 3] = bytes[j + 3];
        }
        break;
      }
      case 'mono8': {
        for (let i = 0; i < px; i++) {
          const v = bytes[i];
          rgba[i * 4] = v;
          rgba[i * 4 + 1] = v;
          rgba[i * 4 + 2] = v;
          rgba[i * 4 + 3] = 255;
        }
        break;
      }
      case 'mono16':
      case '16uc1': {
        // Normalize 16-bit to 8-bit for visualization. Little-endian assumed.
        let max = 1;
        for (let i = 0; i < px; i++) {
          const v = bytes[i * 2] | (bytes[i * 2 + 1] << 8);
          if (v > max) max = v;
        }
        for (let i = 0; i < px; i++) {
          const v = bytes[i * 2] | (bytes[i * 2 + 1] << 8);
          const s = Math.round((v / max) * 255);
          rgba[i * 4] = s;
          rgba[i * 4 + 1] = s;
          rgba[i * 4 + 2] = s;
          rgba[i * 4 + 3] = 255;
        }
        break;
      }
      default: {
        // Fallback: treat as grayscale if size matches px.
        if (bytes.length >= px) {
          for (let i = 0; i < px; i++) {
            const v = bytes[i];
            rgba[i * 4] = v;
            rgba[i * 4 + 1] = v;
            rgba[i * 4 + 2] = v;
            rgba[i * 4 + 3] = 255;
          }
        }
      }
    }
    const imgData = new ImageData(rgba, width, height);
    ctx.putImageData(imgData, 0, 0);
  };
}

// ---------- per-stream subscription canvas ----------

interface StreamCanvasProps {
  stream: StreamInfo;
  onStatus?: (status: 'waiting' | 'streaming' | 'error') => void;
}

function StreamCanvas({ stream, onStatus }: StreamCanvasProps) {
  const { topicManager, connection } = useRobotConnection();
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const rendererRef = useRef<((msg: any) => void) | null>(null);
  const lastFrameRef = useRef<number>(0);

  useEffect(() => {
    if (!connection.online || !topicManager || !canvasRef.current) return;
    const canvas = canvasRef.current;

    rendererRef.current = stream.messageType === 'sensor_msgs/CompressedImage'
      ? makeCompressedRenderer(canvas)
      : makeRawRenderer(canvas);

    onStatus?.('waiting');

    const unsub = topicManager.subscribe<any>(
      'camera',
      (msg) => {
        try {
          rendererRef.current?.(msg);
          lastFrameRef.current = Date.now();
          onStatus?.('streaming');
        } catch (e) {
          console.warn(`[RecorderWidget] decode error for ${stream.topic}`, e);
          onStatus?.('error');
        }
      },
      {
        customTopic: stream.topic,
        customMessageType: stream.messageType,
        highFrequency: true,
      }
    );
    return () => {
      try { unsub(); } catch { /* noop */ }
    };
  }, [connection.online, topicManager, stream.topic, stream.messageType, onStatus]);

  return (
    <canvas
      ref={canvasRef}
      id={`camera-canvas-${stream.id}`}
      className="w-full h-full object-contain rounded bg-black"
    />
  );
}

// ---------- main widget ----------

export function RecorderWidget({
  id,
  onRemove,
  onStartDrag,
  onEndDrag,
  initialPosition,
  initialSize = { width: 360, height: 480 },
  props,
}: RecorderWidgetProps) {
  const [customStreams, setCustomStreams] = useState<StreamInfo[]>([]);
  const [selectedStreams, setSelectedStreams] = useState<string[]>(
    props?.selectedStreams || ['front-hd-raw']
  );
  const [showSettings, setShowSettings] = useState(false);
  const [isProcessing, setIsProcessing] = useState(false);
  const [videoFormat, setVideoFormat] = useState<'mp4' | 'webm'>('mp4');
  const [search, setSearch] = useState('');
  const [pickerOpen, setPickerOpen] = useState(false);
  const [streamStatus, setStreamStatus] = useState<Record<string, 'waiting' | 'streaming' | 'error'>>({});

  const { connection } = useRobotConnection();
  const { isRecording, startRecording, downloadRecording, error } = useVideoRecorder();
  const { topics: discoveredTopics, loading: topicsLoading, refresh: refreshTopics } = useRosTopics();

  const allStreams: StreamInfo[] = useMemo(
    () => [...PRESET_STREAMS, ...customStreams],
    [customStreams]
  );

  // Filter live-discovered topics to image-like topics not already in preset list.
  const discoveredImageStreams: StreamInfo[] = useMemo(() => {
    const known = new Set(allStreams.map(s => s.topic));
    return discoveredTopics
      .map((t) => {
        const mt = isImageTopicType(t.type);
        if (!mt) return null;
        if (known.has(t.name)) return null;
        return {
          id: `discovered:${t.name}`,
          name: t.name,
          topic: t.name,
          messageType: mt,
          category: categorize(t.name),
        } as StreamInfo;
      })
      .filter((s): s is StreamInfo => s !== null);
  }, [discoveredTopics, allStreams]);

  const pickerStreams = useMemo(() => {
    const combined = [...allStreams, ...discoveredImageStreams];
    const q = search.trim().toLowerCase();
    if (!q) return combined;
    return combined.filter(s =>
      s.name.toLowerCase().includes(q) || s.topic.toLowerCase().includes(q)
    );
  }, [allStreams, discoveredImageStreams, search]);

  useEffect(() => {
    setVideoFormat(getConfig('videoFormat'));
  }, []);

  useEffect(() => {
    if (error) console.error('Recording error:', error);
  }, [error]);

  const getStreamById = useCallback(
    (sid: string): StreamInfo | undefined => {
      const fromAll = allStreams.find(s => s.id === sid);
      if (fromAll) return fromAll;
      return discoveredImageStreams.find(s => s.id === sid);
    },
    [allStreams, discoveredImageStreams]
  );

  const getCanvasForStream = useCallback((streamId: string): HTMLCanvasElement | null => {
    const el = document.getElementById(`camera-canvas-${streamId}`);
    return el instanceof HTMLCanvasElement ? el : null;
  }, []);

  const isAnyRecording = useMemo(
    () => selectedStreams.some(s => isRecording(s)),
    [selectedStreams, isRecording]
  );

  const activeRecordingCount = useMemo(
    () => selectedStreams.filter(s => isRecording(s)).length,
    [selectedStreams, isRecording]
  );

  const toggleStream = useCallback((sid: string) => {
    setSelectedStreams(prev =>
      prev.includes(sid) ? prev.filter(x => x !== sid) : [...prev, sid]
    );
    // If selecting a discovered stream, promote it into customStreams so it survives UI re-renders.
    setCustomStreams(prev => {
      const discovered = discoveredImageStreams.find(s => s.id === sid);
      if (!discovered) return prev;
      if (prev.some(p => p.id === sid) || PRESET_STREAMS.some(p => p.id === sid)) return prev;
      return [...prev, discovered];
    });
  }, [discoveredImageStreams]);

  const removeCustomStream = useCallback((sid: string) => {
    setCustomStreams(prev => prev.filter(s => s.id !== sid));
    setSelectedStreams(prev => prev.filter(x => x !== sid));
  }, []);

  const handleStartRecording = async () => {
    if (isProcessing || !connection.online) return;
    setIsProcessing(true);
    try {
      for (const sid of selectedStreams) {
        const canvas = getCanvasForStream(sid);
        const stream = getStreamById(sid);
        if (canvas && stream) {
          await startRecording(sid, canvas);
          auditLogger.logRecordingStarted(
            stream.category,
            connection.connectedRobot?.id,
            connection.connectedRobot?.name
          );
        } else {
          console.warn(`[RecorderWidget] canvas not ready for ${sid}`);
        }
      }
    } catch (err) {
      console.error('Error starting recordings:', err);
    } finally {
      setIsProcessing(false);
    }
  };

  const handleStopRecording = async () => {
    if (isProcessing) return;
    setIsProcessing(true);
    try {
      for (const sid of selectedStreams) {
        if (isRecording(sid)) {
          const stream = getStreamById(sid);
          await downloadRecording(sid, `botbot-${sid}`);
          if (stream) {
            auditLogger.logRecordingStopped(
              stream.category,
              0,
              connection.connectedRobot?.id,
              connection.connectedRobot?.name
            );
          }
        }
      }
    } catch (err) {
      console.error('Error stopping recordings:', err);
    } finally {
      setIsProcessing(false);
    }
  };

  const handleStatusChange = useCallback((sid: string, status: 'waiting' | 'streaming' | 'error') => {
    setStreamStatus(prev => (prev[sid] === status ? prev : { ...prev, [sid]: status }));
  }, []);

  const selectedStreamObjects = selectedStreams
    .map(sid => getStreamById(sid))
    .filter((s): s is StreamInfo => !!s);

  return (
    <Widget
      id={id}
      title="Recorder"
      onRemove={onRemove}
      onStartDrag={onStartDrag}
      onEndDrag={onEndDrag}
      initialPosition={initialPosition}
      initialSize={initialSize}
      minWidth={320}
      minHeight={420}
      onSettingsClick={() => setShowSettings(!showSettings)}
    >
      <div className="h-full flex flex-col p-2">
        {showSettings ? (
          <div className="flex flex-col gap-3 overflow-y-auto">
            <div>
              <div className="flex items-center justify-between mb-2">
                <h3 className="text-sm font-medium text-gray-700 dark:text-gray-300">
                  Select Streams
                </h3>
                <button
                  onClick={() => { refreshTopics(); setPickerOpen(true); }}
                  className="text-xs flex items-center gap-1 px-2 py-1 rounded bg-gray-100 dark:bg-botbot-darker hover:bg-gray-200 dark:hover:bg-botbot-dark text-gray-700 dark:text-gray-300"
                  title="Browse live topics"
                >
                  <Plus className="w-3 h-3" /> Add stream
                </button>
              </div>

              {pickerOpen && (
                <div className="mb-3 p-2 rounded border border-gray-200 dark:border-gray-700 bg-gray-50 dark:bg-botbot-darker">
                  <div className="flex items-center gap-2 mb-2">
                    <Search className="w-3 h-3 text-gray-500" />
                    <input
                      type="text"
                      value={search}
                      onChange={e => setSearch(e.target.value)}
                      placeholder="Search topic or name..."
                      className="flex-1 text-xs bg-white dark:bg-botbot-dark px-2 py-1 rounded border border-gray-200 dark:border-gray-700 outline-none"
                    />
                    <button
                      onClick={refreshTopics}
                      className="text-xs px-2 py-1 rounded bg-gray-200 dark:bg-botbot-dark hover:bg-gray-300"
                      disabled={topicsLoading}
                      title="Refresh topic list"
                    >
                      {topicsLoading ? '...' : '↻'}
                    </button>
                    <button
                      onClick={() => setPickerOpen(false)}
                      className="text-xs px-2 py-1 rounded bg-gray-200 dark:bg-botbot-dark hover:bg-gray-300"
                      aria-label="Close picker"
                    >
                      <X className="w-3 h-3" />
                    </button>
                  </div>
                  <div className="max-h-48 overflow-y-auto space-y-1">
                    {pickerStreams.length === 0 ? (
                      <p className="text-xs text-gray-500 italic px-1 py-2">
                        {topicsLoading ? 'Loading topics...' : 'No image topics found'}
                      </p>
                    ) : (
                      pickerStreams.map(s => {
                        const active = selectedStreams.includes(s.id);
                        return (
                          <button
                            key={s.id}
                            onClick={() => toggleStream(s.id)}
                            disabled={isAnyRecording}
                            className={`w-full text-left px-2 py-1.5 rounded text-xs flex items-center justify-between gap-2 ${
                              active
                                ? 'bg-primary/10 dark:bg-botbot-accent/20 border border-primary/40 dark:border-botbot-accent/40'
                                : 'hover:bg-gray-100 dark:hover:bg-botbot-dark border border-transparent'
                            } ${isAnyRecording ? 'opacity-50 cursor-not-allowed' : ''}`}
                          >
                            <span className="flex-1 min-w-0">
                              <span className="block font-medium text-gray-800 dark:text-gray-100 truncate">
                                {s.name}
                              </span>
                              <span className="block text-[10px] text-gray-500 dark:text-gray-400 font-mono truncate">
                                {s.topic} · {s.messageType.split('/').pop()}
                              </span>
                            </span>
                            {active && <Check className="w-3 h-3 text-primary dark:text-botbot-accent flex-shrink-0" />}
                          </button>
                        );
                      })
                    )}
                  </div>
                </div>
              )}

              <div className="space-y-1">
                {allStreams.map(stream => {
                  const isCustom = !PRESET_STREAMS.some(p => p.id === stream.id);
                  const active = selectedStreams.includes(stream.id);
                  return (
                    <div
                      key={stream.id}
                      className={`flex items-center gap-2 p-2 rounded border ${
                        active
                          ? 'border-primary/40 dark:border-botbot-accent/40 bg-primary/5 dark:bg-botbot-accent/10'
                          : 'border-transparent hover:bg-gray-50 dark:hover:bg-botbot-darker'
                      }`}
                    >
                      <input
                        type="checkbox"
                        checked={active}
                        onChange={() => toggleStream(stream.id)}
                        disabled={isAnyRecording}
                        className="w-4 h-4 text-primary dark:text-botbot-accent rounded focus:ring-2 focus:ring-primary dark:focus:ring-botbot-accent"
                      />
                      <div className="flex-1 min-w-0">
                        <div className="text-sm text-gray-800 dark:text-gray-100 truncate">
                          {stream.name}
                        </div>
                        <div className="text-[10px] text-gray-500 dark:text-gray-400 font-mono truncate">
                          {stream.topic}
                        </div>
                      </div>
                      {isRecording(stream.id) && (
                        <Circle className="w-3 h-3 text-red-600 fill-current animate-pulse" />
                      )}
                      {isCustom && (
                        <button
                          onClick={() => removeCustomStream(stream.id)}
                          disabled={isAnyRecording}
                          className="p-1 rounded hover:bg-red-100 dark:hover:bg-red-900/30 text-gray-500 hover:text-red-600"
                          title="Remove custom stream"
                        >
                          <Trash2 className="w-3 h-3" />
                        </button>
                      )}
                    </div>
                  );
                })}
              </div>
            </div>

            <div>
              <h3 className="text-sm font-medium text-gray-700 dark:text-gray-300 mb-2">
                File Format
              </h3>
              <div className="bg-gray-100 dark:bg-botbot-darker p-2 rounded">
                <p className="text-xs text-gray-600 dark:text-gray-400">
                  Format: <span className="font-medium">{videoFormat.toUpperCase()}</span>
                </p>
                <p className="text-xs text-gray-500 dark:text-gray-500 mt-1">
                  Change in Settings to update
                </p>
              </div>
            </div>
          </div>
        ) : (
          <div className="flex-1 flex flex-col min-h-0">
            <div className="flex-1 min-h-0 flex flex-col gap-2">
              {!connection.online ? (
                <div className="flex-1 flex flex-col items-center justify-center text-center">
                  <Camera className="w-16 h-16 text-gray-400 mx-auto mb-2" />
                  <p className="text-gray-500 dark:text-gray-400">Robot Offline</p>
                </div>
              ) : selectedStreamObjects.length === 0 ? (
                <div className="flex-1 flex flex-col items-center justify-center text-center">
                  <Camera className="w-16 h-16 text-gray-400 mx-auto mb-2" />
                  <p className="text-gray-600 dark:text-gray-400">No streams selected</p>
                  <button
                    onClick={() => setShowSettings(true)}
                    className="mt-2 text-xs text-primary dark:text-botbot-accent underline"
                  >
                    Open settings to add a stream
                  </button>
                </div>
              ) : (
                <div className={`grid gap-1 flex-1 min-h-0 ${
                  selectedStreamObjects.length === 1 ? 'grid-cols-1' : 'grid-cols-2'
                }`}>
                  {selectedStreamObjects.map(s => (
                    <div key={s.id} className="relative min-h-0 overflow-hidden rounded">
                      <StreamCanvas
                        stream={s}
                        onStatus={(st) => handleStatusChange(s.id, st)}
                      />
                      <div className="absolute top-1 left-1 bg-black/60 text-white text-[10px] px-1.5 py-0.5 rounded flex items-center gap-1">
                        <span
                          className={`w-1.5 h-1.5 rounded-full ${
                            streamStatus[s.id] === 'streaming' ? 'bg-green-400' :
                            streamStatus[s.id] === 'error' ? 'bg-red-400' :
                            'bg-yellow-400 animate-pulse'
                          }`}
                        />
                        <span className="truncate max-w-[160px]">{s.name}</span>
                      </div>
                      {isRecording(s.id) && (
                        <div className="absolute top-1 right-1 bg-red-600/90 text-white text-[10px] px-1.5 py-0.5 rounded flex items-center gap-1">
                          <Circle className="w-2 h-2 fill-current animate-pulse" />
                          REC
                        </div>
                      )}
                    </div>
                  ))}
                </div>
              )}
            </div>

            {error && (
              <div className="mt-2 p-2 bg-red-100 dark:bg-red-900/20 rounded">
                <p className="text-xs text-red-600 dark:text-red-400">{error}</p>
              </div>
            )}

            <div className="mt-2 flex items-center gap-2 text-[11px] text-gray-600 dark:text-gray-400">
              <span>
                {selectedStreamObjects.length} stream{selectedStreamObjects.length !== 1 ? 's' : ''}
              </span>
              {isAnyRecording && (
                <span className="text-red-600 font-medium flex items-center gap-1">
                  <Circle className="w-2 h-2 fill-current animate-pulse" /> {activeRecordingCount} recording
                </span>
              )}
            </div>

            <div className="mt-2 flex gap-2">
              <button
                onClick={isAnyRecording ? handleStopRecording : handleStartRecording}
                disabled={isProcessing || !connection.online || selectedStreams.length === 0}
                className={`flex-1 flex items-center justify-center gap-2 px-4 py-2 rounded-lg font-medium transition-all duration-200 ${
                  isProcessing
                    ? 'bg-yellow-500 text-white cursor-wait'
                    : isAnyRecording
                    ? 'bg-red-600 hover:bg-red-700 text-white'
                    : 'bg-primary hover:opacity-90 text-white dark:bg-botbot-accent'
                } ${
                  (!connection.online || selectedStreams.length === 0) && !isProcessing
                    ? 'opacity-50 cursor-not-allowed'
                    : ''
                }`}
              >
                {isProcessing ? (
                  <>
                    <div className="w-4 h-4 border-2 border-white border-t-transparent rounded-full animate-spin" />
                    <span>Processing...</span>
                  </>
                ) : isAnyRecording ? (
                  <>
                    <Download className="w-4 h-4" />
                    <span>Stop & Save</span>
                  </>
                ) : (
                  <>
                    <Circle className="w-4 h-4" />
                    <span>Start Recording</span>
                  </>
                )}
              </button>
            </div>
          </div>
        )}
      </div>
    </Widget>
  );
}
