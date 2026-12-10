import { useState, useRef, useCallback, useEffect } from 'react';
import { v4 as uuidv4 } from 'uuid';
import { callER, parseJsonish } from '@/lib/agent/tools/vision/gemini-er-call';
import {
  spatialMemoryService,
  type SpatialMemoryObject,
  type MemorySummary,
} from '@/services/spatial-memory';
import type { AgentToolContext } from '@/lib/agent/tools/shared/context';

const CAPTURE_INTERVAL_MS = 1300;   // poll ~0.77x/s
const MIN_DISTANCE_M = 0.3;
const MIN_ROTATION_DEG = 20;
const MIN_INTERVAL_MS = 1000;        // minimum 1s between captures
const MAX_CONCURRENT = 3;            // max in-flight analyses (decoupled from polling)
const CELL_SIZE = 0.75;

const ANALYSIS_PROMPT = `You are a spatial memory system for a robot. Analyze this camera image EXHAUSTIVELY. List EVERY visible object, person, robot, furniture, device, sign, decoration, and structural element. Do NOT skip anything — even small or partially visible items matter for future recall.

Respond ONLY with valid JSON (no markdown fences):
{
  "description": "<3-4 sentence DETAILED scene description. Mention ALL major objects, their colors, approximate distances from camera, spatial arrangement (left/center/right, near/far), floor/wall/ceiling materials, and any text/signs visible.>",
  "objects": [
    {
      "name": "<specific name: 'humanoid robot', 'red office chair', 'wooden desk', 'fire extinguisher', NOT generic 'object'>",
      "color": "<primary color>",
      "position": "far-left|left|center-left|center|center-right|right|far-right",
      "size": "small|medium|large",
      "material": "<wood|metal|plastic|fabric|glass|concrete|etc>",
      "estimated_distance_m": 0.0,
      "box_2d": [ymin, xmin, ymax, xmax],
      "relations": ["near X", "next to Y", "on top of Z", "against wall", "in corner", "under table"]
    }
  ],
  "tags": ["<include object names, colors, room type, distinctive features, brand names if visible>"],
  "zone_guess": "kitchen|hallway|office|living_room|bedroom|bathroom|garage|outdoor|lobby|corridor|workshop|lab|warehouse|meeting_room|reception|null",
  "lighting": "bright|dim|dark|natural|artificial|mixed",
  "spatial_layout": "open|narrow|cluttered|sparse|long_corridor|L_shaped"
}

CRITICAL RULES:
1. List at minimum 5 objects. Include floors, walls, doors, windows, ceiling fixtures.
2. Every robot, person, screen, cable, box, plant, sign, and piece of furniture must be listed.
3. Be SPECIFIC — "Unitree Go2 quadruped robot" not "robot", "blue ergonomic office chair" not "chair".
4. estimated_distance_m is IMPORTANT — estimate how far each object is from the camera in meters.
5. box_2d is MANDATORY for every object — tight bounding rectangle in [ymin, xmin, ymax, xmax] normalized to 0-1000. Never omit.
6. relations MUST reference UNIQUE nearby landmarks that help distinguish THIS location from similar ones. Examples: "next to whiteboard with red dry-erase markers", "under the monitor showing terminal", "near the door with Room 201 sign", "beside the plant with yellow pot". The more unique and specific, the better.
7. tags MUST include distinctive features: visible text, brand names, unique colors, unusual items. These help differentiate similar-looking spaces (e.g., two similar offices).`;

interface AnalysisResult {
  description: string;
  objects: SpatialMemoryObject[];
  tags: string[];
  zone_guess: string | null;
  lighting?: string;
  spatial_layout?: string;
}

interface UseVisionMemoryParams {
  getFrontCameraFrame: () => {
    base64: string;
    mimeType: string;
    width: number;
    height: number;
  } | null;
  getCurrentPose: () => { x: number; y: number; theta: number } | null;
  geminiApiKey: string;
  openaiApiKey: string;
  robotId: string;
}

export interface VisionMemoryState {
  isCapturing: boolean;
  isMemoryContextEnabled: boolean;
  captureCount: number;
  toggleCapture: () => void;
  toggleMemoryContext: () => void;
  manualCapture: () => Promise<void>;
  getMemorySummaryForState: () => Promise<MemorySummary | null>;
}

export default function useVisionMemory(params: UseVisionMemoryParams): VisionMemoryState {
  const { getFrontCameraFrame, getCurrentPose, geminiApiKey, openaiApiKey, robotId } = params;

  const [isCapturing, setIsCapturing] = useState(false);
  const [isMemoryContextEnabled, setIsMemoryContextEnabled] = useState(false);
  const [captureCount, setCaptureCount] = useState(0);

  // uuidv4, not crypto.randomUUID: the latter only exists in a secure context, so
  // it is undefined whenever the dashboard is opened over plain HTTP on the robot's
  // LAN address -- which threw here during render and crashed the whole cockpit.
  const sessionIdRef = useRef(uuidv4());
  const lastCapturePoseRef = useRef<{ x: number; y: number; theta: number } | null>(null);
  const lastCaptureTimeRef = useRef(0);
  const inflightCountRef = useRef(0);
  const captureIntervalRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const memorySummaryCache = useRef<{ data: MemorySummary | null; ts: number }>({
    data: null,
    ts: 0,
  });

  // Keep params in refs for stable callback access
  const paramsRef = useRef(params);
  paramsRef.current = params;

  // Build a minimal AgentToolContext for callER (it only needs geminiApiKey)
  const getMinimalContext = useCallback(
    (): AgentToolContext =>
      ({
        geminiApiKey: paramsRef.current.geminiApiKey,
        getFrontCameraFrame: paramsRef.current.getFrontCameraFrame,
      }) as unknown as AgentToolContext,
    []
  );

  const shouldCapture = useCallback(() => {
    const now = Date.now();
    if (now - lastCaptureTimeRef.current < MIN_INTERVAL_MS) return false;

    const pose = paramsRef.current.getCurrentPose();
    if (!pose) return false;

    const last = lastCapturePoseRef.current;
    if (!last) return true; // first capture always goes

    const dist = Math.sqrt(Math.pow(pose.x - last.x, 2) + Math.pow(pose.y - last.y, 2));
    const rotDeg = Math.abs(((pose.theta - last.theta) * 180) / Math.PI);
    return dist >= MIN_DISTANCE_M || rotDeg >= MIN_ROTATION_DEG;
  }, []);

  const captureAndAnalyze = useCallback(
    async (force = false) => {
      if (inflightCountRef.current >= MAX_CONCURRENT) return;
      if (!force && !shouldCapture()) return;

      const frame = paramsRef.current.getFrontCameraFrame();
      if (!frame) return;

      const pose = paramsRef.current.getCurrentPose();
      const { geminiApiKey: gKey, openaiApiKey: oKey, robotId: rId } = paramsRef.current;

      if (!gKey) return; // need Gemini for image analysis

      // Reserve slot and advance markers now so sibling captures queued this tick
      // don't all grab the same pose/time.
      inflightCountRef.current += 1;
      lastCapturePoseRef.current = pose;
      lastCaptureTimeRef.current = Date.now();

      try {
        // 1. Upload image + Gemini analysis in parallel (both take base64 directly)
        const [imagePath, erResult] = await Promise.all([
          spatialMemoryService.uploadImage(
            frame.base64,
            frame.mimeType,
            rId,
            sessionIdRef.current
          ),
          callER(getMinimalContext(), ANALYSIS_PROMPT, frame, {
            thinkingLevel: 'minimal',
          }).catch((err) => {
            console.error('[VisionMemory] Gemini analysis failed:', err);
            return null;
          }),
        ]);

        if (!imagePath) return;
        if (!erResult) return;

        const parsed = parseJsonish<AnalysisResult>(erResult.text);
        if (!parsed || !parsed.description) {
          console.warn('[VisionMemory] Failed to parse analysis:', erResult.text);
          return;
        }
        const analysis = parsed;

        // Validate box_2d on each object; drop malformed entries.
        const rawObjects = analysis.objects || [];
        const objects = rawObjects.filter((o) => {
          const b = (o as { box_2d?: unknown }).box_2d;
          const ok =
            Array.isArray(b) &&
            b.length === 4 &&
            b.every((n) => typeof n === 'number' && n >= 0 && n <= 1000);
          if (!ok) {
            console.warn('[VisionMemory] Dropping object with bad box_2d:', o);
          }
          return ok;
        });

        // 2. Generate embedding
        const embeddingText = spatialMemoryService.buildEmbeddingText(
          analysis.description,
          analysis.tags || [],
          objects,
          analysis.zone_guess
        );
        const embedding = oKey
          ? await spatialMemoryService.generateEmbedding(embeddingText, oKey)
          : null;

        // 3. Compute grid cell
        const gridCell = pose
          ? `${Math.floor(pose.x / CELL_SIZE)},${Math.floor(pose.y / CELL_SIZE)}`
          : null;

        // 4. Save to Supabase
        await spatialMemoryService.saveMemory({
          imagePath,
          description: analysis.description,
          objects,
          pose,
          tags: analysis.tags || [],
          zoneLabel: analysis.zone_guess || null,
          robotId: rId,
          sessionId: sessionIdRef.current,
          metadata: {
            lighting: analysis.lighting,
            spatial_layout: analysis.spatial_layout,
            grid_cell: gridCell,
            width: frame.width,
            height: frame.height,
          },
          embedding,
        });

        setCaptureCount((c) => c + 1);
        memorySummaryCache.current.ts = 0;
      } finally {
        inflightCountRef.current -= 1;
      }
    },
    [shouldCapture, getMinimalContext]
  );

  const startCapture = useCallback(() => {
    if (captureIntervalRef.current) return;
    setIsCapturing(true);
    // Capture immediately on start
    captureAndAnalyze(true);
    captureIntervalRef.current = setInterval(() => {
      captureAndAnalyze();
    }, CAPTURE_INTERVAL_MS);
  }, [captureAndAnalyze]);

  const stopCapture = useCallback(() => {
    if (captureIntervalRef.current) {
      clearInterval(captureIntervalRef.current);
      captureIntervalRef.current = null;
    }
    setIsCapturing(false);
  }, []);

  const toggleCapture = useCallback(() => {
    if (isCapturing) {
      stopCapture();
    } else {
      startCapture();
    }
  }, [isCapturing, startCapture, stopCapture]);

  const toggleMemoryContext = useCallback(() => {
    setIsMemoryContextEnabled((v) => !v);
  }, []);

  const manualCapture = useCallback(async () => {
    await captureAndAnalyze(true);
  }, [captureAndAnalyze]);

  const getMemorySummaryForState = useCallback(async (): Promise<MemorySummary | null> => {
    const now = Date.now();
    // Cache for 30 seconds
    if (now - memorySummaryCache.current.ts < 30000) {
      return memorySummaryCache.current.data;
    }
    const summary = await spatialMemoryService.getMemorySummary();
    memorySummaryCache.current = { data: summary, ts: now };
    return summary;
  }, []);

  // Cleanup on unmount
  useEffect(() => {
    return () => {
      if (captureIntervalRef.current) {
        clearInterval(captureIntervalRef.current);
      }
    };
  }, []);

  return {
    isCapturing,
    isMemoryContextEnabled,
    captureCount,
    toggleCapture,
    toggleMemoryContext,
    manualCapture,
    getMemorySummaryForState,
  };
}
