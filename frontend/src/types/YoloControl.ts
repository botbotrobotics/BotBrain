/**
 * Types for the robot's YOLO node runtime control and detection stream.
 *
 * Control service: /yolo/set_filter (bot_custom_interfaces/srv/SetYoloFilter)
 * Detections topic: /yolo/detections (std_msgs/msg/String carrying JSON)
 * Annotated stream: /yolo/image_compressed (sensor_msgs/CompressedImage)
 */

export enum YoloFilterCommand {
  /** Set minimum confidence 0.0–1.0 (applies to detection and upload). Uses `conf`. */
  SET_CONFIDENCE = 1,
  /** Set the upload class filter (model always detects everything). Uses `classes`. */
  SET_CLASS_FILTER = 2,
  /** Enable/disable inference (off stops publishing stream + detections). Uses `value`. */
  SET_INFERENCE = 3,
  /** Enable/disable BoT-SORT tracking (~3 Hz with stable IDs on, ~10 Hz off). Uses `value`. */
  SET_TRACKING = 4,
  /** Enable/disable the Supabase uploader. With tracking off, the robot takes a
   *  single snapshot and auto-disables itself. Uses `value`. */
  SET_UPLOAD = 5,
}

/** Request for bot_custom_interfaces/srv/SetYoloFilter — always send all fields. */
export interface SetYoloFilterRequest {
  command: number;
  /** Only read by SET_CONFIDENCE. */
  conf: number;
  /** Only read by SET_CLASS_FILTER. COCO class names (exact English names,
   *  case-insensitive) or numeric ids as strings. Empty = all classes. */
  classes: string[];
  /** Only read by SET_INFERENCE / SET_TRACKING / SET_UPLOAD. */
  value: boolean;
}

export interface SetYoloFilterResponse {
  /** false = model not configured or invalid command. */
  success: boolean;
  /** e.g. "tracking enabled" */
  message: string;
}

/** Local mirror of the YOLO node's runtime state. There is no state-query
 *  service — the front seeds this with the node's boot defaults and updates
 *  it only from confirmed service responses. */
export interface YoloRuntimeState {
  inferenceOn: boolean;
  trackingOn: boolean;
  uploadOn: boolean;
  minConfidence: number;
  classFilter: string[];
}

/** The YOLO node's state right after boot. */
export const YOLO_BOOT_DEFAULTS: YoloRuntimeState = {
  inferenceOn: true,
  trackingOn: false,
  uploadOn: false,
  minConfidence: 0.5,
  classFilter: [],
};

/** Raw /yolo/detections JSON payload — numeric fields arrive as strings,
 *  track_id is a number when tracking is on and null otherwise. */
export interface YoloDetectedObjectRaw {
  object_id: string;
  object: string;
  confidence: string;
  track_id: number | null;
}

export interface YoloDetectionsMessageRaw {
  detections_num: string;
  detected_objects: YoloDetectedObjectRaw[];
}

/** Parsed, UI-friendly detection. */
export interface YoloDetection {
  objectId: number;
  className: string;
  confidence: number;
  trackId: number | null;
}
