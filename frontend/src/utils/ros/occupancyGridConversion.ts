import { OccupancyGrid } from '@/interfaces/ros/OccupancyGrid';
import { MapMetaData } from '@/interfaces/ros/MapMetaData';
import { MapMetadata } from '@/utils/ros/mapFileUtils';

// Plain nav_msgs/OccupancyGrid message shape for publishing over rosbridge
// (ROS2 field names: stamp.nanosec, not nsecs).
export interface OccupancyGridMessage {
  header: {
    frame_id: string;
    stamp: { sec: number; nanosec: number };
  };
  info: {
    map_load_time: { sec: number; nanosec: number };
    resolution: number;
    width: number;
    height: number;
    origin: {
      position: { x: number; y: number; z: number };
      orientation: { x: number; y: number; z: number; w: number };
    };
  };
  data: number[];
}

// Grid row 0 is the bottom row of the map; canvas row 0 is the top, so both
// conversions flip the Y axis.
//
// Unknown cells are painted with the editor's own unknown gray (mid-point of
// the thresholds, same formula as getRegionColor in MapEditor) so that a
// load → edit → save round-trip maps every untouched cell back to -1.
export function occupancyGridToImageData(
  grid: OccupancyGrid,
  thresholds: { occupied_thresh: number; free_thresh: number }
): ImageData {
  const { width, height } = grid.info;
  const unknownGray = Math.round(((thresholds.occupied_thresh + thresholds.free_thresh) / 2) * 255);
  const imageData = new ImageData(width, height);
  const pixels = imageData.data;

  for (let row = 0; row < height; row++) {
    const gridRow = height - 1 - row;
    for (let col = 0; col < width; col++) {
      const value = grid.data[gridRow * width + col];
      const gray = value === -1 ? unknownGray : value > 50 ? 0 : 255;
      const idx = (row * width + col) * 4;
      pixels[idx] = gray;
      pixels[idx + 1] = gray;
      pixels[idx + 2] = gray;
      pixels[idx + 3] = 255;
    }
  }

  return imageData;
}

// Classifies pixels with the nav2 convention (occupancy = inverted
// brightness, negate 0): black → 100, white → 0, in-between grays → -1.
export function canvasToOccupancyGrid(
  canvas: HTMLCanvasElement,
  metadata: MapMetadata,
  frameId: string = 'map'
): OccupancyGridMessage {
  const ctx = canvas.getContext('2d', { willReadFrequently: true })!;
  const { width, height } = canvas;
  const pixels = ctx.getImageData(0, 0, width, height).data;
  const data = new Array<number>(width * height);
  const yaw = metadata.origin[2] || 0;

  for (let row = 0; row < height; row++) {
    const gridRow = height - 1 - row;
    for (let col = 0; col < width; col++) {
      // Canvas stays grayscale; the red channel is the gray value.
      const occ = (255 - pixels[(row * width + col) * 4]) / 255;
      data[gridRow * width + col] =
        occ > metadata.occupied_thresh ? 100 : occ < metadata.free_thresh ? 0 : -1;
    }
  }

  return {
    header: {
      frame_id: frameId,
      stamp: { sec: 0, nanosec: 0 },
    },
    info: {
      map_load_time: { sec: 0, nanosec: 0 },
      resolution: metadata.resolution,
      width,
      height,
      origin: {
        position: { x: metadata.origin[0], y: metadata.origin[1], z: 0 },
        orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
      },
    },
    data,
  };
}

export function gridInfoToMapMetadata(info: MapMetaData, existing: MapMetadata): MapMetadata {
  const q = info.origin.orientation;
  const yaw = 2 * Math.atan2(q.z, q.w);

  return {
    ...existing,
    resolution: info.resolution,
    origin: [info.origin.position.x, info.origin.position.y, yaw],
  };
}
