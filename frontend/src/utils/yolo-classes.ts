/**
 * The 80 COCO classes the YOLO node detects, organized by category for the
 * settings UI. Names must be the exact English COCO names (compound names
 * keep their space, e.g. "traffic light") — the robot's upload class filter
 * matches on these, and an invalid name silently never matches, so the UI
 * only ever sends values from this list.
 */
export const YOLO_CLASSES: Record<string, { id: number; name: string }[]> = {
  'People': [
    { id: 0, name: 'person' },
  ],
  'Vehicles': [
    { id: 1, name: 'bicycle' },
    { id: 2, name: 'car' },
    { id: 3, name: 'motorcycle' },
    { id: 4, name: 'airplane' },
    { id: 5, name: 'bus' },
    { id: 6, name: 'train' },
    { id: 7, name: 'truck' },
    { id: 8, name: 'boat' },
  ],
  'Traffic': [
    { id: 9, name: 'traffic light' },
    { id: 10, name: 'fire hydrant' },
    { id: 11, name: 'stop sign' },
    { id: 12, name: 'parking meter' },
    { id: 13, name: 'bench' },
  ],
  'Animals': [
    { id: 14, name: 'bird' },
    { id: 15, name: 'cat' },
    { id: 16, name: 'dog' },
    { id: 17, name: 'horse' },
    { id: 18, name: 'sheep' },
    { id: 19, name: 'cow' },
    { id: 20, name: 'elephant' },
    { id: 21, name: 'bear' },
    { id: 22, name: 'zebra' },
    { id: 23, name: 'giraffe' },
  ],
  'Accessories': [
    { id: 24, name: 'backpack' },
    { id: 25, name: 'umbrella' },
    { id: 26, name: 'handbag' },
    { id: 27, name: 'tie' },
    { id: 28, name: 'suitcase' },
  ],
  'Sports': [
    { id: 29, name: 'frisbee' },
    { id: 30, name: 'skis' },
    { id: 31, name: 'snowboard' },
    { id: 32, name: 'sports ball' },
    { id: 33, name: 'kite' },
    { id: 34, name: 'baseball bat' },
    { id: 35, name: 'baseball glove' },
    { id: 36, name: 'skateboard' },
    { id: 37, name: 'surfboard' },
    { id: 38, name: 'tennis racket' },
  ],
  'Kitchen': [
    { id: 39, name: 'bottle' },
    { id: 40, name: 'wine glass' },
    { id: 41, name: 'cup' },
    { id: 42, name: 'fork' },
    { id: 43, name: 'knife' },
    { id: 44, name: 'spoon' },
    { id: 45, name: 'bowl' },
  ],
  'Food': [
    { id: 46, name: 'banana' },
    { id: 47, name: 'apple' },
    { id: 48, name: 'sandwich' },
    { id: 49, name: 'orange' },
    { id: 50, name: 'broccoli' },
    { id: 51, name: 'carrot' },
    { id: 52, name: 'hot dog' },
    { id: 53, name: 'pizza' },
    { id: 54, name: 'donut' },
    { id: 55, name: 'cake' },
  ],
  'Furniture': [
    { id: 56, name: 'chair' },
    { id: 57, name: 'couch' },
    { id: 58, name: 'potted plant' },
    { id: 59, name: 'bed' },
    { id: 60, name: 'dining table' },
    { id: 61, name: 'toilet' },
  ],
  'Electronics': [
    { id: 62, name: 'tv' },
    { id: 63, name: 'laptop' },
    { id: 64, name: 'mouse' },
    { id: 65, name: 'remote' },
    { id: 66, name: 'keyboard' },
    { id: 67, name: 'cell phone' },
  ],
  'Appliances': [
    { id: 68, name: 'microwave' },
    { id: 69, name: 'oven' },
    { id: 70, name: 'toaster' },
    { id: 71, name: 'sink' },
    { id: 72, name: 'refrigerator' },
  ],
  'Misc': [
    { id: 73, name: 'book' },
    { id: 74, name: 'clock' },
    { id: 75, name: 'vase' },
    { id: 76, name: 'scissors' },
    { id: 77, name: 'teddy bear' },
    { id: 78, name: 'hair drier' },
    { id: 79, name: 'toothbrush' },
  ],
};

/** All classes flattened, for search and name↔id lookups. */
export const ALL_CLASSES = Object.values(YOLO_CLASSES).flat();
