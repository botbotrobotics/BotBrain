// Detection types. YOLO is the only detection source in this edition.

export type TimeFilter = 'all' | '1h' | '6h' | '24h' | '7d';
export type ImageFilter = 'all' | 'with-images' | 'without-images';
export type ConfidenceFilter = 'all' | 'high' | 'medium' | 'low';

// Raw database types
export interface YoloDetectionRaw {
  id: number;
  created_at: string;
  user_id: string;
  object_identified: string;
  image_link: string | null;
  object_id: number;
  confidence_score: number;
  track_id: number | null;
  session_id: string;
  HD_image_link?: string | null;
}

export interface UnifiedDetection {
  id: number;
  created_at: string;
  user_id: string;
  image_link: string | null;
  session_id: string;
  object_identified: string;
  confidence_score: number;
  object_id: number;
  track_id: number | null;
  HD_image_link?: string | null;

  // Computed fields
  signed_url?: string | null;
  hd_signed_url?: string | null;
}

export function toUnifiedDetection(raw: YoloDetectionRaw): UnifiedDetection {
  return {
    id: raw.id,
    created_at: raw.created_at,
    user_id: raw.user_id,
    image_link: raw.image_link,
    session_id: raw.session_id,
    object_identified: raw.object_identified,
    confidence_score: raw.confidence_score,
    object_id: raw.object_id,
    track_id: raw.track_id,
    HD_image_link: raw.HD_image_link,
  };
}

// Display helpers
export function getDetectionTitle(detection: UnifiedDetection): string {
  return detection.object_identified || 'Unknown Object';
}

export function getConfidenceColor(confidence?: number): string {
  if (confidence === undefined) return 'bg-gray-500/10 text-gray-600 dark:text-gray-400 border-gray-500/20';
  if (confidence >= 0.9) return 'bg-green-500/10 text-green-600 dark:text-green-400 border-green-500/20';
  if (confidence >= 0.7) return 'bg-yellow-500/10 text-yellow-600 dark:text-yellow-400 border-yellow-500/20';
  return 'bg-orange-500/10 text-orange-600 dark:text-orange-400 border-orange-500/20';
}

export const YOLO_BADGE = {
  bg: 'bg-purple-500/10',
  text: 'text-purple-600 dark:text-purple-400',
  border: 'border-purple-500/20',
  icon: '👁️',
  label: 'YOLO',
};

// Real-time subscription status
export type RealtimeStatus = 'connecting' | 'connected' | 'disconnected' | 'error';

// Filter matching utility for real-time events
export function matchesDetectionFilters(
  detection: UnifiedDetection,
  filters: {
    confidenceFilter: ConfidenceFilter;
    timeFilter: TimeFilter;
    imageFilter: ImageFilter;
  },
  getTimeCutoff: (filter: TimeFilter) => Date | null
): boolean {
  // Check confidence filter
  if (filters.confidenceFilter !== 'all') {
    const score = detection.confidence_score ?? 0;
    switch (filters.confidenceFilter) {
      case 'high':
        if (score < 0.9) return false;
        break;
      case 'medium':
        if (score < 0.7 || score >= 0.9) return false;
        break;
      case 'low':
        if (score >= 0.7) return false;
        break;
    }
  }

  // Check time filter
  if (filters.timeFilter !== 'all') {
    const cutoff = getTimeCutoff(filters.timeFilter);
    if (cutoff && new Date(detection.created_at) < cutoff) return false;
  }

  // Check image filter
  const hasImage = detection.image_link && detection.image_link !== 'n/a';
  if (filters.imageFilter === 'with-images' && !hasImage) return false;
  if (filters.imageFilter === 'without-images' && hasImage) return false;

  return true;
}
