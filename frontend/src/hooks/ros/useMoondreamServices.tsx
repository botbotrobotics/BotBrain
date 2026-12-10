'use client';

/**
 * Stand-in for useMoondreamServices, used by builds without the Moondream
 * vision model.
 *
 * export-oss.js swaps this file over the real `useMoondreamServices.tsx` so
 * `useAgentChat` keeps importing the same specifier. The types are inlined
 * rather than imported, because the real module is deleted.
 *
 * Each call resolves with `success: false` and an explanatory error, which is
 * how the agent's vision tools already report a failed inference — so the
 * agent reports that it cannot see rather than hanging or crashing. Nothing
 * here calls a ROS service.
 */
export interface MoondreamBoundingBox {
  x_min: number;
  y_min: number;
  x_max: number;
  y_max: number;
  label?: string;
}

export interface MoondreamPoint {
  x: number;
  y: number;
  label?: string;
}

export interface MoondreamResponse {
  success: boolean;
  caption?: string;
  answer?: string;
  objects?: MoondreamBoundingBox[];
  points?: MoondreamPoint[];
  error?: string;
}

export type AutoMoondreamMode = 'caption' | 'query' | 'detect';

export interface AutoMoondreamResult {
  success: boolean;
  result?: string;
  error?: string;
}

const UNAVAILABLE = 'Moondream is not available in this build';

const unavailable = async (): Promise<MoondreamResponse> => ({
  success: false,
  error: UNAVAILABLE,
});

export default function useMoondreamServices() {
  return {
    loading: false,
    error: null as string | null,
    boundingBoxes: [] as MoondreamBoundingBox[],
    points: [] as MoondreamPoint[],
    callCaption: unavailable,
    callQuery: async (_question: string, _reasoning: boolean) => unavailable(),
    callDetect: async (_description: string) => unavailable(),
    startAutoMoondream: async (): Promise<AutoMoondreamResult> => ({
      success: false,
      error: UNAVAILABLE,
    }),
    stopAutoMoondream: async (): Promise<AutoMoondreamResult> => ({
      success: false,
      error: UNAVAILABLE,
    }),
  };
}
