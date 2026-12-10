/**
 * REST client for the Gemini Interactions API (ER 2) via the local
 * gemini-proxy.
 *
 * Non-streaming by design: per-iteration output in the agent loop is short (a
 * sentence plus function calls). The proxy forwards any /v1beta path verbatim
 * but reads request bodies as TEXT, so all media must be inline base64 —
 * never Files API uploads.
 *
 * This client owns pacing for ALL ER traffic (loop iterations and one-shot
 * vision calls share one gate) plus 429/5xx backoff.
 */

import type { InteractionRequest, InteractionResponse } from './types';

export interface CreateInteractionOptions {
  apiKey: string;
  signal?: AbortSignal;
  /** Called before each backoff wait so the UI can show a countdown. */
  onRetryWait?: (ms: number, attempt: number) => void;
  /** Pacing lane: loop iterations vs one-shot vision calls. */
  lane?: 'loop' | 'oneshot';
}

/** Minimum spacing between calls per lane. ER 2 quota is far looser than
 * 1.6's ~5–15 RPM, but the loop still shouldn't hammer the endpoint. */
const LANE_MIN_INTERVAL_MS: Record<'loop' | 'oneshot', number> = {
  loop: 1_500,
  oneshot: 500,
};
const MAX_RETRIES = 4;

let lastCallAt = 0;
/** A 429 anywhere backs off everyone until this timestamp. */
let cooldown429Until = 0;
/** Serializes concurrent callers through the pacing gate (loop + watchers +
 * one-shots can all fire at once; a bare lastCallAt read races). */
let gateTail: Promise<void> = Promise.resolve();

function sleep(ms: number, signal?: AbortSignal): Promise<void> {
  return new Promise((resolve, reject) => {
    if (signal?.aborted) return reject(abortError());
    const t = setTimeout(() => {
      signal?.removeEventListener('abort', onAbort);
      resolve();
    }, ms);
    const onAbort = () => {
      clearTimeout(t);
      reject(abortError());
    };
    signal?.addEventListener('abort', onAbort, { once: true });
  });
}

function abortError(): Error {
  const err = new Error('Aborted');
  err.name = 'AbortError';
  return err;
}

/** Wait for this caller's slot in the shared pacing gate. */
async function acquireGate(
  lane: 'loop' | 'oneshot',
  signal?: AbortSignal
): Promise<void> {
  const myTurn = gateTail.then(async () => {
    const floor = LANE_MIN_INTERVAL_MS[lane];
    const wait = Math.max(
      lastCallAt + floor - Date.now(),
      cooldown429Until - Date.now()
    );
    if (wait > 0) await sleep(wait, signal);
    lastCallAt = Date.now();
  });
  // The chain must never poison: an aborted caller rejects its own myTurn,
  // but the tail swallows it so later callers proceed.
  gateTail = myTurn.catch(() => {});
  await myTurn;
}

/** Parse the retry delay Google suggests on 429s, if any. */
function parseRetryDelayMs(res: Response, bodyText: string): number | null {
  const header = res.headers.get('retry-after');
  if (header) {
    const seconds = Number(header);
    if (Number.isFinite(seconds) && seconds > 0) return seconds * 1000;
  }
  try {
    const body = JSON.parse(bodyText);
    const details: any[] = body?.error?.details || [];
    for (const d of details) {
      const delay: string | undefined = d?.retryDelay;
      if (typeof delay === 'string') {
        const m = delay.match(/^([\d.]+)s$/);
        if (m) return Math.ceil(parseFloat(m[1]) * 1000);
      }
    }
  } catch {
    // not JSON
  }
  return null;
}

export class GeminiApiError extends Error {
  status: number;
  body: string;
  constructor(status: number, body: string) {
    super(`Gemini API error (${status}): ${body.slice(0, 400)}`);
    this.name = 'GeminiApiError';
    this.status = status;
    this.body = body;
  }
}

export async function createInteraction(
  req: InteractionRequest,
  opts: CreateInteractionOptions
): Promise<InteractionResponse> {
  const url = `${window.location.origin}/api/agent/gemini-proxy/v1beta/interactions`;
  const body = JSON.stringify(req);
  const lane = opts.lane ?? 'oneshot';

  for (let attempt = 0; ; attempt++) {
    if (opts.signal?.aborted) throw abortError();

    await acquireGate(lane, opts.signal);

    let res: Response;
    try {
      res = await fetch(url, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          Authorization: `Bearer ${opts.apiKey}`,
        },
        body,
        signal: opts.signal,
      });
    } catch (err: any) {
      if (err?.name === 'AbortError') throw err;
      // Network hiccup — retry like a 503.
      if (attempt >= MAX_RETRIES) throw err;
      const backoff = Math.min(2000 * 2 ** attempt, 60_000);
      opts.onRetryWait?.(backoff, attempt + 1);
      await sleep(backoff, opts.signal);
      continue;
    }

    if (res.ok) {
      opts.onRetryWait?.(0, 0); // clear any countdown
      return (await res.json()) as InteractionResponse;
    }

    const text = await res.text().catch(() => '');
    const retryable = res.status === 429 || res.status === 500 || res.status === 503;
    if (!retryable || attempt >= MAX_RETRIES) {
      throw new GeminiApiError(res.status, text);
    }

    const suggested = res.status === 429 ? parseRetryDelayMs(res, text) : null;
    const backoff =
      suggested ??
      Math.min(2000 * 2 ** attempt, 60_000) * (0.9 + Math.random() * 0.2);
    if (res.status === 429) {
      cooldown429Until = Date.now() + backoff;
    }
    opts.onRetryWait?.(backoff, attempt + 1);
    await sleep(backoff, opts.signal);
  }
}

/** Join the visible text of all model_output steps. */
export function extractOutputText(res: InteractionResponse): string {
  return (res.steps ?? [])
    .filter((s) => s.type === 'model_output')
    .flatMap((s) => s.content ?? [])
    .map((c) => (typeof c.text === 'string' ? c.text : ''))
    .filter(Boolean)
    .join('\n')
    .trim();
}

export interface ExtractedFunctionCall {
  id: string;
  name: string;
  args: Record<string, unknown>;
  /** True when the arguments payload could not be parsed — do not execute. */
  malformed?: boolean;
}

/** Collect function_call steps in emission order. */
export function extractInteractionCalls(
  res: InteractionResponse
): ExtractedFunctionCall[] {
  const out: ExtractedFunctionCall[] = [];
  let i = 0;
  for (const s of res.steps ?? []) {
    if (s.type !== 'function_call' || !s.name) continue;
    let args: Record<string, unknown> = {};
    let malformed = false;
    if (typeof s.arguments === 'string') {
      try {
        args = JSON.parse(s.arguments);
      } catch {
        malformed = true;
      }
    } else if (s.arguments && typeof s.arguments === 'object') {
      args = s.arguments;
    }
    out.push({ id: s.id || `${s.name}-${i}`, name: s.name, args, malformed });
    i++;
  }
  return out;
}
