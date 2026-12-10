/**
 * Lightweight client-side transcript for the native ER loop.
 *
 * The Interactions API owns conversation history server-side, so nothing here
 * is sent on normal turns. The transcript exists ONLY to seed a condensed
 * summary when the chain must restart: context overflow, an expired
 * interaction id (404), or a call/result mismatch after an abort.
 */

import type { ErChainState, ErTranscriptEntry } from './types';

const MAX_TRANSCRIPT_ENTRIES = 500;

export function recordTranscript(
  chain: ErChainState,
  entry: ErTranscriptEntry
): void {
  chain.transcript.push(entry);
  if (chain.transcript.length > MAX_TRANSCRIPT_ENTRIES) {
    chain.transcript.splice(0, chain.transcript.length - MAX_TRANSCRIPT_ENTRIES);
  }
}

/** Condense the transcript into the seed text for a fresh chain. */
export function buildChainRestartSummary(
  transcript: ErTranscriptEntry[]
): string {
  const lines = transcript.map((e) =>
    e.kind === 'tool'
      ? `  ↳ ${e.text}`
      : `${e.kind}: ${e.text.replace(/\s+/g, ' ').slice(0, 200)}`
  );
  let body = lines.join('\n');
  if (body.length > 6000) {
    body = `…(earlier steps truncated)\n${body.slice(body.length - 6000)}`;
  }
  return `[context restarted — condensed record of this conversation/mission so far. Trust the [state] block and the newest camera frame for all current facts; the record below is only background.]\n${body}`;
}
