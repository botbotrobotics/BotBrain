import { z } from 'zod';
import type { AgentToolDefinition } from '../types';
import { encodeResult } from '../shared/result';

const schema = z.object({
  query: z.string().describe('Web search query in plain English.'),
});

interface WebSearchResponse {
  answer: string;
  citations: Array<{ uri: string; title?: string }>;
}

export const webSearch: AgentToolDefinition<typeof schema> = {
  name: 'web_search',
  category: 'search',
  description:
    'Search the web for facts not derivable from robot state or vision (news, weather, definitions, schedules, etc.). Backed by Gemini google_search grounding. Returns an answer plus source URLs. Read-only.',
  schema,
  readOnly: true,
  handler: async (context, { query }) => {
    if (!context.geminiApiKey) {
      return encodeResult({
        ok: false,
        code: 'no_search_key',
        detail: 'web_search needs a Google AI Studio key.',
        suggestion: 'Add a Gemini key in Settings → AI Agent.',
      });
    }
    try {
      const upstream = await fetch(`${window.location.origin}/api/agent/web-search`, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          Authorization: `Bearer ${context.geminiApiKey}`,
        },
        body: JSON.stringify({ query }),
        signal: context.abortRef.current?.signal,
      });
      if (!upstream.ok) {
        const detail = await upstream.text().catch(() => '');
        return encodeResult({
          ok: false,
          code: 'search_failed',
          detail: `web_search HTTP ${upstream.status}: ${detail.slice(0, 200)}`,
        });
      }
      const data = (await upstream.json()) as WebSearchResponse;
      const answer = (data.answer || '').trim();
      if (!answer) {
        return encodeResult({
          ok: false,
          code: 'no_results',
          detail: 'Search returned no answer.',
        });
      }
      const cites =
        data.citations && data.citations.length > 0
          ? '\n\nSources:\n' +
            data.citations
              .slice(0, 5)
              .map((c, i) => `${i + 1}. ${c.title || c.uri} — ${c.uri}`)
              .join('\n')
          : '';
      return encodeResult({
        ok: true,
        message: `${answer}${cites}`,
        post_state: { citations: data.citations || [] },
      });
    } catch (err: any) {
      if (err?.name === 'AbortError') {
        return encodeResult({
          ok: false,
          code: 'aborted',
          detail: 'web_search aborted by user.',
        });
      }
      return encodeResult({
        ok: false,
        code: 'search_failed',
        detail: err?.message || 'unknown error',
      });
    }
  },
};
