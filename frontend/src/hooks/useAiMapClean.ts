'use client';

import { useCallback, useRef, useState } from 'react';
import { ChatAnthropic } from '@langchain/anthropic';
import { AIMessage, BaseMessage, HumanMessage, SystemMessage } from '@langchain/core/messages';
import { useNotifications } from '@/contexts/NotificationsContext';
import { getConfig } from '@/utils/config';
import { parseJsonish } from '@/lib/agent/tools/vision/gemini-er-call';
import {
  AiCleanPlan,
  JSON_RETRY_PROMPT,
  MAP_CLEAN_SYSTEM_PROMPT,
  MAX_CLEAN_PASSES,
  buildPass1Prompt,
  buildReviewPrompt,
} from '@/lib/agent/mapCleanPrompts';
import {
  CleanThresholds,
  applyOps,
  imageDataToTriGrid,
  triGridToImageData,
} from '@/utils/map-editor/mapCleanOps';
import { renderGridForLlm } from '@/utils/map-editor/mapCleanImaging';

const MODEL = 'claude-opus-5';
const MAX_TOKENS = 4096;

export type AiCleanState =
  | { phase: 'idle' }
  | { phase: 'rendering' }
  | { phase: 'thinking'; pass: number }
  | { phase: 'applying'; pass: number }
  | { phase: 'done'; summary: string }
  | { phase: 'error'; message: string };

function extractText(content: unknown): string {
  if (typeof content === 'string') return content;
  if (Array.isArray(content)) {
    return content
      .filter((c: any) => c?.type === 'text' && typeof c.text === 'string')
      .map((c: any) => c.text)
      .join('\n');
  }
  return '';
}

function imageBlock(dataUrl: string) {
  return { type: 'image_url', image_url: dataUrl } as any;
}

function isAbortError(err: unknown): boolean {
  return (
    err instanceof Error &&
    (err.name === 'AbortError' || /abort/i.test(err.message))
  );
}

export function useAiMapClean() {
  const { dispatch } = useNotifications();
  const [state, setState] = useState<AiCleanState>({ phase: 'idle' });
  const abortRef = useRef<AbortController | null>(null);
  const runningRef = useRef(false);

  const hasApiKey = typeof window !== 'undefined' && !!getConfig('anthropicApiKey');

  const notify = useCallback(
    (type: 'success' | 'error' | 'info' | 'warning', title: string, message: string) => {
      dispatch({ type: 'ADD_NOTIFICATION', payload: { type, title, message } });
    },
    [dispatch]
  );

  const cancel = useCallback(() => {
    abortRef.current?.abort();
  }, []);

  const run = useCallback(
    async (
      canvas: HTMLCanvasElement,
      thresholds: CleanThresholds,
      resolution: number,
      onCommit: (img: ImageData) => void
    ): Promise<void> => {
      if (runningRef.current) return;

      const apiKey = getConfig('anthropicApiKey');
      if (!apiKey) {
        setState({ phase: 'error', message: 'No Anthropic API key configured' });
        notify(
          'warning',
          'AI Clean',
          'Add an Anthropic API key in Settings → AI Agent to use AI Clean.'
        );
        return;
      }

      runningRef.current = true;
      const abort = new AbortController();
      abortRef.current = abort;

      try {
        setState({ phase: 'rendering' });
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        if (!ctx) throw new Error('Could not read the map canvas');
        const src = ctx.getImageData(0, 0, canvas.width, canvas.height);
        const grid = imageDataToTriGrid(src, thresholds);
        // Frozen "before" reference the review passes compare against.
        const originalImg = renderGridForLlm(grid);

        const llm = new ChatAnthropic({
          model: MODEL,
          maxTokens: MAX_TOKENS,
          apiKey,
          clientOptions: {
            baseURL: `${window.location.origin}/api/agent/proxy`,
            dangerouslyAllowBrowser: true,
            defaultHeaders: { 'anthropic-beta': 'prompt-caching-2024-07-31' },
          },
          thinking: { type: 'adaptive' },
        });

        const history: BaseMessage[] = [new SystemMessage(MAP_CLEAN_SYSTEM_PROMPT)];
        const allApplied: string[] = [];
        const allSkipped: { op: string; reason: string }[] = [];
        let totalChanged = 0;
        let passesRun = 0;

        const getPlan = async (): Promise<AiCleanPlan> => {
          let res = await llm.invoke(history, { signal: abort.signal });
          let text = extractText(res.content);
          history.push(new AIMessage(text));
          let plan = parseJsonish<AiCleanPlan>(text);
          if (!plan || !Array.isArray(plan.operations) || typeof plan.done !== 'boolean') {
            history.push(new HumanMessage(JSON_RETRY_PROMPT));
            res = await llm.invoke(history, { signal: abort.signal });
            text = extractText(res.content);
            history.push(new AIMessage(text));
            plan = parseJsonish<AiCleanPlan>(text);
          }
          if (!plan || !Array.isArray(plan.operations) || typeof plan.done !== 'boolean') {
            throw new Error('The AI response could not be parsed as an operation plan');
          }
          return plan;
        };

        for (let pass = 1; pass <= MAX_CLEAN_PASSES; pass++) {
          setState({ phase: 'thinking', pass });

          if (pass === 1) {
            history.push(
              new HumanMessage({
                content: [
                  imageBlock(originalImg.dataUrl),
                  {
                    type: 'text',
                    text: buildPass1Prompt(
                      grid.width,
                      grid.height,
                      resolution,
                      originalImg.scale
                    ),
                  },
                ],
              })
            );
          } else {
            const currentImg = renderGridForLlm(grid);
            history.push(
              new HumanMessage({
                content: [
                  { type: 'text', text: 'BEFORE (original):' },
                  imageBlock(originalImg.dataUrl),
                  { type: 'text', text: 'AFTER (current):' },
                  imageBlock(currentImg.dataUrl),
                  { type: 'text', text: buildReviewPrompt(pass, allApplied, allSkipped) },
                ],
              })
            );
          }

          const plan = await getPlan();
          passesRun = pass;
          if (plan.done || plan.operations.length === 0) break;

          setState({ phase: 'applying', pass });
          // Yield so the spinner paints before the ops block the main thread.
          await new Promise((r) => setTimeout(r, 0));
          if (abort.signal.aborted) throw new DOMException('Aborted', 'AbortError');

          const result = applyOps(grid, plan.operations, originalImg.scale);
          allApplied.push(...result.applied);
          allSkipped.push(...result.skipped);
          totalChanged += result.cellsChanged;
        }

        if (totalChanged === 0) {
          setState({ phase: 'done', summary: 'No changes needed' });
          notify('info', 'AI Clean', 'The AI found nothing to clean — the map looks good.');
          return;
        }

        onCommit(triGridToImageData(grid, thresholds));
        const summary = `${allApplied.length} operation${allApplied.length === 1 ? '' : 's'}, ${totalChanged.toLocaleString()} cells changed in ${passesRun} pass${passesRun === 1 ? '' : 'es'}`;
        setState({ phase: 'done', summary });
        notify('success', 'AI Clean complete', `${summary}. Press Ctrl+Z to undo.`);
      } catch (err) {
        if (isAbortError(err) || abort.signal.aborted) {
          setState({ phase: 'idle' });
          notify('info', 'AI Clean', 'Cancelled — the map was not changed.');
        } else {
          const status = (err as { status?: number })?.status;
          const message =
            status === 401 || status === 403
              ? 'Anthropic rejected the API key — check the Anthropic API key in Settings → AI Agent.'
              : status === 429
                ? 'Anthropic rate limit reached — wait a moment and try again.'
                : status === 404
                  ? `Model ${MODEL} is not available on this API key.`
                  : err instanceof Error
                    ? err.message
                    : String(err);
          setState({ phase: 'error', message });
          notify('error', 'AI Clean failed', message);
        }
      } finally {
        runningRef.current = false;
        abortRef.current = null;
      }
    },
    [notify]
  );

  return { state, hasApiKey, run, cancel };
}
