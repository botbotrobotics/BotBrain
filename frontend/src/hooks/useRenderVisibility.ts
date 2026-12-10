'use client';

import { useEffect, useRef, useCallback, MutableRefObject } from 'react';

export interface RenderVisibility {
  // Ref callback to attach to the observed element.
  setElement: (el: Element | null) => void;
  // Ref read by rAF loops; true when the element is on-screen and the tab is visible.
  isVisibleRef: MutableRefObject<boolean>;
}

/**
 * Combines Page Visibility (tab foregrounded) with IntersectionObserver
 * (element in viewport). Use the returned `isVisibleRef` inside rAF loops
 * to skip expensive canvas/WebGL work when the widget is off-screen or the
 * tab is hidden. Attach `setElement` to the canvas (or its wrapping div).
 *
 * The hook defaults isVisibleRef to `true` until the first observer callback
 * fires, so the first paint is never missed.
 */
export function useRenderVisibility(): RenderVisibility {
  const isVisibleRef = useRef(true);
  const isIntersectingRef = useRef(true);
  const isTabVisibleRef = useRef(typeof document === 'undefined' ? true : !document.hidden);
  const observerRef = useRef<IntersectionObserver | null>(null);
  const observedEl = useRef<Element | null>(null);

  const recompute = () => {
    isVisibleRef.current = isTabVisibleRef.current && isIntersectingRef.current;
  };

  useEffect(() => {
    const onVis = () => {
      isTabVisibleRef.current = !document.hidden;
      recompute();
    };
    document.addEventListener('visibilitychange', onVis);
    return () => document.removeEventListener('visibilitychange', onVis);
  }, []);

  const setElement = useCallback((el: Element | null) => {
    if (observedEl.current === el) return;
    if (observerRef.current && observedEl.current) {
      observerRef.current.unobserve(observedEl.current);
    }
    observedEl.current = el;
    if (!el) return;

    if (!observerRef.current) {
      observerRef.current = new IntersectionObserver((entries) => {
        for (const entry of entries) {
          if (entry.target === observedEl.current) {
            isIntersectingRef.current = entry.isIntersecting;
            recompute();
          }
        }
      }, { threshold: 0 });
    }
    observerRef.current.observe(el);
  }, []);

  useEffect(() => () => {
    observerRef.current?.disconnect();
    observerRef.current = null;
  }, []);

  return { setElement, isVisibleRef };
}
