'use client';
import { useState, useEffect } from 'react';

/**
 * Retorna a largura (width) de um elemento desejado.
 * @param containerRef A referência ao elemento.
 * @returns O valor numérico da sua largura.
 */
export default function useElementWidth(
  containerRef: React.RefObject<HTMLElement | null>
): number {
  const [width, setWidth] = useState<number>(0);
  const [element, setElement] = useState<HTMLElement | null>(null);

  // O elemento pode montar depois do primeiro render (ex.: atrás de um early
  // return de "robô offline") ou ser trocado; acompanha o nó atual do ref.
  useEffect(() => {
    if (containerRef.current !== element) setElement(containerRef.current);
  });

  useEffect(() => {
    if (!element) return;
    const checkWidth = () => setWidth(element.clientWidth);
    const observer = new ResizeObserver(checkWidth);
    observer.observe(element);
    checkWidth();
    return () => observer.disconnect();
  }, [element]);

  return width;
}
