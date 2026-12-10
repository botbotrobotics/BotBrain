'use client';

import React from 'react';
import { cn } from '@/utils/cn';

interface GamepadVisualizerProps {
  pressedButtons: Set<number>;
  mappedButtons: Record<number, string>;
  onButtonClick?: (buttonIndex: number) => void;
  selectedButton?: number | null;
}

export default function GamepadVisualizer({
  pressedButtons,
  mappedButtons,
  onButtonClick,
  selectedButton,
}: GamepadVisualizerProps) {
  const isButtonPressed = (index: number) => pressedButtons.has(index);
  const isButtonSelected = (index: number) => selectedButton === index;

  const getButtonClass = (index: number) => {
    if (isButtonPressed(index)) {
      return 'fill-green-500 stroke-green-600';
    }
    if (isButtonSelected(index)) {
      return 'fill-blue-500 stroke-blue-600 animate-pulse';
    }
    if (mappedButtons[index]) {
      return 'fill-purple-500 stroke-purple-600 hover:fill-purple-400';
    }
    return 'fill-gray-600 dark:fill-gray-400 stroke-gray-700 dark:stroke-gray-300 hover:fill-gray-500 dark:hover:fill-gray-300';
  };

  const getStickClass = (pressed: boolean) => {
    return pressed
      ? 'fill-green-500 stroke-green-600'
      : 'fill-gray-700 dark:fill-gray-500 stroke-gray-800 dark:stroke-gray-400';
  };

  return (
    <div className="w-full max-w-2xl mx-auto p-4">
      <svg
        viewBox="60 48 480 322"
        className="w-full h-auto"
        style={{ maxHeight: '400px' }}
      >
        {/* Triggers — LT/RT sit fully above the body, clear of it */}
        <g>
          {/* LT - Button 6 */}
          <rect
            x="110"
            y="64"
            width="80"
            height="28"
            rx="9"
            className={cn('cursor-pointer transition-colors', getButtonClass(6))}
            onClick={() => onButtonClick?.(6)}
            strokeWidth="2"
          />
          <text x="150" y="83" textAnchor="middle" className="fill-white text-[15px] font-bold pointer-events-none">
            LT
          </text>

          {/* RT - Button 7 */}
          <rect
            x="410"
            y="64"
            width="80"
            height="28"
            rx="9"
            className={cn('cursor-pointer transition-colors', getButtonClass(7))}
            onClick={() => onButtonClick?.(7)}
            strokeWidth="2"
          />
          <text x="450" y="83" textAnchor="middle" className="fill-white text-[15px] font-bold pointer-events-none">
            RT
          </text>
        </g>

        {/* Shoulder Buttons */}
        <g>
          {/* LB - Button 4 */}
          <rect
            x="95"
            y="100"
            width="110"
            height="26"
            rx="9"
            className={cn('cursor-pointer transition-colors', getButtonClass(4))}
            onClick={() => onButtonClick?.(4)}
            strokeWidth="2"
          />
          <text x="150" y="118" textAnchor="middle" className="fill-white text-[15px] font-bold pointer-events-none">
            LB
          </text>

          {/* RB - Button 5 */}
          <rect
            x="395"
            y="100"
            width="110"
            height="26"
            rx="9"
            className={cn('cursor-pointer transition-colors', getButtonClass(5))}
            onClick={() => onButtonClick?.(5)}
            strokeWidth="2"
          />
          <text x="450" y="118" textAnchor="middle" className="fill-white text-[15px] font-bold pointer-events-none">
            RB
          </text>
        </g>

        {/* Controller Body — one block, flat top and bottom, rounded corners */}
        <path
          d="M 80 210
             Q 80 140, 150 140
             L 450 140
             Q 520 140, 520 210
             L 520 280
             Q 520 350, 450 350
             L 150 350
             Q 80 350, 80 280
             Z"
          className="fill-gray-800 dark:fill-gray-700 stroke-gray-900 dark:stroke-gray-600"
          strokeWidth="2"
        />

        {/* Left Analog Stick */}
        <g>
          <circle
            cx="170"
            cy="215"
            r="40"
            className="fill-gray-900 dark:fill-gray-800 stroke-gray-700 dark:stroke-gray-600"
            strokeWidth="2"
          />
          <circle
            cx="170"
            cy="215"
            r="26"
            className={getStickClass(false)}
            strokeWidth="2"
          />
        </g>

        {/* Right Analog Stick */}
        <g>
          <circle
            cx="350"
            cy="290"
            r="40"
            className="fill-gray-900 dark:fill-gray-800 stroke-gray-700 dark:stroke-gray-600"
            strokeWidth="2"
          />
          <circle
            cx="350"
            cy="290"
            r="26"
            className={getStickClass(false)}
            strokeWidth="2"
          />
        </g>

        {/* Center Buttons */}
        <g>
          {/* Select/Back - Button 8 */}
          <rect
            x="250"
            y="172"
            width="44"
            height="20"
            rx="10"
            className={cn('cursor-pointer transition-colors', getButtonClass(8))}
            onClick={() => onButtonClick?.(8)}
            strokeWidth="2"
          />
          <text x="272" y="186" textAnchor="middle" className="fill-white text-[11px] font-bold pointer-events-none">
            BACK
          </text>

          {/* Start - Button 9 */}
          <rect
            x="306"
            y="172"
            width="44"
            height="20"
            rx="10"
            className={cn('cursor-pointer transition-colors', getButtonClass(9))}
            onClick={() => onButtonClick?.(9)}
            strokeWidth="2"
          />
          <text x="328" y="186" textAnchor="middle" className="fill-white text-[11px] font-bold pointer-events-none">
            START
          </text>
        </g>

        {/* Action Buttons (A, B, X, Y) */}
        <g>
          {/* Y (top) - Button 3 */}
          <circle
            cx="430"
            cy="173"
            r="22"
            className={cn('cursor-pointer transition-colors', getButtonClass(3))}
            onClick={() => onButtonClick?.(3)}
            strokeWidth="2"
          />
          <text x="430" y="180" textAnchor="middle" className="fill-white text-[17px] font-bold pointer-events-none">
            Y
          </text>

          {/* X (left) - Button 2 */}
          <circle
            cx="388"
            cy="215"
            r="22"
            className={cn('cursor-pointer transition-colors', getButtonClass(2))}
            onClick={() => onButtonClick?.(2)}
            strokeWidth="2"
          />
          <text x="388" y="222" textAnchor="middle" className="fill-white text-[17px] font-bold pointer-events-none">
            X
          </text>

          {/* B (right) - Button 1 */}
          <circle
            cx="472"
            cy="215"
            r="22"
            className={cn('cursor-pointer transition-colors', getButtonClass(1))}
            onClick={() => onButtonClick?.(1)}
            strokeWidth="2"
          />
          <text x="472" y="222" textAnchor="middle" className="fill-white text-[17px] font-bold pointer-events-none">
            B
          </text>

          {/* A (bottom) - Button 0 */}
          <circle
            cx="430"
            cy="257"
            r="22"
            className={cn('cursor-pointer transition-colors', getButtonClass(0))}
            onClick={() => onButtonClick?.(0)}
            strokeWidth="2"
          />
          <text x="430" y="264" textAnchor="middle" className="fill-white text-[17px] font-bold pointer-events-none">
            A
          </text>
        </g>

        {/* D-Pad — four arms around a static hub, meeting without overlap */}
        <g>
          {/* Up */}
          <rect
            x="237"
            y="251"
            width="26"
            height="26"
            rx="4"
            className={cn('cursor-pointer transition-colors', getButtonClass(12))}
            onClick={() => onButtonClick?.(12)}
          />
          {/* Down */}
          <rect
            x="237"
            y="303"
            width="26"
            height="26"
            rx="4"
            className={cn('cursor-pointer transition-colors', getButtonClass(13))}
            onClick={() => onButtonClick?.(13)}
          />
          {/* Left */}
          <rect
            x="211"
            y="277"
            width="26"
            height="26"
            rx="4"
            className={cn('cursor-pointer transition-colors', getButtonClass(14))}
            onClick={() => onButtonClick?.(14)}
          />
          {/* Right */}
          <rect
            x="263"
            y="277"
            width="26"
            height="26"
            rx="4"
            className={cn('cursor-pointer transition-colors', getButtonClass(15))}
            onClick={() => onButtonClick?.(15)}
          />
          {/* Hub — not a button, just closes the cross */}
          <rect
            x="237"
            y="277"
            width="26"
            height="26"
            className={getStickClass(false)}
            strokeWidth="2"
          />
        </g>

        {/* Stick Buttons — the inner disc of each stick head */}
        <g>
          {/* L3 - Button 10 */}
          <circle
            cx="170"
            cy="215"
            r="16"
            className={cn('cursor-pointer transition-colors opacity-50', getButtonClass(10))}
            onClick={() => onButtonClick?.(10)}
            strokeWidth="2"
          />

          {/* R3 - Button 11 */}
          <circle
            cx="350"
            cy="290"
            r="16"
            className={cn('cursor-pointer transition-colors opacity-50', getButtonClass(11))}
            onClick={() => onButtonClick?.(11)}
            strokeWidth="2"
          />
        </g>
      </svg>

      {/* Legend */}
      <div className="mt-4 flex flex-wrap justify-center gap-4 text-sm">
        <div className="flex items-center gap-2">
          <div className="w-4 h-4 bg-gray-600 dark:bg-gray-400 rounded"></div>
          <span className="text-gray-700 dark:text-gray-300">Not Mapped</span>
        </div>
        <div className="flex items-center gap-2">
          <div className="w-4 h-4 bg-purple-500 rounded"></div>
          <span className="text-gray-700 dark:text-gray-300">Mapped</span>
        </div>
        <div className="flex items-center gap-2">
          <div className="w-4 h-4 bg-green-500 rounded"></div>
          <span className="text-gray-700 dark:text-gray-300">Pressed</span>
        </div>
        <div className="flex items-center gap-2">
          <div className="w-4 h-4 bg-blue-500 rounded animate-pulse"></div>
          <span className="text-gray-700 dark:text-gray-300">Selected</span>
        </div>
      </div>
    </div>
  );
}