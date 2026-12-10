'use client';

import { ReactNode } from 'react';
import RobotHeader from '@/components/robot-header';
import SeparatorLine from '@/components/ui/separator-line';
import { ExtrasBar } from '@/components/extras-bar';
import { COMMAND_RAIL_GUTTER_CLASS } from '@/components/robot-command-bar';

export default function MapEditLayout({ children }: { children: ReactNode }) {
  return (
    <div
      className="min-w-screen min-h-screen bg-clear-pink dark:bg-botbot-darkest text-black dark:text-white relative overflow-hidden"
      style={{ isolation: 'isolate' }}
    >
      <RobotHeader />
      <SeparatorLine />
      <ExtrasBar />

      <main className={`p-0 relative z-0 h-[calc(100vh-70px-24px)] overflow-hidden ${COMMAND_RAIL_GUTTER_CLASS}`}>
        {children}
      </main>
    </div>
  );
}
