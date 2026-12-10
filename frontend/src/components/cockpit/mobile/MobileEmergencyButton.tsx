'use client';

import RobotActionButton from '@/ui/robot-action-button';
import useEmergencyMode from '@/hooks/useEmergencyMode';

export default function MobileEmergencyButton() {
  const { isInEmergencyMode, action } = useEmergencyMode();

  const base =
    '!aspect-auto h-8 px-3 py-0 !rounded-full text-[11px] font-bold flex-row gap-1 !p-0 border';
  const color = isInEmergencyMode
    ? 'bg-[linear-gradient(135deg,rgba(34,197,94,0.85)_0%,rgba(21,128,61,0.95)_100%)] border-emerald-300/40 text-white shadow-[0_0_16px_rgba(34,197,94,0.55),inset_0_1px_0_rgba(255,255,255,0.3)]'
    : 'bg-[linear-gradient(135deg,rgba(239,68,68,0.9)_0%,rgba(153,27,27,0.95)_100%)] border-red-300/40 text-white shadow-[0_0_18px_rgba(239,68,68,0.55),inset_0_1px_0_rgba(255,255,255,0.3)] animate-pulse';

  return (
    <div className="w-[88px] flex-shrink-0">
      <RobotActionButton action={action} className={`${base} ${color}`} />
    </div>
  );
}
