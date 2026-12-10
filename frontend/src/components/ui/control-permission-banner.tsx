'use client';

import { useControlPermission } from '@/hooks/useControlPermission';
import { Eye, Lock } from 'lucide-react';

/**
 * Banner component that shows when the current user doesn't have
 * robot control permission (view-only mode).
 *
 * This banner appears at the bottom of the screen to inform users
 * that they can view but not control the robot.
 */
export function ControlPermissionBanner() {
  const { canControl, isLoading } = useControlPermission();

  // Don't show banner while loading or if user has control permission
  if (isLoading || canControl) return null;

  return (
    <div className="fixed bottom-24 left-1/2 transform -translate-x-1/2 z-50
                    bg-amber-100 dark:bg-amber-900/80 border border-amber-300
                    dark:border-amber-700 rounded-lg px-4 py-2 shadow-lg
                    flex items-center gap-3 backdrop-blur-sm">
      <div className="flex items-center gap-2">
        <Eye className="w-5 h-5 text-amber-600 dark:text-amber-400" />
        <Lock className="w-4 h-4 text-amber-600 dark:text-amber-400" />
      </div>
      <div>
        <p className="text-sm font-medium text-amber-800 dark:text-amber-200">
          View-Only Mode
        </p>
        <p className="text-xs text-amber-600 dark:text-amber-400">
          Robot control is disabled for your account
        </p>
      </div>
    </div>
  );
}
