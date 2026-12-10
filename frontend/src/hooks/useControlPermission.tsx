'use client';

import { useRole } from '@/contexts/RoleContext';
import { useMemo } from 'react';

export interface ControlPermissionResult {
  /** Whether the user can control robots */
  canControl: boolean;
  /** Whether the permission is still loading */
  isLoading: boolean;
  /** Reason why control might be disabled */
  reason: 'permission_denied' | 'loading' | null;
}

/**
 * Hook to check if the current user has permission to control robots.
 *
 * This is a lightweight wrapper around useRole that provides a simple
 * interface for components that need to check control permission.
 *
 * The permission is updated in realtime via Supabase Realtime subscriptions,
 * so changes made by admins take effect immediately without logout/login.
 *
 * @example
 * ```tsx
 * function JoystickControl() {
 *   const { canControl, isLoading } = useControlPermission();
 *
 *   if (isLoading) return <Spinner />;
 *   if (!canControl) return <LockedOverlay />;
 *
 *   return <Joystick />;
 * }
 * ```
 */
export function useControlPermission(): ControlPermissionResult {
  const { hasControlPermission, loading } = useRole();

  return useMemo(() => {
    if (loading) {
      return { canControl: false, isLoading: true, reason: 'loading' };
    }

    const canControl = hasControlPermission();

    return {
      canControl,
      isLoading: false,
      reason: canControl ? null : 'permission_denied',
    };
  }, [hasControlPermission, loading]);
}
