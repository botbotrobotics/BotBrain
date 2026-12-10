'use client';
import React, { createContext, useContext, useEffect, useState, useCallback, ReactNode, } from 'react';
import { useSupabase } from '@/contexts/SupabaseProvider';
import { AppRole, hasRolePermission, canManageRole as canManageRoleUtil, getAssignableRoles, } from '@/types/roles';
interface RoleContextType {
    // Current user's role
    role: AppRole | null;
    // Loading state while fetching role
    loading: boolean;
    // Error message if role fetch failed
    error: string | null;
    // Check if user has at least the required role
    hasRole: (requiredRole: AppRole) => boolean;
    // Check if user can manage another user's role
    canManageRole: (targetRole: AppRole) => boolean;
    // Get roles that current user can assign
    assignableRoles: AppRole[];
    // Convenience booleans
    isAdmin: boolean;
    isSuperAdmin: boolean;
    isOperator: boolean;
    // Robot control permission (realtime updated)
    canControl: boolean;
    // Check if user has permission to control robots
    hasControlPermission: () => boolean;
    // Refresh role from JWT
    refreshRole: () => Promise<void>;
}
interface JWTPayload {
    user_role?: AppRole | null;
    can_control?: boolean;
    exp?: number;
    sub?: string;
    [key: string]: unknown;
}
const RoleContext = createContext<RoleContextType | null>(null);
/**
 * Decode a JWT token payload
 */
function decodeJWTPayload(token: string): JWTPayload | null {
    try {
        const parts = token.split('.');
        if (parts.length !== 3)
            return null;
        // Decode the payload (second part)
        const payload = parts[1];
        // Handle URL-safe base64
        const base64 = payload.replace(/-/g, '+').replace(/_/g, '/');
        const jsonPayload = decodeURIComponent(atob(base64)
            .split('')
            .map((c) => '%' + ('00' + c.charCodeAt(0).toString(16)).slice(-2))
            .join(''));
        return JSON.parse(jsonPayload);
    }
    catch (error) {
        console.error('Failed to decode JWT:', error);
        return null;
    }
}
export function RoleProvider({ children }: {
    children: ReactNode;
}) {
    // This build has no accounts, so there is no roles table to consult and no
    // JWT to read a role out of: the single local user gets full rights.
    //
    // These are constants rather than state on purpose. Every robot control is
    // gated on useControlPermission → hasControlPermission(), which would stay
    // locked forever waiting on a role that never arrives.
    const role: AppRole = 'super_admin';
    const canControl = true;

    const hasRole = useCallback((_requiredRole: AppRole): boolean => true, []);
    const canManageRole = useCallback((_targetRole: AppRole): boolean => true, []);
    const hasControlPermission = useCallback((): boolean => true, []);
    const refreshRole = useCallback(async () => { }, []);

    return (<RoleContext.Provider value={{
            role,
            loading: false,
            error: null,
            hasRole,
            canManageRole,
            assignableRoles: getAssignableRoles(role),
            isAdmin: true,
            isSuperAdmin: true,
            isOperator: false,
            canControl,
            hasControlPermission,
            refreshRole,
        }}>
      {children}
    </RoleContext.Provider>);
}

export function useRole() {
    const context = useContext(RoleContext);
    if (!context) {
        throw new Error('useRole must be used within a RoleProvider');
    }
    return context;
}
// Safe hook that returns default values if not within provider
// Defaults to restrictive (false) for security
export function useRoleSafe(): RoleContextType {
    const context = useContext(RoleContext);
    return (context ?? {
        role: null,
        loading: true,
        error: null,
        hasRole: () => false,
        canManageRole: () => false,
        assignableRoles: [],
        isAdmin: false,
        isSuperAdmin: false,
        isOperator: false,
        canControl: false,
        hasControlPermission: () => false,
        refreshRole: async () => { },
    });
}
