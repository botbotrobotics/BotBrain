/**
 * Role types and utilities for the IAM system
 */

// Role enum matching the database enum
export type AppRole = 'super_admin' | 'admin' | 'operator';

// User role record from the database
export interface UserRole {
  id: string;
  user_id: string;
  role: AppRole;
  can_control: boolean;
  assigned_by: string | null;
  created_at: string;
  updated_at: string;
}

// User invitation record from the database
export interface UserInvitation {
  id: string;
  email: string;
  role: AppRole;
  invited_by: string;
  token: string;
  expires_at: string;
  accepted_at: string | null;
  created_at: string;
}

// Combined user data with role for admin views
export interface UserWithRole {
  id: string;
  email: string;
  name: string | null;
  avatar_url: string | null;
  role: AppRole;
  can_control: boolean;
  created_at: string;
  last_sign_in_at: string | null;
}

// Role hierarchy - higher number = more permissions
export const ROLE_HIERARCHY: Record<AppRole, number> = {
  super_admin: 3,
  admin: 2,
  operator: 1,
};

// Human-readable role labels
export const ROLE_LABELS: Record<AppRole, string> = {
  super_admin: 'Super Admin',
  admin: 'Admin',
  operator: 'Operator',
};

// Role descriptions for tooltips/help text
export const ROLE_DESCRIPTIONS: Record<AppRole, string> = {
  super_admin: 'Full access including managing other admins',
  admin: 'Can manage operators and access most features',
  operator: 'Basic access to robot control',
};

// Role colors for badges
export const ROLE_COLORS: Record<AppRole, { bg: string; text: string; border: string }> = {
  super_admin: {
    bg: 'bg-purple-100 dark:bg-purple-900/30',
    text: 'text-purple-700 dark:text-purple-300',
    border: 'border-purple-200 dark:border-purple-700',
  },
  admin: {
    bg: 'bg-blue-100 dark:bg-blue-900/30',
    text: 'text-blue-700 dark:text-blue-300',
    border: 'border-blue-200 dark:border-blue-700',
  },
  operator: {
    bg: 'bg-gray-100 dark:bg-gray-800',
    text: 'text-gray-700 dark:text-gray-300',
    border: 'border-gray-200 dark:border-gray-600',
  },
};

// All roles in order of hierarchy (highest first)
export const ALL_ROLES: AppRole[] = ['super_admin', 'admin', 'operator'];

// Roles that can be assigned by admins (not super_admin)
export const ADMIN_ASSIGNABLE_ROLES: AppRole[] = ['operator'];

// Roles that can be assigned by super_admins
export const SUPER_ADMIN_ASSIGNABLE_ROLES: AppRole[] = ['super_admin', 'admin', 'operator'];

/**
 * Check if a role has at least the required permission level
 */
export function hasRolePermission(userRole: AppRole | null, requiredRole: AppRole): boolean {
  if (!userRole) return false;
  return ROLE_HIERARCHY[userRole] >= ROLE_HIERARCHY[requiredRole];
}

/**
 * Check if a user can manage another user's role
 */
export function canManageRole(managerRole: AppRole | null, targetRole: AppRole): boolean {
  if (!managerRole) return false;
  if (managerRole === 'super_admin') return true;
  if (managerRole === 'admin') return targetRole === 'operator';
  return false;
}

/**
 * Get roles that a manager can assign
 */
export function getAssignableRoles(managerRole: AppRole | null): AppRole[] {
  if (!managerRole) return [];
  if (managerRole === 'super_admin') return SUPER_ADMIN_ASSIGNABLE_ROLES;
  if (managerRole === 'admin') return ADMIN_ASSIGNABLE_ROLES;
  return [];
}
