import { RobotProfile, RobotProfileRegistry, RobotProfileId } from './types';
import { Go2R1Profile } from './profiles/go2-r1';
import { Go2WR1Profile } from './profiles/go2w-r1';
import { TitaR1Profile } from './profiles/tita-r1';
import { G1R1Profile } from './profiles/g1-r1';

// Registry of all available robot profiles
export const robotProfiles: RobotProfileRegistry = {
  'Go2-R1': Go2R1Profile,
  'Go2W-R1': Go2WR1Profile,
  'Tita-R1': TitaR1Profile,
  'G1-R1': G1R1Profile,
};

// Helper function to get a robot profile by ID
export function getRobotProfile(profileId: string): RobotProfile | undefined {
  return robotProfiles[profileId];
}

// True when the profile disables an action for safety (e.g. Go2 gestures with
// the BotBrain payload mounted). Used by pickers AND execution guards.
export function isActionHidden(
  profile: RobotProfile | null | undefined,
  action: string
): boolean {
  return !!profile?.hiddenActions?.includes(action);
}

// Helper function to get a robot type's display name, with the stored key as fallback
export function getRobotProfileDisplayName(profileId: string | null | undefined): string {
  if (!profileId) return '';
  return robotProfiles[profileId]?.name ?? profileId;
}

// Helper function to get all available robot profiles
export function getAllRobotProfiles(): RobotProfile[] {
  return Object.values(robotProfiles);
}

// Helper function to get robot profile names for dropdown
export function getRobotProfileOptions(): Array<{ value: string; label: string; description?: string }> {
  return Object.entries(robotProfiles).map(([key, profile]) => ({
    value: key,
    label: profile.name,
    // Skip the model when it just repeats the label ("Spot - Boston Dynamics
    // Spot" → "Spot - Boston Dynamics").
    description:
      profile.model === profile.name
        ? profile.manufacturer
        : `${profile.manufacturer} ${profile.model}`,
  }));
}

// Export types
export type { RobotProfile, RobotProfileRegistry, RobotProfileId };
export * from './types';