import { ServiceType } from '@/types/RobotActionTypes';

export interface ServiceOptions {
  typeKey: ServiceType;
  request?: any;
  callback?: (result: any) => void;
  failedCallback?: (error?: string) => void;
  // When set, overrides the default service name resolved from `typeKey`.
  // Used to route a typeKey to a robot-specific ROS service (e.g. K1's `change_mode`).
  serviceNameOverride?: string;
}
