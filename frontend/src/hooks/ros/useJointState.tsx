'use client';

import useRosTopic from './useRosTopic';
import { JointState } from '@/interfaces/ros/JointState';

const DEFAULT_JOINT_STATE: JointState = {
  header: { frame_id: '', seq: 0, stamp: { nanosec: 0, sec: 0 } },
  name: [],
  position: [],
  velocity: [],
  effort: [],
};

export default function useJointState(useDummy: boolean = false): JointState {
  return useRosTopic<JointState>('jointStates') ?? DEFAULT_JOINT_STATE;
}
