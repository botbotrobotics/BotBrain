import { RobotProfile } from '../types';

/**
 * Unitree Go2-W — the wheeled-legged Go2.
 *
 * Same chassis family and the same BotBrain payload as the Go2, so the ROS
 * interface is identical: go2w_pkg publishes exactly the same topics as
 * go2_pkg (battery, imu/data, imu_temp, joint_states, motor_temp, odom) and
 * the perception/navigation topics come from the shared packages either way.
 *
 * The differences are all in what the robot can be *asked* to do — see
 * hiddenActions below.
 */
export const Go2WR1Profile: RobotProfile = {
  id: 'go2w-r1',
  name: 'Go2-W',
  manufacturer: 'Unitree',
  model: 'Go2-W',
  description:
    'Unitree Go2-W wheeled-legged quadruped: the Go2 platform with driven wheels in place of feet, for higher sustained speed on flat ground.',
  imageUrl: '/images/robots/go2w-r1.png',
  urdfPath: '/robot-models/go2w/robot.urdf',

  capabilities: {
    hasCamera: true,
    hasLidar: true,
    hasArm: false,
    hasGripper: false,
    hasSpeaker: true,
    hasMicrophone: true,
    hasIMU: true,
    hasGPS: false,
    hasOdometry: true,
    // Kinematic limits are not published by go2w_pkg; these mirror the Go2
    // entry and are descriptive only (nothing in the app reads them).
    maxLinearVelocity: 3.5, // m/s
    maxAngularVelocity: 2.0, // rad/s
    batteryCapacity: 8000, // mAh
    // What the `mode` service actually accepts (go2w_pkg/src/robot.cpp).
    supportedModes: ['stand_up', 'stand_down', 'balance_stand', 'damp'],
  },

  dimensions: {
    length: 0.70, // meters
    width: 0.31, // meters — wider than the Go2: the wheels sit outboard
    height: 0.42, // meters — base_link is held at 0.416 m by go2w_pkg
    weight: 19.5, // kg, summed from robot.urdf (includes the BotBrain payload)
    wheelbase: 0.45, // meters
  },

  // Identical to the Go2: both robots run the same BotBrain, and go2w_pkg
  // publishes the same set as go2_pkg.
  topics: {
    velocity: 'cmd_vel_joy',
    velocityNipple: 'cmd_vel_nipple',
    temperature: 'imu_temp',
    battery: 'battery',
    laserScan: 'scan',
    odometry: 'odom',
    listener: 'listener',
    map: 'map',
    jointStates: 'joint_states',
    camera: 'compressed_camera',
    sportModeState: 'lf/sportmodestate',
    robotStatus: 'robot_status',
    goalPose: 'goal_pose',
    cancelGoal: 'cancel_goal',
    diagnostics: 'diagnostic_stats',
    backCamera: 'compressed_back_camera',
    rgbdFront: 'rgbd_image/compressed0',
    rgbdBack: 'rgbd_image/compressed1',
    gasSensor: 'gas_sensor',
    envSensor: 'env_sensor',
    motorTemp: 'motor_temp',
  },

  // go2w_pkg creates only: current_mode, emergency_stop, light_control, mode,
  // speed_level. `pose` and `obstacle_avoidance` are NOT among them, unlike
  // go2_pkg — the names are kept here (they are the stack's conventional ones,
  // and what a future go2w_pkg would use) but every action that calls them is
  // listed in hiddenActions, so nothing reaches a service that isn't there.
  // The remaining entries are served by other packages and work on both robots.
  services: {
    prompt: 'rosa_prompt',
    antiCollision: 'obstacle_avoidance',
    light: 'light_control',
    stop: 'emergency_stop',
    pose: 'pose',
    mode: 'mode',
    talk: 'talk',
    isPathValid: 'is_path_valid',
  },

  defaultSettings: {
    linearSpeed: 1.0,
    angularSpeed: 0.5,
    cameraQuality: 'high',
    diagnosticsEnabled: true,
  },

  customActions: [
    {
      id: 'stand',
      name: 'Stand',
      icon: 'ArrowUp',
      service: 'mode',
      request: { mode: 'stand_up' },
    },
    {
      id: 'balance',
      name: 'Balance Mode',
      icon: 'Activity',
      service: 'mode',
      request: { mode: 'balance_stand' },
    },
  ],

  // Two reasons stack up here:
  //
  // 1. Safety — the BotBrain payload is too large/heavy for the sport gestures,
  //    exactly as on the Go2: dance, hello, stretch.
  // 2. Not implemented on this robot — go2w_pkg has no `pose` service
  //    (poseOn/poseOff) and no `obstacle_avoidance` service
  //    (antiCollisionOn/antiCollisionOff), and its `mode` handler rejects
  //    anything outside stand_up/stand_down/balance_stand/damp, which rules out
  //    sit and rise_sit. A wheeled Go2 cannot sit on its haunches anyway.
  hiddenActions: [
    'dance',
    'hello',
    'stretch',
    'sit',
    'riseSit',
    'poseOn',
    'poseOff',
    'antiCollisionOn',
    'antiCollisionOff',
  ],
};
