/** Body order in Unitree's g1_29dof.xml, excluding world. */
export const PART_NAMES = [
  'pelvis',
  'left_hip_pitch_link', 'left_hip_roll_link', 'left_hip_yaw_link', 'left_knee_link',
  'left_ankle_pitch_link', 'left_ankle_roll_link',
  'right_hip_pitch_link', 'right_hip_roll_link', 'right_hip_yaw_link', 'right_knee_link',
  'right_ankle_pitch_link', 'right_ankle_roll_link',
  'waist_yaw_link', 'waist_roll_link', 'torso_link',
  'left_shoulder_pitch_link', 'left_shoulder_roll_link', 'left_shoulder_yaw_link', 'left_elbow_link',
  'left_wrist_roll_link', 'left_wrist_pitch_link', 'left_wrist_yaw_link',
  'right_shoulder_pitch_link', 'right_shoulder_roll_link', 'right_shoulder_yaw_link', 'right_elbow_link',
  'right_wrist_roll_link', 'right_wrist_pitch_link', 'right_wrist_yaw_link',
] as const

export const JOINTS = 29
export const RAD = Math.PI / 180
export const DT = 0.001
export const LEFT_FOOT = PART_NAMES.indexOf('left_ankle_roll_link')
export const RIGHT_FOOT = PART_NAMES.indexOf('right_ankle_roll_link')
export const TORSO = PART_NAMES.indexOf('torso_link')

// Each pose is (x,y,z,qx,qy,qz,qw) in Three.js axes. Angles in radians.
export const CHANNEL = {
  x: 0, y: 1, z: 2, verticalSpeed: 3, pitch: 4, pitchSpeed: 5, contacts: 6,
  angularMomentum: 7, forwardSpeed: 8, clearance: 9, torsoPitch: 10,
  torque: 11, angle: 11 + JOINTS, pose: 11 + 2 * JOINTS,
} as const
export const STRIDE = CHANNEL.pose + PART_NAMES.length * 7

export const unwrap = (prev: number, a: number) => prev + Math.atan2(Math.sin(a - prev), Math.cos(a - prev))
