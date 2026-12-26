import { Input } from "./types.ts";

/**
 * Foxglove User Script:
 * - Input: geometry_msgs/PoseStamped topic
 * - Output: roll/pitch/yaw (radians)
 *
 * Update INPUT_TOPIC to the PoseStamped topic you want to convert.
 */
export const inputs = ["/slam/trajectory/T_map_robot"];
export const output = "/foxglove_script/pose_stamped_rpy";

type Output = {
  header: {
    stamp: { sec: number; nsec: number };
    frame_id: string;
  };
  roll: number;
  pitch: number;
  yaw: number;
};

export default function script(event: Input<"/slam/trajectory/T_map_robot">): Output {
  const q = event.message.pose.orientation;

  // Roll (x-axis rotation)
  const sinrCosp = 2.0 * (q.w * q.x + q.y * q.z);
  const cosrCosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const roll = Math.atan2(sinrCosp, cosrCosp);

  // Pitch (y-axis rotation)
  const sinp = 2.0 * (q.w * q.y - q.z * q.x);
  const clampedSinp = Math.max(-1.0, Math.min(1.0, sinp));
  const pitch = Math.asin(clampedSinp);

  // Yaw (z-axis rotation)
  const sinyCosp = 2.0 * (q.w * q.z + q.x * q.y);
  const cosyCosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const yaw = Math.atan2(sinyCosp, cosyCosp);

  return {
    header: event.message.header,
    roll,
    pitch,
    yaw,
  };
}
