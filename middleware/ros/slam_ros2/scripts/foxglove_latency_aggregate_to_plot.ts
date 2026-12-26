/**
 * Foxglove User Script:
 * - Input: logging_ros2_msgs/msg/LatencyAggregate
 * - Output: flattened latency values under `values.<event_identifier>`
 *
 * Edit the input topic string below to match your stream.
 */
export const inputs = ['/trajectory_fuser/latency/active_estimation'];
export const output = '/foxglove_script/latency_aggregate';

type LatencyEvent = {
  identifier?: string;
  value_ms?: number;
};

type LatencyAggregateMessage = {
  stamp?: {sec?: number; nsec?: number; nanosec?: number;};
  identifier?: string;
  events?: LatencyEvent[];
};

type ScriptEvent = {
  message?: LatencyAggregateMessage;
};

type OutputMessage = {
  stamp: {sec: number; nsec: number;}; identifier: string; values: {[key: string]: number;};
};

function sanitizeIdentifier(identifier: unknown): string {
  const value = typeof identifier === 'string' ? identifier : 'unknown';
  const sanitized = value.replace(/[^a-zA-Z0-9_]/g, '_');
  return sanitized.length > 0 ? sanitized : 'unknown';
}

export default function script(event: ScriptEvent): OutputMessage {
  const message = event.message ?? {};
  const stamp = message.stamp ?? {};

  const stampSec = typeof stamp.sec === 'number' ? stamp.sec : 0;
  const stampNsec = typeof stamp.nsec === 'number' ? stamp.nsec : typeof stamp.nanosec === 'number' ? stamp.nanosec : 0;

  const values: {[key: string]: number} = {};
  const events = Array.isArray(message.events) ? message.events : [];

  for (const latencyEvent of events) {
    if (!latencyEvent || typeof latencyEvent.value_ms !== 'number') {
      continue;
    }
    const key = sanitizeIdentifier(latencyEvent.identifier);
    values[key] = latencyEvent.value_ms;
  }

  return {
    stamp: {
      sec: stampSec,
      nsec: stampNsec,
    },
    identifier: typeof message.identifier === 'string' ? message.identifier : '',
    values,
  };
}
