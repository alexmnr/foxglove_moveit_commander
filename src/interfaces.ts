import type { Channel, Service } from "@foxglove/ws-protocol";
import { canCallCdr, topic, type BridgeState } from "./bridge";

export type MoveItEndpoints = {
  node: string;
  namespace: string;
  ik?: Service;
  validity?: Service;
  plan?: Service;
  queryPlanners?: Service;
  execution?: string;
  action?: ExecutionEndpoints;
  parameters?: Service;
  urdf?: Channel;
  srdf?: Channel;
  jointStates?: Channel;
};

export type ExecutionEndpoints = {
  base: string;
  sendGoal: Service;
  getResult: Service;
  feedback: Channel;
  status: Channel;
  stopTopic?: string;
};

const IK = "moveit_msgs/srv/GetPositionIK";
const VALIDITY = "moveit_msgs/srv/GetStateValidity";
const PLAN = "moveit_msgs/srv/GetMotionPlan";
const QUERY_PLANNERS = "moveit_msgs/srv/QueryPlannerInterfaces";
const EXECUTE = "moveit_msgs/action/ExecuteTrajectory";
const MOVE = "moveit_msgs/action/MoveGroup";

function namespaceOf(path: string) {
  return path.slice(0, path.lastIndexOf("/"));
}

// A graph provider identifies the actual node, including renamed move_groups
// and remapped service names. Without a graph, fall back to the ROS namespace.
export function discoverMoveIt(state: BridgeState): MoveItEndpoints[] {
  if (state.status !== "connected") return [];
  const byNode = new Map<string, Service[]>();
  const candidates = new Set<string>();
  const cdr = state.info?.capabilities.includes("services") && state.info.supportedEncodings?.includes("cdr");
  for (const service of state.services) {
    const { type, name } = service;
    const action = name.match(/^(.+)\/_action\/(send_goal|get_result|cancel_goal)$/);
    if (type !== IK && type !== PLAN && type !== VALIDITY && type !== QUERY_PLANNERS && type !== "rcl_interfaces/srv/GetParameters" &&
        !(action && (type.startsWith(EXECUTE + "_") || type.startsWith(MOVE + "_") ||
          type === "action_msgs/srv/CancelGoal"))) continue;
    const providers = state.serviceProviders?.get(name);
    // A withdrawn server can linger in the bridge's service schema list.
    // Multiple providers for the same ROS service cannot be routed reliably.
    if (state.serviceProviders && providers?.length !== 1) continue;
    const node = providers?.[0] ?? (type === "rcl_interfaces/srv/GetParameters" ? namespaceOf(name) :
      namespaceOf(action?.[1] ?? name) + "/move_group");
    if (type === IK || type === PLAN || type === EXECUTE + "_SendGoal" || type === EXECUTE + "_GetResult" ||
        type === MOVE + "_SendGoal" || type === MOVE + "_GetResult") candidates.add(node);
    const services = byNode.get(node) ?? [];
    services.push(service);
    byNode.set(node, services);
  }

  // Feedback may appear before the service schemas. Generic status and
  // cancellation types alone don't identify a MoveIt action.
  for (const channel of state.channels) {
    if (channel.schemaName !== EXECUTE + "_FeedbackMessage" && channel.schemaName !== MOVE + "_FeedbackMessage") continue;
    const base = channel.topic.match(/^(.+)\/_action\/feedback$/)?.[1];
    const publishers = state.publishedTopics?.get(channel.topic);
    if (!base || (state.publishedTopics && publishers?.length !== 1)) continue;
    candidates.add(publishers?.[0] ?? namespaceOf(base) + "/move_group");
  }
  const result: MoveItEndpoints[] = [];
  for (const node of candidates) {
    const services = byNode.get(node) ?? [];
    const namespace = namespaceOf(node);
    const find = (type: string, name?: string) => cdr ? services.find((service) =>
      service.type === type && (!name || name === service.name) && canCallCdr(service)) : undefined;
    const actionTopic = (name: string, type: string) => {
      const channel = topic(state, name, type);
      const publishers = state.publishedTopics?.get(name);
      if ((!publishers || (publishers.length === 1 && publishers[0] === node)) &&
          channel?.encoding === "cdr" && (!channel.schemaEncoding || channel.schemaEncoding === "ros2msg")) return channel;
    };
    const goal = find(EXECUTE + "_SendGoal");
    const base = goal?.name.match(/^(.+)\/_action\/send_goal$/)?.[1];
    let action: ExecutionEndpoints | undefined;
    if (goal && base && state.includeHidden !== false) {
      const getResult = find(EXECUTE + "_GetResult", base + "/_action/get_result");
      const feedback = actionTopic(base + "/_action/feedback", EXECUTE + "_FeedbackMessage");
      const status = actionTopic(base + "/_action/status", "action_msgs/msg/GoalStatusArray");
      const stopTopic = namespace + "/trajectory_execution_event";
      const subscribers = state.subscribedTopics?.get(stopTopic);
      if (getResult && feedback && status) {
        action = { base, sendGoal: goal, getResult, feedback, status,
          stopTopic: state.info?.capabilities.includes("clientPublish") &&
            subscribers?.length === 1 && subscribers[0] === node ? stopTopic : undefined };
      }
    }
    result.push({
      node, namespace, ik: find(IK), validity: find(VALIDITY), plan: find(PLAN), queryPlanners: find(QUERY_PLANNERS),
      execution: action?.base, action,
      parameters: find("rcl_interfaces/srv/GetParameters", node + "/get_parameters"),
      urdf: topic(state, namespace + "/robot_description", "std_msgs/msg/String"),
      srdf: topic(state, namespace + "/robot_description_semantic", "std_msgs/msg/String"),
      jointStates: topic(state, namespace + "/joint_states", "sensor_msgs/msg/JointState") ??
        topic(state, "/joint_states", "sensor_msgs/msg/JointState"),
    });
  }
  return result.sort((a, b) => a.node.localeCompare(b.node));
}
