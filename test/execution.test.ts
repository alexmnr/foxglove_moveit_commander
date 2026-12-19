import { expect, it, vi } from "vitest";
import { MotionExecution } from "../src/execution";
import type { Plan } from "../src/planning";
import { connect, fixture } from "./socket";

const node = "/arm/move_group";
const base = "/arm/execute_trajectory/_action/";
const stop = "/arm/trajectory_execution_event";
const services = ["SendGoal", "GetResult"].map((name, i) => ({
  id: i + 10, name: base + (i === 0 ? "send_goal" : "get_result"),
  type: "moveit_msgs/action/ExecuteTrajectory_" + name, requestSchema: "string data", responseSchema: "string data",
}));
const channels = [
  { id: 5, topic: base + "feedback", schemaName: "moveit_msgs/action/ExecuteTrajectory_FeedbackMessage" },
  { id: 6, topic: base + "status", schemaName: "action_msgs/msg/GoalStatusArray" },
].map((channel) => ({ ...channel, encoding: "cdr", schema: "string data" }));

const plan: Plan = {
  startState: {}, trajectory: { joint_trajectory: { joint_names: ["axis"], points: [] } },
  start: new Map(), monitored: [], times: [], duration: 0,
};

function setup() {
  vi.useFakeTimers();
  const { bridge, sockets } = fixture();
  const execution = new MotionExecution(() => {});
  const incoming = new Map<number, (message: unknown) => void>();
  vi.spyOn(bridge, "listen").mockImplementation((channel, receive) => {
    incoming.set(channel.id, receive);
    return () => { incoming.delete(channel.id); };
  });
  const calls: { id: number; request: unknown; respond: (value: unknown) => void; fail: (error: Error) => void }[] = [];
  vi.spyOn(bridge, "callService").mockImplementation((id, request, signal) => new Promise((respond, fail) => {
    const abort = () => fail(new Error("aborted"));
    signal?.addEventListener("abort", abort, { once: true });
    calls.push({ id, request, respond, fail });
  }));
  execution.connect(bridge);
  execution.select(node);
  function advertise() {
    const socket = sockets.at(-1)!;
    connect(socket, ["clientPublish", "services", "connectionGraph"]);
    socket.receive({ op: "advertise", channels });
    socket.receive({ op: "advertiseServices", services });
    socket.receive({ op: "connectionGraphUpdate",
      publishedTopics: channels.map(({ topic }) => ({ name: topic, publisherIds: [node] })),
      subscribedTopics: [{ name: stop, subscriberIds: [node] }],
      advertisedServices: services.map(({ name }) => ({ name, providerIds: [node] })), removedTopics: [] });
    return socket;
  }
  function cleanup() {
    execution.dispose();
    bridge.stop();
    vi.useRealTimers();
  }
  return { bridge, execution, calls, incoming, advertise, cleanup };
}

it("tracks only its UUID, blocks duplicate submission, and scopes Stop to the selected instance", async () => {
  const { execution, calls, incoming, advertise, cleanup } = setup();
  try {
    const socket = advertise();
    expect(socket.lastCommand()).toMatchObject({ op: "advertise", channels: [{ topic: stop, encoding: "cdr" }] });
    await vi.advanceTimersByTimeAsync(751);
    execution.execute(() => plan);
    execution.execute(() => plan);
    expect(calls).toHaveLength(1);
    const { goal_id } = calls[0]!.request as { goal_id: { uuid: Uint8Array } };
    expect(goal_id.uuid).toHaveLength(16);
    calls[0]!.respond({ accepted: true });
    await Promise.resolve();
    expect(calls[1]).toMatchObject({ id: 11, request: { goal_id } });
    incoming.get(5)?.({ goal_id: { uuid: new Uint8Array(16) }, state: "foreign" });
    expect(execution.state.canStop).toBe(false);
    incoming.get(5)?.({ goal_id, state: "MONITOR" });
    expect(execution.state.canStop).toBe(true);
    execution.select("/other/move_group");
    const sent = socket.sent.length;
    execution.stop();
    expect(socket.sent).toHaveLength(sent);
    execution.select(node);
    execution.stop();
    expect(socket.sent).toHaveLength(sent + 1);
    const packet = socket.sent.at(-1) as ArrayBuffer;
    expect(new TextDecoder().decode(packet)).toContain("stop");
    expect(execution.state.message).toContain("waiting for the action result");
    calls[1]!.respond({ status: 6, error_code: { val: -7 } });
    await Promise.resolve();
    expect(execution.state.message).toBe("Execution stopped");
    execution.select("/other/move_group");
    expect(execution.state.message).toBeUndefined();
  } finally {
    cleanup();
  }
});

it("reports explicit rejection and reattaches to uncertain execution without resending a goal", async () => {
  const { bridge, execution, calls, advertise, cleanup } = setup();
  try {
    advertise();
    await vi.advanceTimersByTimeAsync(751);
    execution.execute(() => plan);
    calls[0]!.respond({ accepted: false });
    await Promise.resolve();
    expect(execution.state.message).toContain("rejected");
    execution.execute(() => plan);
    const { goal_id } = calls[1]!.request as { goal_id: unknown };
    bridge.stop();
    expect(execution.state.message).toContain("outcome unknown");
    expect(execution.state.canExecute).toBe(false);
    bridge.start();
    advertise();
    await vi.advanceTimersByTimeAsync(751);
    expect(calls.filter(({ id }) => id === 10)).toHaveLength(2);
    expect(calls.at(-1)).toMatchObject({ id: 11, request: { goal_id } });
    calls.at(-1)!.respond({ status: 4, error_code: { val: 1 } });
    await Promise.resolve();
    expect(execution.state.message).toBe("Execution succeeded");
  } finally {
    cleanup();
  }
});
