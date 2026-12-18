import "./urdfDom";
import { parse } from "@foxglove/rosmsg";
import { MessageWriter } from "@foxglove/rosmsg2-serialization";
import { BinaryOpcode, type Service } from "@foxglove/ws-protocol";
import { afterEach, expect, it, vi } from "vitest";
import { discoverMoveIt } from "../src/interfaces";
import { MoveItDiscovery } from "../src/moveit";
import { selectMoveIt } from "../src/moveitSettings";
import { connect, fixture } from "./socket";

const service = (id: number, name: string, type: string): Service =>
  ({ id, name, type, requestSchema: "string name", responseSchema: "bool ok" });
const ik = service(1, "/arm/solve", "moveit_msgs/srv/GetPositionIK");
const plan = service(2, "/arm/path", "moveit_msgs/srv/GetMotionPlan");
const parameters = service(3, "/arm/planner/get_parameters", "rcl_interfaces/srv/GetParameters");
const execute = "/arm/run/_action/";
const actions = [
  service(4, execute + "send_goal", "moveit_msgs/action/ExecuteTrajectory_SendGoal"),
  service(5, execute + "get_result", "moveit_msgs/action/ExecuteTrajectory_GetResult"),
  service(6, execute + "cancel_goal", "action_msgs/srv/CancelGoal"),
];
const channel = (id: number, topic: string, schemaName = "std_msgs/msg/String", schema = "string data") =>
  ({ id, topic, schemaName, schema, encoding: "cdr" });
const feedback = channel(7, execute + "feedback", "moveit_msgs/action/ExecuteTrajectory_FeedbackMessage");
const status = channel(8, execute + "status", "action_msgs/msg/GoalStatusArray");
const urdf = channel(9, "/arm/robot_description");
const srdf = channel(10, "/arm/robot_description_semantic");
const joints = channel(11, "/arm/joint_states", "sensor_msgs/msg/JointState", "string[] name\nfloat64[] position");
const model = `<robot name="arm"><link name="root"/><link name="tip"/>
  <joint name="axis" type="revolute"><parent link="root"/><child link="tip"/></joint></robot>`;
const semantic = '<robot name="arm"><group name="arm"><chain base_link="root" tip_link="tip"/></group></robot>';

function message(id: number, schema: string, data: unknown) {
  const encoded = new MessageWriter(parse(schema, { ros2: true })).writeMessage(data);
  const bytes = new Uint8Array(13 + encoded.length);
  bytes[0] = BinaryOpcode.MESSAGE_DATA;
  new DataView(bytes.buffer).setUint32(1, id, true);
  bytes.set(encoded, 13);
  return bytes.buffer;
}

function setup() {
  vi.useFakeTimers();
  const { bridge, socket } = fixture();
  const discovery = new MoveItDiscovery(bridge, vi.fn());
  const stop = bridge.subscribe(() => discovery.sync(bridge.getSnapshot()));
  connect(socket);
  function graph(services: Service[], removed: Service[] = []) {
    socket.receive({
      op: "connectionGraphUpdate", publishedTopics: [], subscribedTopics: [], removedTopics: [],
      advertisedServices: services.map(({ name }) => ({ name, providerIds: ["/arm/planner"] })),
      removedServices: removed.map((s) => s.name),
    });
  }
  function send(c: typeof urdf, value: unknown) {
    const subscriptions = socket.sent.flatMap((entry) => typeof entry === "string" ?
      (JSON.parse(entry).subscriptions ?? []) : []).filter((sub) => sub.channelId === c.id);
    socket.receive(message(subscriptions.at(-1).id, c.schema, value));
    return subscriptions.length;
  }
  function cleanup() {
    stop();
    discovery.dispose();
    bridge.stop();
  }
  return { bridge, socket, discovery, graph, send, cleanup };
}

afterEach(() => vi.useRealTimers());

it("uses advertised types, graph ownership and complete typed actions independently of endpoint names", () => {
  const { bridge, socket, discovery, cleanup } = setup();
  try {
    const lookalike = service(12, "/scene/compute_ik", "std_srvs/srv/Trigger");
    const servers = [ik, plan, parameters, ...actions];
    const snapshot = () => discoverMoveIt(bridge.getSnapshot());
    socket.receive({ op: "advertise", channels: [status] });
    expect(snapshot()).toEqual([]);
    socket.receive({ op: "advertise", channels: [feedback] });
    expect(snapshot()[0]).toMatchObject({ node: "/arm/move_group", ik: undefined, plan: undefined });
    socket.receive({ op: "advertiseServices", services: [...servers, lookalike] });
    expect(snapshot()).toHaveLength(1);
    expect(snapshot()[0]).toMatchObject({ node: "/arm/move_group", ik, plan, execution: "/arm/run" });
    socket.receive({ op: "connectionGraphUpdate", subscribedTopics: [], removedTopics: [], removedServices: [],
      publishedTopics: [feedback, status].map((c) => ({ name: c.topic, publisherIds: ["/arm/planner"] })),
      advertisedServices: servers.map((s) => ({ name: s.name, providerIds: ["/arm/planner"] })) });
    expect(snapshot()[0]).toMatchObject({ node: "/arm/planner", parameters, execution: "/arm/run" });
    expect(discoverMoveIt({ ...bridge.getSnapshot(), includeHidden: false })[0]?.execution).toBeUndefined();
    socket.receive({ op: "connectionGraphUpdate", subscribedTopics: [], removedTopics: [], removedServices: [],
      publishedTopics: [{ name: status.topic, publisherIds: ["/other_node"] }], advertisedServices: [] });
    expect(snapshot()[0]?.execution).toBeUndefined();
    socket.receive({ op: "unadvertise", channelIds: [status.id] });
    expect(snapshot()[0]?.execution).toBeUndefined();
    expect(snapshot()[0]?.ik).toEqual(ik);
    socket.receive({ op: "advertise", channels: [{ ...status, schemaName: "std_msgs/msg/String" }] });
    expect(snapshot()[0]?.execution).toBeUndefined();
    socket.receive({ op: "advertiseServices", services: [{ ...plan, requestSchema: undefined }] });
    expect(snapshot()[0]?.plan).toBeUndefined();
    expect(selectMoveIt(discovery.report([]), {}, "robot", discovery.report([])[0]?.id)).toEqual({});
  } finally {
    cleanup();
  }
});

it("cancels outstanding reads on graph withdrawal and ignores old replies after a restart", async () => {
  const { bridge, socket, discovery, graph, cleanup } = setup();
  try {
    const pending: { signal: AbortSignal; resolve: (value: unknown) => void }[] = [];
    const calls = vi.spyOn(bridge, "callService").mockImplementation((_id, _request, signal) =>
      new Promise((resolve) => pending.push({ signal: signal!, resolve })));
    const servers = [ik, plan, parameters];
    socket.receive({ op: "advertiseServices", services: servers });
    graph(servers);
    const oldId = discovery.report([])[0]!.id;
    await vi.advanceTimersByTimeAsync(110);
    expect(calls).toHaveBeenCalledTimes(2);
    graph([], servers);
    expect(pending.every((p) => p.signal.aborted)).toBe(true);
    expect(discovery.report([])).toEqual([]);
    expect(bridge.getSnapshot().services).toHaveLength(3);
    calls.mockImplementation(async (_id, request) => {
      const key = (request as { names: string[] }).names[0];
      return { values: [{ type: 4, string_value: key === "robot_description" ? model :
        key === "robot_description_semantic" ? semantic : "kdl" }] };
    });
    graph(servers);
    await vi.advanceTimersByTimeAsync(110);
    const next = discovery.report([])[0]!;
    expect(next.id).not.toBe(oldId);
    expect(next.groups[0]).toMatchObject({ tip: "tip", solver: "kdl", missingJoints: ["axis"] });
    for (const read of pending) read.resolve({ values: [] });
    await vi.advanceTimersByTimeAsync(1);
    expect(discovery.report([])).toEqual([next]);
    expect(selectMoveIt([next], { id: oldId, link: "tip" })).toEqual({});
    socket.onclose?.({ reason: "gone" });
    expect(discovery.report([])).toEqual([]);
  } finally {
    cleanup();
  }
});

it("shares topic descriptions, resolves selections without parameters and expires stale or invalid joint positions", async () => {
  const { bridge, socket, discovery, send, cleanup } = setup();
  try {
    vi.spyOn(bridge, "getParameters").mockRejectedValue(new Error("Filtered"));
    socket.receive({ op: "advertise", channels: [urdf, srdf, joints] });
    const visual = vi.fn();
    const stop = bridge.listen(bridge.getSnapshot().channels[0]!, visual, vi.fn());
    expect(send(urdf, { data: model })).toBe(1);
    socket.receive({ op: "advertiseServices", services: [ik, plan] });
    send(srdf, { data: semantic });
    stop();
    send(joints, { name: ["other"], position: [1] });
    await vi.advanceTimersByTimeAsync(500);
    const group = () => discovery.report([])[0]!.groups[0]!;
    expect(group()).toMatchObject({ tip: "tip", missingJoints: ["axis"], solver: undefined });
    send(joints, { name: ["axis"], position: [0] });
    await vi.advanceTimersByTimeAsync(500);
    expect(group().missingJoints).toEqual([]);
    await vi.advanceTimersByTimeAsync(2100);
    expect(group().missingJoints).toEqual(["axis"]);
    send(joints, { name: ["axis"], position: [0] });
    send(joints, { name: ["axis"], position: [NaN] });
    await vi.advanceTimersByTimeAsync(500);
    expect(group().missingJoints).toEqual(["axis"]);
    expect(send(urdf, { data: model })).toBe(1);
    expect(visual).toHaveBeenCalledOnce();
    send(srdf, { data: "<bad/>" });
    await vi.advanceTimersByTimeAsync(10);
    expect(discovery.report([])[0]?.issue).toContain("SRDF");
    send(srdf, { data: semantic.replace('name="arm"><chain', 'name="changed"><chain') });
    await vi.advanceTimersByTimeAsync(10);
    expect(group().name).toBe("changed");
  } finally {
    cleanup();
  }
});
