import "./urdfDom";
import { parse } from "@foxglove/rosmsg";
import { MessageWriter } from "@foxglove/rosmsg2-serialization";
import { BinaryOpcode } from "@foxglove/ws-protocol";
import { Mesh, MeshStandardMaterial, Scene, Vector3 } from "three";
import { afterEach, expect, it, vi } from "vitest";
import { createModelOpacity, disposeObject, loadRobot } from "../src/assets";
import { GoalSession } from "../src/goal";
import { ACCEPTED_COLOR, PLANNED_COLOR } from "../src/ikPreview";
import { discoverTopics, LiveModels, type SceneReport } from "../src/models";
import { MoveItDiscovery } from "../src/moveit";
import { DEFAULT_PLANNING } from "../src/planning";
import { connectionUrl, readSettings, VIEW_DEFAULTS } from "../src/settings";
import { MeasuredRobot, TransformTree } from "../src/transforms";
import { connect, fixture } from "./socket";

const source = "/arm/robot_description";
const channel = { id: 8, topic: source, encoding: "cdr", schemaName: "std_msgs/msg/String", schema: "string data" };
const box = '<visual><geometry><box size="1 2 3"/></geometry><material name="red"/></visual>';
const xml = (name: string, visual = box) => '<robot name="' + name + '">' +
  '<material name="red"><color rgba="1 0 0 0.4"/></material><link name="world">' + visual + '</link></robot>';
const mesh = '<visual><geometry><mesh filename="package://example/part.stl" scale="2 3 4"/></geometry></visual>';
const writer = new MessageWriter(parse(channel.schema, { ros2: true }));
function description(id: number, data: string) {
  const message = writer.writeMessage({ data });
  const bytes = new Uint8Array(13 + message.byteLength);
  bytes[0] = BinaryOpcode.MESSAGE_DATA;
  new DataView(bytes.buffer).setUint32(1, id, true);
  bytes.set(message, 13);
  return bytes.buffer;
}
function tf(parent: string, child: string, x: number, angle = 0) {
  return {
    header: { frame_id: parent }, child_frame_id: child,
    transform: {
      translation: { x, y: 0, z: 0 },
      rotation: { x: 0, y: 0, z: Math.sin(angle / 2), w: Math.cos(angle / 2) },
    },
  };
}

afterEach(() => vi.useRealTimers());

it("restores original material properties after fading a masked, opaque visual", () => {
  const material = new MeshStandardMaterial({ alphaTest: 0.4 });
  const model = new Mesh(undefined, material);
  const setOpacity = createModelOpacity(model);
  setOpacity(0.25);
  expect(material).toMatchObject({ opacity: 0.25, alphaTest: 0.1, transparent: true, depthWrite: false });
  setOpacity(0.5);
  expect(material.opacity).toBe(0.5);
  setOpacity(1);
  expect(material).toMatchObject({ opacity: 1, alphaTest: 0.4, transparent: false, depthWrite: true });
  disposeObject(model);
});

it("resolves glTF sidecars relative to the package mesh and releases object URLs", async () => {
  const revoked = vi.spyOn(URL, "revokeObjectURL");
  try {
    const gltf = {
      asset: { version: "2.0" },
      buffers: [{ uri: "part.bin", byteLength: 36 }],
      images: [{ uri: "../textures/paint.png" }],
      bufferViews: [{ buffer: 0, byteLength: 36 }],
      accessors: [{ bufferView: 0, componentType: 5126, count: 3, type: "VEC3", min: [0, 0, 0], max: [1, 1, 0] }],
      meshes: [{ primitives: [{ attributes: { POSITION: 0 } }] }],
      nodes: [{ mesh: 0 }], scenes: [{ nodes: [0] }], scene: 0,
    };
    const fetch = vi.fn(async (uri: string) => {
      if (uri.endsWith(".gltf")) return new TextEncoder().encode(JSON.stringify(gltf));
      return new Uint8Array(new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]).buffer);
    });
    const { robot, errors } = await loadRobot(xml("gltf", mesh.replace("part.stl", "models/part.gltf")), fetch);
    expect(errors).toEqual([]);
    expect(fetch.mock.calls.flat()).toEqual(["package://example/models/part.gltf",
      "package://example/models/part.bin", "package://example/textures/paint.png"]);
    expect(robot.getObjectByProperty("isMesh", true)).toBeInstanceOf(Mesh);
    expect(revoked).toHaveBeenCalledTimes(2);
    disposeObject(robot);
  } finally {
    revoked.mockRestore();
  }
});

it("restores unique sources, manual remaps, visibility, frame and TF settings", () => {
  const saved = readSettings({
    frame: "cell",
    models: [{ source }, { source, visible: false, prefix: "a_" }, { source: "/remapped" },
      { source: "/arm/node.custom.urdf" }, { source: "invalid" }, null],
  });
  expect(saved.models).toEqual([
    { source, visible: false, prefix: "a_", opacity: 100 },
    { source: "/remapped", visible: true, prefix: "", opacity: 100 },
    { source: "/arm/node.custom.urdf", visible: true, prefix: "", opacity: 100 },
  ]);
  expect(readSettings(saved)).toEqual(saved);
  expect(readSettings(undefined)).toEqual({ frame: "world", ...VIEW_DEFAULTS, models: [] });
  expect(connectionUrl({ host: "::1", port: 8765 })).toBe("ws://[::1]:8765");
});

it("uses measured rotations, inverse transforms, and fixed origins without inventing moving joints", async () => {
  const { robot } = await loadRobot('<robot name="arm"><link name="root"/><link name="tip"/><link name="tool"/>' +
    '<joint name="hinge" type="continuous"><parent link="root"/><child link="tip"/></joint>' +
    '<joint name="adapter" type="fixed"><parent link="tip"/><child link="tool"/><origin xyz="1 0 0"/></joint></robot>', vi.fn());
  const model = new MeasuredRobot(robot);
  const tree = new TransformTree();
  expect(model.place(tree, "world", "a_")).toEqual(["a_root"]);
  expect(robot.visible).toBe(false);
  tree.update([tf("/world", "a_root", 3, Math.PI / 2)], true);
  expect(model.place(tree, "world", "a_")).toEqual(["a_tip"]);
  expect(robot.joints.hinge!.visible).toBe(false);
  tree.update([tf("a_root", "a_tip", 2)], false);
  expect(model.place(tree, "world", "a_")).toEqual([]);
  const position = (name: string) => robot.links[name]!.getWorldPosition(new Vector3());
  expect(position("tool").distanceTo(new Vector3(3, 3, 0))).toBeLessThan(1e-8);
  tree.update([tf("world", "a_tool", 6)], false);
  model.place(tree, "world", "a_");
  expect(position("tool").distanceTo(new Vector3(6, 0, 0))).toBeLessThan(1e-8);
  model.place(tree, "a_tip", "a_");
  expect(position("root").x).toBeCloseTo(-2);
  expect(position("tool").distanceTo(new Vector3(-2, -3, 0))).toBeLessThan(1e-8);
  tree.dynamic.clear();
  expect(model.place(tree, "world", "a_")).toEqual(["a_tip"]);
  disposeObject(robot);
});

it("parses visual materials and scaled STL, and reports missing assets without dropping adjacent geometry", async () => {
  const stl = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid t\n";
  const fetch = vi.fn(async (uri: string) => {
    if (uri.endsWith("bad.dae")) throw new Error("Missing");
    return new TextEncoder().encode(stl);
  });
  const { robot, errors } = await loadRobot(xml("test", box + mesh + mesh.replace("part.stl", "bad.dae")), fetch);
  expect(fetch).toHaveBeenCalledWith("package://example/part.stl");
  expect(errors).toEqual(["package://example/bad.dae — Missing"]);
  const primitive = robot.children[0]!.children[0] as Mesh;
  expect(primitive.material).toMatchObject({ opacity: 0.4, transparent: true, color: { r: 1, g: 0, b: 0 } });
  expect(robot.children[1]!.scale.toArray()).toEqual([2, 3, 4]);
  expect((robot.children[1]!.children[0] as Mesh).geometry.attributes.position!.count).toBe(3);
  const dispose = vi.spyOn(primitive.geometry, "dispose");
  disposeObject(robot);
  expect(dispose).toHaveBeenCalledOnce();
  await expect(loadRobot("<robot", fetch)).rejects.toThrow("URDF");
});

it("discovers late topics and replaces, withdraws, and restores exactly one selected scene object", async () => {
  const { bridge, socket } = fixture();
  const scene = new Scene();
  const settings = readSettings({ models: [{ source }] });
  const report = vi.fn<(value: SceneReport) => void>();
  const models = new LiveModels(bridge, settings, scene, vi.fn(), report);
  try {
    connect(socket);
    expect(scene.children).toHaveLength(0);
    socket.receive({ op: "advertise", channels: [
      channel, { ...channel, id: 9, topic: "/robot_description" },
      { ...channel, id: 10, topic: "/custom" }, { ...channel, id: 11, topic: "/other/robot_description", schemaName: "wrong" },
      { ...channel, id: 12, topic: "/arm/state_publisher.robot_description" },
    ] });
    expect(discoverTopics(bridge.getSnapshot())).toEqual([source, "/robot_description"]);
    const id = socket.lastCommand().subscriptions[0].id;
    socket.receive(description(id, xml("first")));
    await vi.waitFor(() => expect(models.robot(source)?.robotName).toBe("first"));
    models.sync(readSettings({ frame: "", models: [{ source }] }));
    models.update();
    expect(report).toHaveBeenLastCalledWith(expect.objectContaining({
      models: { [source]: { message: "first · 1 links", issues: [], placed: true } },
    }));
    const first = models.robot(source)!;
    const mesh = first.getObjectByProperty("isMesh", true) as Mesh;
    models.sync(readSettings({ models: [{ source, opacity: 50 }] }));
    models.update();
    expect(models.robot(source)).toBe(first);
    expect(mesh.material).toMatchObject({ opacity: 0.2, transparent: true, depthWrite: false });
    models.sync(readSettings({ models: [{ source, opacity: 0 }] }));
    models.update();
    expect(first.visible).toBe(false);
    models.sync(readSettings({ models: [{ source, opacity: 100 }] }));
    models.update();
    expect(first.visible).toBe(true);
    expect(mesh.material).toMatchObject({ opacity: 0.4, transparent: true, depthWrite: false });
    socket.receive({ op: "advertise", channels: [channel] });
    socket.receive(description(id, xml("first")));
    expect(models.robot(source)).toBe(first);
    socket.receive(description(id, xml("changed")));
    await vi.waitFor(() => expect(models.robot(source)?.robotName).toBe("changed"));
    expect(scene.children).toHaveLength(1);
    models.sync(readSettings({ models: [{ source, visible: false }] }));
    models.update();
    expect(scene.children[0]!.visible).toBe(false);
    socket.receive({ op: "unadvertise", channelIds: [8] });
    expect(scene.children).toHaveLength(0);
    expect(socket.lastCommand()).toEqual({ op: "unsubscribe", subscriptionIds: [id] });
    socket.receive({ op: "advertise", channels: [{ ...channel, id: 13 }] });
    const next = socket.lastCommand().subscriptions[0].id;
    socket.receive(description(next, xml("returned")));
    socket.receive(description(id, xml("stale")));
    await vi.waitFor(() => expect(models.robot(source)?.robotName).toBe("returned"));
    expect(scene.children).toHaveLength(1);
    models.sync(readSettings(undefined));
    expect(scene.children).toHaveLength(0);
  } finally {
    models.dispose();
    bridge.stop();
  }
});

it("resolves tool0 descendants for a selected flange and updates them when the tool changes parent", async () => {
  const { bridge, socket } = fixture();
  connect(socket);
  const receive = new Map<string, (message: unknown) => void>();
  const listen = bridge.listen.bind(bridge);
  vi.spyOn(bridge, "listen").mockImplementation((stream, handler, failed) => {
    if (!stream.topic.startsWith("/tf")) return listen(stream, handler, failed);
    receive.set(stream.topic, handler);
    return () => receive.delete(stream.topic);
  });
  const models = new LiveModels(bridge, readSettings({ models: [{ source, prefix: "arm_" }] }),
    new Scene(), vi.fn(), vi.fn());
  try {
    socket.receive({ op: "advertise", channels: [
      channel,
      { ...channel, id: 9, topic: "/tf", schemaName: "tf2_msgs/msg/TFMessage" },
      { ...channel, id: 10, topic: "/tf_static", schemaName: "tf2_msgs/msg/TFMessage" },
    ] });
    socket.receive(description(socket.lastCommand().subscriptions[0].id,
      '<robot name="arm"><link name="base"/><link name="flange"/><link name="tool0"/>' +
      '<joint name="wrist" type="continuous"><parent link="base"/><child link="flange"/></joint>' +
      '<joint name="adapter" type="fixed"><parent link="flange"/><child link="tool0"/></joint></robot>'));
    await vi.waitFor(() => expect(models.robot(source)).toBeDefined());
    receive.get("/tf_static")!({ transforms: [
      tf("world", "arm_base", 1, Math.PI / 2), tf("arm_flange", "arm_tool0", 0.3),
      tf("arm_tool0", "connector", 0.1), tf("world", "tray", 2),
      tf("isolated", "unrelated", 0),
    ] });
    receive.get("/tf")!({ transforms: [
      tf("arm_base", "arm_flange", 2), tf("connector", "tool", 0), tf("tool", "probe", 0.2),
    ] });
    models.update();
    const attached = models.measure(source, "flange", "tool0");
    expect(new Vector3().setFromMatrixPosition(attached.current!).distanceTo(new Vector3(1, 2, 0))).toBeLessThan(1e-8);
    expect(attached.descendants.has("arm_tool0")).toBe(true);
    expect(new Vector3().setFromMatrixPosition(attached.descendants.get("probe")!).x).toBeCloseTo(0.6);
    expect(attached.references.has("tray")).toBe(true);
    expect(attached.references.has("unrelated")).toBe(false);

    receive.get("/tf")!({ transforms: [tf("tray", "tool", 0)] });
    const returned = models.measure(source, "flange", "tool0");
    expect([...returned.descendants.keys()]).toEqual(["arm_tool0", "connector"]);
    expect(returned.references.has("probe")).toBe(true);
  } finally {
    models.dispose();
    bridge.stop();
  }
});

it("previews external visuals on their robot links and updates attachments during paused playback", async () => {
  const { bridge, socket } = fixture();
  connect(socket);
  const external = "/rgt/robot_description";
  const settings = readSettings({ models: [{ source, prefix: "arm_" }, { source: external, prefix: "cell_" }] });
  const scene = new Scene();
  const receive = new Map<string, (message: unknown) => void>();
  vi.spyOn(bridge, "listen").mockImplementation((stream, handler) => {
    receive.set(stream.topic, handler);
    return () => { receive.delete(stream.topic); };
  });
  const joints = ["elbow", "wrist"];
  const positionJoints = joints.map((name) => ({ name, type: "continuous" as const }));
  const measured = () => new Map(joints.map((name) => [name, 0]));
  const kinematics = vi.spyOn(MoveItDiscovery.prototype, "kinematics").mockReturnValue({
    group: { name: "arm", joints, positionJoints, links: ["tip"], tip: "tip" },
    root: "base", continuous: new Set(joints), node: "/arm/move_group", serviceId: 3,
    validity: { id: 5, name: "/arm/validity", type: "moveit_msgs/srv/GetStateValidity" },
    plan: { id: 4, name: "/arm/plan", type: "moveit_msgs/srv/GetMotionPlan" }, seed: measured, measured,
  });
  vi.spyOn(bridge, "callService").mockImplementation(async (id) => {
    if (id === 5) return { valid: true };
    if (id === 3) return {
      error_code: { val: 1 }, solution: { joint_state: { name: joints, position: [0, Math.PI / 2] } },
    };
    return {
      motion_plan_response: {
        error_code: { val: 1 },
        trajectory_start: { joint_state: { name: joints, position: [0, 0] } },
        trajectory: { joint_trajectory: { joint_names: joints, points: [
          { positions: [0, Math.PI], time_from_start: { sec: 2, nanosec: 0 } },
        ] } },
      },
    };
  });
  const models = new LiveModels(bridge, settings, scene, vi.fn(), vi.fn());
  try {
    socket.receive({ op: "advertise", channels: [
      channel, { ...channel, id: 9, topic: external },
      { ...channel, id: 10, topic: "/tf", schemaName: "tf2_msgs/msg/TFMessage" },
      { ...channel, id: 11, topic: "/tf_static", schemaName: "tf2_msgs/msg/TFMessage" },
    ] });
    receive.get(source)!({ data: `<robot name="arm"><link name="base"/><link name="forearm"/><link name="tip"/>
      <joint name="elbow" type="continuous"><parent link="base"/><child link="forearm"/>
        <origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint>
      <joint name="wrist" type="continuous"><parent link="forearm"/><child link="tip"/>
        <origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint></robot>` });
    receive.get(external)!({ data: `<robot name="cell"><link name="root"/>
      <link name="camera">${box}</link><link name="tool">${box}</link><link name="finger">${box}</link>
      <link name="tray">${box}</link>
      <joint name="camera" type="fixed"><parent link="root"/><child link="camera"/></joint>
      <joint name="tool" type="fixed"><parent link="root"/><child link="tool"/></joint>
      <joint name="finger" type="fixed"><parent link="tool"/><child link="finger"/><origin xyz="0.25 0 0"/></joint>
      <joint name="tray" type="fixed"><parent link="root"/><child link="tray"/></joint></robot>` });
    receive.get("/tf_static")!({ transforms: [
      tf("world", "arm_base", 1), tf("world", "cell_root", 0), tf("arm_base", "cell_tray", 10),
      tf("arm_forearm", "cell_camera", 0.5), tf("arm_tip", "connector", 0.25),
    ] });
    receive.get("/tf")!({ transforms: [
      tf("arm_base", "arm_forearm", 1), tf("arm_forearm", "arm_tip", 1), tf("connector", "cell_tool", 0.25),
    ] });
    await vi.waitFor(() => expect(models.robot(external)).toBeDefined());
    const goal = new GoalSession("tip", "world", vi.fn());
    const redraw = () => {
      models.update();
      models.updateGoal(goal, source, "/arm", "arm", () => undefined, DEFAULT_PLANNING);
    };
    const cell = models.robot(external)!;
    const meshFor = (link: string) => cell.links[link]!.getObjectByProperty("isMesh", true) as Mesh;
    const previewMeshes = (link: string) => (scene.getObjectsByProperty("isMesh", true) as Mesh[])
      .filter((mesh) => mesh.geometry === meshFor(link).geometry && mesh !== meshFor(link));
    const expectPreview = (link: string, color: number, x: number, y: number) => {
      const copies = previewMeshes(link);
      expect(copies).toHaveLength(1);
      const copy = copies[0]!;
      expect((copy.material as MeshStandardMaterial).color.getHex()).toBe(color);
      expect(copy.getWorldPosition(new Vector3()).distanceTo(new Vector3(x, y, 0))).toBeLessThan(1e-8);
      return copy;
    };
    await vi.waitFor(() => {
      redraw();
      expect(scene.children).toHaveLength(3);
    });
    expectPreview("camera", ACCEPTED_COLOR, 2.5, 0);
    expectPreview("tool", ACCEPTED_COLOR, 3, 0.5);
    expectPreview("finger", ACCEPTED_COLOR, 3, 0.75);
    expect(previewMeshes("tray")).toHaveLength(0);
    expect(meshFor("tool").getWorldPosition(new Vector3()).x).toBeCloseTo(3.5);

    goal.setMode("joints");
    goal.observeJoints(measured());
    goal.editJoint(positionJoints[1]!, 180);
    await vi.waitFor(() => {
      redraw();
      expectPreview("tool", ACCEPTED_COLOR, 2.5, 0);
    });

    await models.motion.request();
    const plan = models.motion.plan;
    expect(plan).toBeDefined();
    models.motion.seek(1);
    redraw();
    const toolCopy = expectPreview("tool", PLANNED_COLOR, 3, 0.5);
    models.motion.seek(2);
    redraw();
    expect(expectPreview("tool", PLANNED_COLOR, 2.5, 0)).toBe(toolCopy);

    const geometryDisposed = vi.fn();
    toolCopy.geometry.addEventListener("dispose", geometryDisposed);
    receive.get("/tf")!({ transforms: [tf("cell_tray", "cell_tool", 0)] });
    redraw();
    expect(previewMeshes("tool")).toHaveLength(0);
    expect(previewMeshes("finger")).toHaveLength(0);
    expectPreview("camera", PLANNED_COLOR, 2.5, 0);
    expect(meshFor("tool").getWorldPosition(new Vector3()).x).toBeCloseTo(11);
    expect(geometryDisposed).not.toHaveBeenCalled();
    expect(models.motion.plan).toBe(plan);
    expect(models.motion.elapsed).toBe(2);

    receive.get("/tf")!({ transforms: [tf("connector", "cell_tool", 0.25)] });
    redraw();
    expectPreview("tool", PLANNED_COLOR, 2.5, 0);
    models.sync(readSettings({ models: [{ source, prefix: "arm_" }, { source: external, visible: false }] }));
    redraw();
    expect(previewMeshes("tool")).toHaveLength(0);
    expect(previewMeshes("camera")).toHaveLength(0);
  } finally {
    models.dispose();
    bridge.stop();
    kinematics.mockRestore();
  }
});

it("ignores a late mesh reply after a newer description has loaded", async () => {
  const { bridge, socket } = fixture();
  connect(socket);
  const scene = new Scene();
  const models = new LiveModels(bridge, readSettings({ models: [{ source }] }), scene, vi.fn(), vi.fn());
  let release!: () => void;
  const pending = new Promise<Uint8Array>((_, reject) => { release = () => reject(new Error("Late")); });
  const fetch = vi.spyOn(bridge, "fetchAsset").mockReturnValue(pending);
  try {
    socket.receive({ op: "advertise", channels: [channel] });
    const id = socket.lastCommand().subscriptions[0].id;
    socket.receive(description(id, xml("old", mesh)));
    await vi.waitFor(() => expect(fetch).toHaveBeenCalledOnce());
    socket.receive(description(id, xml("new")));
    await vi.waitFor(() => expect(models.robot(source)?.robotName).toBe("new"));
    release();
    await new Promise((resolve) => setTimeout(resolve, 0));
    expect(scene.children).toEqual([models.robot(source)]);
    expect(models.robot(source)?.robotName).toBe("new");
  } finally {
    models.dispose();
    bridge.stop();
  }
});

it("refreshes remapped parameter sources, handles absence and stops polling on removal", async () => {
  vi.useFakeTimers();
  const { bridge, socket } = fixture();
  connect(socket);
  const name = "/test/node.custom.urdf";
  const get = vi.spyOn(bridge, "getParameters")
    .mockResolvedValueOnce([{ name, value: xml("first") }])
    .mockResolvedValueOnce([])
    .mockResolvedValue([{ name, value: xml("second") }]);
  const scene = new Scene();
  const models = new LiveModels(bridge, readSettings({ models: [{ source: name }] }), scene, vi.fn(), vi.fn());
  try {
    await vi.advanceTimersByTimeAsync(0);
    expect(get).toHaveBeenCalledWith([name]);
    expect(models.robot(name)?.robotName).toBe("first");
    await vi.advanceTimersByTimeAsync(5000);
    expect(scene.children).toHaveLength(0);
    await vi.advanceTimersByTimeAsync(5000);
    expect(models.robot(name)?.robotName).toBe("second");
    models.sync(readSettings(undefined));
    await vi.advanceTimersByTimeAsync(10000);
    expect(get).toHaveBeenCalledTimes(3);
  } finally {
    models.dispose();
    bridge.stop();
  }
});

it("rechecks publisher loss when a ROS bridge retains the channel and sends an empty graph delta", async () => {
  vi.useFakeTimers();
  const { bridge, socket } = fixture();
  const scene = new Scene();
  const models = new LiveModels(bridge, readSettings({ models: [{ source }] }), scene, vi.fn(), vi.fn());
  const graph = (published: boolean) => socket.receive({
    op: "connectionGraphUpdate", removedServices: [], removedTopics: [], advertisedServices: [], subscribedTopics: [],
    publishedTopics: published ? [{ name: source, publisherIds: ["/state_publisher"] }] : [],
  });
  try {
    connect(socket);
    graph(false); // An uninitialized graph must not mask later advertisements.
    expect(bridge.getSnapshot().publishedTopics).toBeUndefined();
    graph(true);
    socket.receive({ op: "advertise", channels: [channel] });
    socket.receive(description(socket.lastCommand().subscriptions[0].id, xml("present")));
    await vi.advanceTimersByTimeAsync(0);
    expect(scene.children).toHaveLength(1);
    graph(false);
    await vi.advanceTimersByTimeAsync(500);
    expect(socket.lastCommand().op).toBe("subscribeConnectionGraph");
    socket.receive({ op: "connectionGraphUpdate", removedTopics: [], subscribedTopics: [], advertisedServices: [],
      publishedTopics: [{ name: "/rosout", publisherIds: ["/state_publisher"] }] });
    expect(bridge.getSnapshot().channels).toHaveLength(1);
    expect(discoverTopics(bridge.getSnapshot())).toEqual([]);
    expect(scene.children).toHaveLength(0);
    graph(true);
    socket.receive(description(socket.lastCommand().subscriptions[0].id, xml("restored")));
    await vi.advanceTimersByTimeAsync(0);
    expect(models.robot(source)?.robotName).toBe("restored");
    expect(scene.children).toHaveLength(1);
    socket.onclose?.({ reason: "Test disconnect" });
    expect(scene.children).toHaveLength(0);
  } finally {
    models.dispose();
    bridge.stop();
  }
});
