import "./urdfDom";
import { Group, Matrix4, Mesh, Vector3 } from "three";
import { afterEach, expect, it, vi } from "vitest";
import { BridgeTimeout } from "../src/bridge";
import { loadRobot } from "../src/assets";
import { GoalValidator, ikResult } from "../src/ik";
import { IkPreview } from "../src/ikPreview";
import { MeasuredRobot, TransformTree } from "../src/transforms";

const group = { name: "arm", joints: ["hinge"], tip: "tip", links: ["tip"] };
const solved = (position: number) => ({ error_code: { val: 1 }, solution: { joint_state: {
  name: ["hinge", "grip"], position: new Float64Array([position, 42]),
} } });

function harness() {
  vi.useFakeTimers({ toFake: ["performance", "setTimeout", "clearTimeout"] });
  const replies: { resolve: (response: unknown) => void; reject: (error: Error) => void }[] = [];
  const callService = vi.fn<(id: number, request: unknown, signal: AbortSignal) => Promise<unknown>>(
    () => new Promise((resolve, reject) => replies.push({ resolve, reject })),
  );
  const validator = new GoalValidator({ callService }, vi.fn());
  let revision = 0;
  let drag: object | undefined;
  const target = (x: number, id = 4, seed = () => new Map([["hinge", 0.1]])) => {
    const snapshot = ++revision;
    const gesture = drag;
    validator.update({ serviceId: id, group, frame: "base", link: "tip", revision: snapshot,
      tcpPose: new Matrix4().makeTranslation(x + 0.1, 0, 0), linkPose: new Matrix4().makeTranslation(x, 0, 0),
      current: () => snapshot === revision, previewDuringDrag: gesture ? () => drag === gesture : undefined, seed });
  };
  return { callService, replies, validator, target, supersede: () => revision++,
    startDrag: () => { drag = {}; }, endDrag: () => { drag = undefined; } };
}

afterEach(() => vi.useRealTimers());

it("checks joint targets directly and drops collision feedback for superseded edits", async () => {
  const { callService, replies, validator } = harness();
  const old = new Map([["hinge", 0.1]]);
  const latest = new Map([["hinge", 0.6]]);
  validator.update({ serviceId: 8, group, revision: 1, positions: old, current: () => true });
  validator.update({ serviceId: 8, group, revision: 2, positions: latest, current: () => true });
  replies[0]!.resolve({ valid: true });
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.accepted).toBeUndefined();
  expect(callService.mock.lastCall).toEqual([8, { group_name: "arm", robot_state: {
    is_diff: true, joint_state: { name: ["hinge"], position: [0.6] },
  } }, expect.any(AbortSignal)]);
  replies[1]!.resolve({ valid: false });
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.status).toEqual({ state: "failed", message: "Joint goal is in collision" });
  validator.update({ serviceId: 8, group, revision: 3, positions: old, current: () => true });
  replies[2]!.resolve({ valid: true });
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted).toEqual({ joints: old });
  validator.dispose();
});

it("keeps one collision-aware request in flight and sends only the latest edit with the last accepted seed", async () => {
  const { callService, replies, target, validator } = harness();
  target(1);
  expect(callService).toHaveBeenCalledWith(4, { ik_request: expect.objectContaining({
    group_name: "arm", ik_link_name: "tip", avoid_collisions: true,
    pose_stamped: { header: { frame_id: "base", stamp: { sec: 0, nanosec: 0 } },
      pose: { position: { x: 1, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
    robot_state: { is_diff: true, joint_state: { name: ["hinge"], position: [0.1] } },
  }) }, expect.any(AbortSignal));
  replies[0]!.resolve(solved(0.25));
  await vi.advanceTimersByTimeAsync(0);
  const accepted = validator.accepted;
  expect(accepted?.tcpPose?.elements[12]).toBe(1.1);
  expect(validator.status?.state).toBe("valid");

  target(2);
  await vi.advanceTimersByTimeAsync(119);
  expect(callService).toHaveBeenCalledTimes(1);
  await vi.advanceTimersByTimeAsync(1);
  target(3);
  target(4);
  await vi.advanceTimersByTimeAsync(200);
  expect(callService).toHaveBeenCalledTimes(2);
  replies[1]!.resolve(solved(0.5));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted).toBe(accepted);
  expect(validator.status?.state).toBe("pending");
  expect(callService).toHaveBeenCalledTimes(3);
  expect(callService.mock.lastCall?.[1]).toEqual({ ik_request: expect.objectContaining({
    pose_stamped: expect.objectContaining({ pose: expect.objectContaining({ position: { x: 4, y: 0, z: 0 } }) }),
    robot_state: { is_diff: true, joint_state: { name: ["hinge"], position: [0.25] } },
  }) });
  replies[2]!.resolve(solved(0.75));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted?.joints).toEqual(new Map([["hinge", 0.75]]));
  expect(validator.accepted?.tcpPose?.elements[12]).toBe(4.1);
  validator.dispose();
});

it("holds the accepted pose through failures and clears it across selection or TCP changes", async () => {
  const { callService, replies, target, validator, supersede } = harness();
  target(1);
  replies[0]!.resolve(solved(0.1));
  await vi.advanceTimersByTimeAsync(120);
  const initial = validator.accepted;
  target(2);
  replies[1]!.resolve({ error_code: { val: -31 } });
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.status?.state).toBe("failed");
  expect(validator.accepted).toBe(initial);

  target(3);
  replies[2]!.reject(new BridgeTimeout("bridge deadline"));
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.status).toEqual({ state: "timeout", message: "IK service response timed out" });
  expect(validator.accepted).toBe(initial);

  target(4);
  supersede(); // The pointer edit can happen before the viewport's next frame.
  replies[3]!.resolve(solved(2));
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.accepted).toBe(initial);

  target(5);
  validator.clear();
  target(1, 7, () => new Map([["hinge", -0.2]]));
  await vi.advanceTimersByTimeAsync(200);
  expect(callService).toHaveBeenCalledTimes(5);
  expect(validator.accepted).toBeUndefined();
  replies[4]!.resolve(solved(3));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted).toBeUndefined();
  expect(callService.mock.lastCall).toEqual([7, { ik_request: expect.objectContaining({
    robot_state: { is_diff: true, joint_state: { name: ["hinge"], position: [-0.2] } },
  }) }, expect.any(AbortSignal)]);
  replies[5]!.resolve({ error_code: { val: -6 } });
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.status).toEqual({ state: "timeout", message: "MoveIt IK timed out" });
});

it("advances the preview during continuous dragging while validation stays pending for the latest edit", async () => {
  const { callService, replies, target, validator, startDrag, endDrag } = harness();
  startDrag();
  target(1);
  target(2);
  replies[0]!.resolve(solved(0.4));
  await vi.advanceTimersByTimeAsync(120);
  const sample = validator.accepted;
  expect(sample?.tcpPose?.elements[12]).toBe(1.1);
  expect(validator.status?.state).toBe("pending");
  expect(callService.mock.lastCall?.[1]).toEqual({ ik_request: expect.objectContaining({
    robot_state: { is_diff: true, joint_state: { name: ["hinge"], position: [0.4] } },
  }) });

  target(3);
  replies[1]!.resolve({ error_code: { val: -31 } });
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.accepted).toBe(sample);
  expect(validator.status?.state).toBe("pending");

  endDrag();
  replies[2]!.resolve(solved(0.75));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted?.tcpPose?.elements[12]).toBe(3.1);
  expect(validator.status?.state).toBe("valid");
});

it("discards old drag samples, including replies superseded before release or a selection change", async () => {
  const { replies, target, validator, startDrag, endDrag } = harness();
  startDrag();
  target(1);
  target(2);
  await vi.advanceTimersByTimeAsync(251);
  replies[0]!.resolve(solved(0.4));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted).toBeUndefined();

  target(3);
  endDrag();
  replies[1]!.resolve(solved(0.5));
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.accepted).toBeUndefined();
  expect(validator.status?.state).toBe("pending");
  replies[2]!.resolve(solved(0.6));
  await vi.advanceTimersByTimeAsync(120);
  expect(validator.accepted?.tcpPose?.elements[12]).toBe(3.1);

  startDrag();
  target(4);
  validator.clear();
  target(5, 7);
  replies[3]!.resolve(solved(0.7));
  await vi.advanceTimersByTimeAsync(0);
  expect(validator.accepted).toBeUndefined();
  validator.dispose();
});

it("rejects a success reply with missing, nonfinite or duplicate active joint values", () => {
  expect(ikResult(solved(1), ["hinge", "missing"])).toMatchObject({ state: "failed" });
  expect(ikResult(solved(NaN), group.joints)).toMatchObject({ state: "failed" });
  expect(ikResult({ error_code: { val: 1 }, solution: { joint_state: {
    name: ["hinge", "hinge"], position: [1, 2],
  } } }, group.joints)).toMatchObject({ state: "failed" });
});

it("renders solved motion and chained mimics on a clone while preserving a measured non-group joint", async () => {
  const link = '<link name="tip"><visual><geometry><box size="1 1 1"/></geometry></visual></link>';
  const joint = (name: string, child: string, mimic = "") => `<joint name="${name}" type="prismatic">
    <parent link="base"/><child link="${child}"/><axis xyz="1 0 0"/><limit lower="-1" upper="1"/>${mimic}</joint>`;
  const xml = '<robot name="arm"><link name="base"/>' + link +
    '<link name="finger"/><link name="copy"/><link name="tool"/>' + joint("drive", "tip") + joint("grip", "tool") +
    joint("mimic", "finger", '<mimic joint="drive" multiplier="-1" offset="0.1"/>') +
    joint("chain", "copy", '<mimic joint="mimic" multiplier="2" offset="0.2"/>') + '</robot>';
  const { robot } = await loadRobot(xml, vi.fn());
  const model = new MeasuredRobot(robot);
  const tree = new TransformTree();
  const edge = (frame_id: string, child_frame_id: string, x: number, z = 0, w = 1) => ({
    header: { frame_id }, child_frame_id, transform: { translation: { x, y: 0, z: 0 }, rotation: { x: 0, y: 0, z, w } },
  });
  tree.update([edge("world", "base", 2, 1, 0), edge("base", "tip", 0.1), edge("base", "tool", 0.4)], false);
  model.place(tree, "world", "");
  const scene = new Group();
  const preview = new IkPreview(robot, new Map([["drive", 0.3]]), scene);
  const x = (name: string) => preview.robot.links[name]!.getWorldPosition(new Vector3()).x;
  expect(x("tip")).toBeCloseTo(1.7);
  expect(x("finger")).toBeCloseTo(2.2);
  expect(x("copy")).toBeCloseTo(2.2);
  expect(x("tool")).toBeCloseTo(1.6);
  expect(robot.links.tip!.getWorldPosition(new Vector3()).x).toBeCloseTo(1.9);

  tree.update([edge("base", "tool", 0.6)], false);
  model.place(tree, "world", "");
  preview.update(new Map([["drive", 0.5]]));
  expect(x("tip")).toBeCloseTo(1.5);
  expect(x("tool")).toBeCloseTo(1.4);
  const mesh = robot.getObjectsByProperty("isMesh", true)[0] as Mesh;
  const geometryDisposed = vi.fn();
  mesh.geometry.addEventListener("dispose", geometryDisposed);
  const ghost = preview.robot.getObjectsByProperty("isMesh", true)[0] as Mesh;
  expect(ghost.material).toMatchObject({ transparent: true, depthWrite: false });
  expect(ghost.material).not.toBe(mesh.material);
  preview.dispose();
  expect(scene.children).toHaveLength(0);
  expect(geometryDisposed).not.toHaveBeenCalled();
});
