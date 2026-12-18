import { Euler, Matrix4, Vector3 } from "three";
import { expect, it, vi } from "vitest";
import { GoalSession, poseMatrix } from "../src/goal";
import { goalSettings } from "../src/goalSettings";
import { TransformTree } from "../src/transforms";

function expectPose(actual: Matrix4 | undefined, expected: Matrix4) {
  expect(actual).toBeDefined();
  expected.elements.forEach((value, i) => expect(actual!.elements[i]).toBeCloseTo(value, 10));
}

it("freezes the goal, resets to new measurements, and preserves exact numeric input independently of snapping", () => {
  const goal = new GoalSession("flange", "world", vi.fn());
  const current = new Matrix4().makeRotationX(0.3).setPosition(1, 2, 3);
  const sample = { current, descendants: new Map() };
  goal.observe(sample);
  const initial = current.clone();
  current.setPosition(4, 5, 6);
  goal.observe(sample);
  expectPose(goal.pose, initial);
  goal.edit("axes", "tool");
  goal.edit("translationSnap", 0.1);
  goal.edit("rotationSnap", 15);
  goal.edit("xyz", [-0.123456, 0.234, 0.435]);
  goal.edit("rpy", [21, 90, -45]);
  goal.edit("xyz", [NaN, 0, 0]);
  goal.edit("rpy", [undefined, 0, 1]);
  goal.edit("rotationSnap", -1);
  expect(goal.rotationSnap).toBe(15);
  expect(goalSettings(goal).fields?.rpy?.value).toEqual([21, 90, -45]);
  expectPose(goal.linkPose, new Matrix4().makeRotationZ(-Math.PI / 4)
    .multiply(new Matrix4().makeRotationY(Math.PI / 2))
    .multiply(new Matrix4().makeRotationX(21 * Math.PI / 180)).setPosition(-0.123456, 0.234, 0.435));
  goal.reset();
  goal.observe(sample);
  expectPose(goal.pose, current);
  goal.observe({ descendants: new Map(), issue: "Waiting for TF" });
  expect(goal.linkPose).toBeUndefined();
  goal.observe(sample);
  expectPose(goal.pose, current);
});

it("converts a rigid TCP goal on a rotated base and reinitializes whenever the offset changes", () => {
  const goal = new GoalSession("flange", "world", vi.fn());
  const base = new Matrix4().makeRotationZ(Math.PI / 2).setPosition(1, 2, 0);
  const current = base.clone().multiply(new Matrix4().makeTranslation(0.3, 0, 1));
  const sample = { current, descendants: new Map() };
  goal.observe(sample);
  goal.edit("tcp", "offset");
  goal.edit("offsetXYZ", [0.2, 0, 0]);
  goal.edit("offsetRPY", [0, 90, 0]);
  goal.observe(sample);
  expectPose(goal.pose, new Matrix4().makeRotationFromEuler(new Euler(0, Math.PI / 2, Math.PI / 2, "ZYX"))
    .setPosition(1, 2.5, 1));
  expectPose(goal.linkPose, current);
  goal.edit("rpy", [0, 0, 0]);
  goal.edit("xyz", [4, 5, 6]);
  expectPose(goal.linkPose, new Matrix4().makeRotationY(-Math.PI / 2).setPosition(4, 5, 5.8));
  expect(goalSettings(goal).fields?.linkXYZ?.readonly).toBe(true);
  goal.edit("offsetXYZ", [0, 0.2, 0]);
  goal.observe(sample);
  expectPose(goal.linkPose, current);
  goal.edit("tcp", "link");
  goal.observe(sample);
  expectPose(goal.pose, current);
});

it("only offers fixed descendants and invalidates a TCP if a dynamic transform takes over", () => {
  const tree = new TransformTree();
  const edge = (parent: string, child: string, yaw = 0) => ({
    header: { frame_id: parent }, child_frame_id: child,
    transform: { translation: { x: 1, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
  });
  tree.update([edge("world", "arm_tip"), edge("arm_tip", "hook", Math.PI / 2),
    edge("hook", "probe"), edge("world", "other"), edge("grinder", "bit")], true);
  tree.update([edge("hook", "grinder")], false);
  const goal = new GoalSession("tip", "world", vi.fn());
  const sample = () => goal.observe({ current: new Matrix4(), descendants: tree.fixedDescendants("arm_tip") });
  sample();
  expect(goal.frames).toEqual(["hook", "probe"]);
  goal.edit("tcp", "tf:bit");
  expect(goal.tcp).toBe("link");
  goal.edit("tcp", "tf:probe");
  sample();
  expectPose(goal.pose, new Matrix4().makeRotationZ(Math.PI / 2).setPosition(1, 1, 0));
  goal.edit("xyz", [2, 3, 4]);
  const requested = poseMatrix(goal.values!);
  expectPose(goal.linkPose!.clone().multiply(tree.fixedDescendants("arm_tip").get("probe")!), requested);
  tree.update([edge("other", "hook")], false);
  sample();
  expect(goal.frames).toEqual([]);
  expect(goal.linkPose).toBeUndefined();
  expect(goal.issue).toContain("probe");
  tree.dynamic.delete("hook");
  sample();
  expect(new Vector3().setFromMatrixPosition(goal.pose!).x).toBeCloseTo(1);
  expectPose(goal.linkPose, new Matrix4());
});
