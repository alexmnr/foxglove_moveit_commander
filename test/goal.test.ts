import { Euler, Matrix4, Vector3 } from "three";
import { expect, it, vi } from "vitest";
import { GoalSession, poseMatrix } from "../src/goal";
import { goalSettings } from "../src/goalSettings";
import type { PositionJoint } from "../src/semantic";
import { TransformTree } from "../src/transforms";

function expectPose(actual: Matrix4 | undefined, expected: Matrix4) {
  expect(actual).toBeDefined();
  expected.elements.forEach((value, i) => expect(actual!.elements[i]).toBeCloseTo(value, 10));
}

it("edits measured joint targets in degrees or meters and keeps position goals independent of the TCP", () => {
  const goal = new GoalSession("tip", "world", vi.fn());
  const hinge: PositionJoint = { name: "hinge", type: "revolute", lower: -Math.PI / 2, upper: Math.PI / 2 };
  const slide: PositionJoint = { name: "slide", type: "prismatic", lower: 0, upper: 0.2 };
  const fields = () => goalSettings(goal, [hinge, slide]).children?.joints?.fields;
  goal.setPose(new Matrix4().makeTranslation(1, 0, 0));
  goal.setMode("joints");
  expect(goal.linkPose).toBeUndefined();
  expect(fields()?.hinge).toMatchObject({ label: "hinge (°)", disabled: true });
  const measured = new Map([["hinge", Math.PI / 4], ["slide", 0.1]]);
  goal.observeJoints(measured);
  expect(fields()?.hinge?.value).toBeCloseTo(45);
  expect(fields()?.slide).toMatchObject({ label: "slide (m)", value: 0.1 });
  goal.editJoint(hinge, -32.5);
  goal.editJoint(slide, 0.125);
  goal.editJoint(hinge, NaN);
  goal.observeJoints(measured);
  expect(goal.jointPositions?.get("hinge")).toBeCloseTo(-32.5 * Math.PI / 180);
  expect(goal.jointPositions?.get("slide")).toBe(0.125);
  expect(measured.get("slide")).toBe(0.1);
  goal.editJoint(hinge, 95);
  expect(fields()?.hinge?.error).toBe("Outside the joint limits");
  goal.reset();
  goal.observeJoints(measured);
  expect(fields()?.hinge?.value).toBeCloseTo(45);
  goal.setMode("pose");
  expect(goal.jointPositions).toBeUndefined();
  expect(goalSettings(goal, [hinge, slide]).children?.coordinates).toBeDefined();
});

it("freezes the goal, resets to new measurements, and preserves exact numeric input independently of snapping", () => {
  const goal = new GoalSession("flange", "world", vi.fn());
  const current = new Matrix4().makeRotationX(0.3).setPosition(1, 2, 3);
  const sample = { current, descendants: new Map(), references: new Map() };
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
  expect(goalSettings(goal).children?.coordinates?.fields?.rpy?.value).toEqual([21, 90, -45]);
  expectPose(goal.linkPose, new Matrix4().makeRotationZ(-Math.PI / 4)
    .multiply(new Matrix4().makeRotationY(Math.PI / 2))
    .multiply(new Matrix4().makeRotationX(21 * Math.PI / 180)).setPosition(-0.123456, 0.234, 0.435));
  goal.reset();
  goal.observe(sample);
  expectPose(goal.pose, current);
  goal.observe({ descendants: new Map(), references: new Map(), issue: "Waiting for TF" });
  expect(goal.linkPose).toBeUndefined();
  goal.observe(sample);
  expectPose(goal.pose, current);
});

it("converts a rigid TCP goal on a rotated base and reinitializes whenever the offset changes", () => {
  const goal = new GoalSession("flange", "world", vi.fn());
  const base = new Matrix4().makeRotationZ(Math.PI / 2).setPosition(1, 2, 0);
  const current = base.clone().multiply(new Matrix4().makeTranslation(0.3, 0, 1));
  const sample = { current, descendants: new Map(), references: new Map() };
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
  expect(goalSettings(goal).children?.offset?.fields?.offsetRPY?.value).toEqual([0, 90, 0]);
  goal.edit("offsetXYZ", [0, 0.2, 0]);
  goal.observe(sample);
  expectPose(goal.linkPose, current);
  goal.edit("tcp", "link");
  goal.observe(sample);
  expectPose(goal.pose, current);
});

it("offers newly attached tools and withdraws their frames when they move to a tray", () => {
  const tree = new TransformTree();
  const edge = (parent: string, child: string, yaw = 0) => ({
    header: { frame_id: parent }, child_frame_id: child,
    transform: { translation: { x: 1, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
  });
  tree.update([edge("world", "arm_tip"), edge("arm_tip", "hook", Math.PI / 2),
    edge("hook", "probe"), edge("world", "other"), edge("grinder", "bit")], true);
  tree.update([edge("hook", "grinder")], false);
  const goal = new GoalSession("tip", "world", vi.fn());
  const sample = () => goal.observe({
    current: new Matrix4(), descendants: tree.descendants("arm_tip"), references: new Map(),
  });
  sample();
  expect(goal.frames).toEqual(["bit", "grinder", "hook", "probe"]);
  goal.edit("tcp", "tf:bit");
  sample();
  expectPose(goal.pose, new Matrix4().makeRotationZ(Math.PI / 2).setPosition(1, 2, 0));
  goal.edit("xyz", [2, 3, 4]);
  const requested = poseMatrix(goal.values!);
  tree.update([edge("hook", "grinder", Math.PI / 3)], false);
  sample();
  expectPose(goal.pose, requested);
  expectPose(goal.linkPose!.clone().multiply(tree.descendants("arm_tip").get("bit")!), requested);
  tree.update([edge("other", "grinder"), edge("hook", "probe2")], false);
  sample();
  expect(goal.frames).toEqual(["hook", "probe", "probe2"]);
  expect(goal.linkPose).toBeUndefined();
  expect(goal.issue).toContain("bit");
  expect(goalSettings(goal).fields?.tcp).toMatchObject({ options: expect.arrayContaining([
    { label: "bit · unavailable", value: "tf:bit", disabled: true },
    { label: "probe2", value: "tf:probe2" },
  ]) });
  tree.update([edge("hook", "grinder")], false);
  sample();
  expect(new Vector3().setFromMatrixPosition(goal.pose!).x).toBeCloseTo(1);
  expectPose(goal.linkPose, new Matrix4());
});

it("keeps the goal in place while switching, moving, or losing the coordinate reference", () => {
  const goal = new GoalSession("tool0", "world", vi.fn());
  const current = new Matrix4().makeRotationZ(Math.PI / 2).setPosition(2, 3, 4);
  const base = new Matrix4().makeRotationZ(Math.PI / 2).setPosition(2, 2, 0);
  const sample = { current, descendants: new Map(), references: new Map([["base", base]]) };
  goal.observe(sample);
  goal.edit("tcp", "offset");
  goal.edit("offsetXYZ", [0.5, 0, 0]);
  goal.observe(sample);
  const original = goal.pose!;
  goal.edit("reference", "base");
  expect(goal.pose).toBe(original);
  expectPose(poseMatrix(goal.values!), new Matrix4().makeTranslation(1.5, 0, 4));
  expectPose(base.clone().invert().multiply(goal.linkPose!), new Matrix4().makeTranslation(1, 0, 4));
  goal.edit("xyz", [2, 1, 4]);
  goal.edit("rpy", [15, 0, 0]);
  const edited = base.clone().multiply(poseMatrix({ xyz: [2, 1, 4], rpy: [15, 0, 0] }));
  expectPose(goal.pose, edited);
  const movedBase = base.clone().setPosition(2, 3, 0);
  goal.observe({ ...sample, references: new Map([["base", movedBase]]) });
  expectPose(goal.pose, edited);
  expectPose(movedBase.clone().multiply(poseMatrix(goal.values!)), edited);
  goal.observe({ ...sample, references: new Map() });
  expect(goalSettings(goal).children?.coordinates?.fields?.xyz?.disabled).toBe(true);
  expect(goalSettings(goal).children?.coordinates?.fields?.reference?.warning).toContain("base");
  goal.edit("xyz", [0, 0, 0]);
  expectPose(goal.pose, edited);
  goal.edit("reference", "world");
  expectPose(poseMatrix(goal.values!), edited);
});
