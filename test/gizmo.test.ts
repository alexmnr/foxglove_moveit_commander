// @vitest-environment jsdom
import { Matrix4, MathUtils, PerspectiveCamera, Quaternion, Vector3 } from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { expect, it, vi } from "vitest";
import { GoalGizmo } from "../src/gizmo";
import { GoalSession, poseMatrix } from "../src/goal";

const axes = [new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0, 0, 1)];

function setup() {
  const canvas = document.createElement("canvas");
  Object.defineProperty(canvas, "clientHeight", { value: 800 });
  canvas.getBoundingClientRect = () => new DOMRect(8, 12, 800, 800);
  canvas.setPointerCapture = vi.fn();
  canvas.hasPointerCapture = () => true;
  canvas.releasePointerCapture = vi.fn();
  const camera = new PerspectiveCamera(43, 1, 0.03, 200);
  camera.up.set(0, 0, 1);
  camera.position.set(3, -4, 3);
  const orbit = new OrbitControls(camera, canvas);
  const goal = new GoalSession("tool0", "world", vi.fn());
  const gizmo = new GoalGizmo(camera, canvas, orbit, vi.fn());
  const pointer = (type: string, point: Vector3) => {
    const p = point.clone().project(camera);
    canvas.dispatchEvent(new PointerEvent(type, {
      pointerId: 1, button: 0, clientX: 408 + p.x * 400, clientY: 412 - p.y * 400, bubbles: true,
    }));
  };
  return { goal, gizmo, camera, orbit, pointer, dispose() { gizmo.dispose(); orbit.dispose(); } };
}

it.each(["tool", "display"])("drags the center sphere in the camera plane with %s axes", (mode) => {
  const { goal, gizmo, camera, orbit, pointer, dispose } = setup();
  try {
    expect(goal.axes).toBe("tool");
    goal.edit("axes", mode);
    const start = poseMatrix({ xyz: [0.4, -0.2, 0.7], rpy: [22, -11, 37] });
    goal.setPose(start);
    gizmo.update(goal);
    const center = new Vector3().setFromMatrixPosition(start);
    const right = new Vector3().setFromMatrixColumn(camera.matrixWorld, 0);
    const up = new Vector3().setFromMatrixColumn(camera.matrixWorld, 1);
    const normal = camera.getWorldDirection(new Vector3());
    const grab = center.clone().addScaledVector(right, 4 * gizmo.root.scale.x);

    pointer("pointerdown", grab);
    expect(orbit.enabled).toBe(false);
    const gesture = gizmo.activeDrag(goal);
    expect(gesture).toBeDefined();
    pointer("pointermove", grab);
    expect(new Vector3().setFromMatrixPosition(goal.pose!).distanceTo(center)).toBeLessThan(1e-8);
    const moveTo = grab.clone().addScaledVector(right, 0.124).addScaledVector(up, -0.176);
    pointer("pointermove", moveTo);
    expect(gizmo.activeDrag(goal)).toBe(gesture);
    const moved = new Vector3().setFromMatrixPosition(goal.pose!).sub(center);
    expect(moved.dot(right)).toBeCloseTo(0.124, 8);
    expect(moved.dot(up)).toBeCloseTo(-0.176, 8);
    expect(moved.dot(normal)).toBeCloseTo(0, 8);
    expect(goal.pose!.clone().setPosition(center)).toEqual(start);
    pointer("pointerup", moveTo);
    expect(orbit.enabled).toBe(true);
    expect(gizmo.activeDrag(goal)).toBeUndefined();

    goal.setPose(start);
    goal.edit("translationSnap", 0.05);
    gizmo.update(goal);
    pointer("pointerdown", grab);
    pointer("pointermove", moveTo);
    const snapped = new Vector3().setFromMatrixPosition(goal.pose!).sub(center);
    expect(snapped.dot(right)).toBeCloseTo(0.1, 8);
    expect(snapped.dot(up)).toBeCloseTo(-0.2, 8);
    expect(snapped.dot(normal)).toBeCloseTo(0, 8);
    pointer("pointercancel", moveTo);
    expect(orbit.enabled).toBe(true);
  } finally {
    dispose();
  }
});

for (const mode of ["display", "tool"]) {
  for (const [index, letter] of ["X", "Y", "Z"].entries()) {
    it("drags and snaps the " + mode + " " + letter + " arrow and ring without moving the camera", () => {
      const { goal, gizmo, orbit, pointer, dispose } = setup();
      try {
        const start = poseMatrix({ xyz: [0, 0, 0], rpy: [10, -12, 16] });
        goal.setPose(start);
        goal.edit("axes", mode);
        goal.edit("translationSnap", 0.01);
        goal.edit("rotationSnap", 15);
        gizmo.update(goal);
        const axis = axes[index]!.clone().applyQuaternion(gizmo.root.quaternion);
        const tip = axis.clone().multiplyScalar(84 * gizmo.root.scale.x);
        pointer("pointerdown", tip);
        expect(orbit.enabled).toBe(false);
        pointer("pointermove", tip.clone().addScaledVector(axis, 0.124));
        const moved = new Vector3().setFromMatrixPosition(goal.pose!);
        expect(moved.distanceTo(axis.clone().multiplyScalar(0.12))).toBeLessThan(1e-7);
        pointer("pointerup", tip);
        expect(orbit.enabled).toBe(true);

        goal.setPose(start);
        gizmo.update(goal);
        const ring = axes[(index + 1) % 3]!.clone().applyQuaternion(gizmo.root.quaternion)
          .applyAxisAngle(axis, 0.65).multiplyScalar(56 * gizmo.root.scale.x);
        pointer("pointerdown", ring);
        expect(orbit.enabled).toBe(false);
        pointer("pointermove", ring.clone().applyAxisAngle(axis, MathUtils.degToRad(32)));
        const expected = new Quaternion().setFromAxisAngle(axis, Math.PI / 6)
          .multiply(new Quaternion().setFromRotationMatrix(start));
        expect(new Quaternion().setFromRotationMatrix(goal.pose!).angleTo(expected)).toBeLessThan(1e-6);
        expect(new Vector3().setFromMatrixPosition(goal.pose!).length()).toBe(0);
        pointer("pointercancel", ring);
        expect(orbit.enabled).toBe(true);
      } finally {
        dispose();
      }
    });
  }
}

it("releases the camera when the active selection disappears during a drag", () => {
  const { goal, gizmo, orbit, pointer, dispose } = setup();
  try {
    goal.setPose(new Matrix4());
    gizmo.update(goal);
    const tip = new Vector3(0, 0, 84 * gizmo.root.scale.x);
    pointer("pointerdown", tip);
    expect(orbit.enabled).toBe(false);
    gizmo.update(undefined);
    expect(orbit.enabled).toBe(true);
    expect(gizmo.root.visible).toBe(false);
    pointer("pointermove", tip.multiplyScalar(2));
    expect(goal.pose).toEqual(new Matrix4());
  } finally {
    dispose();
  }
});
