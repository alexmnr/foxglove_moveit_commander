import {
  ConeGeometry, CylinderGeometry, Group, MathUtils, Matrix4, Mesh, MeshBasicMaterial,
  MeshPhongMaterial, OctahedronGeometry, PerspectiveCamera, Plane, Quaternion, Ray, Raycaster, SphereGeometry,
  TorusGeometry, Vector2, Vector3,
} from "three";
import type { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { disposeObject } from "./assets";
import type { GoalSession } from "./goal";
import { ACCEPTED_COLOR } from "./ikPreview";

const axes = [new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0, 0, 1)];
const colors = [0xff535e, 0x31d58a, 0x428dff];
const radius = 56;
type Handle = {
  mesh: Mesh;
  material: MeshBasicMaterial | MeshPhongMaterial;
  color: number;
} & ({ kind: "plane" } | { kind: "translate" | "rotate"; axis: Vector3 });

function snap(value: number, increment: number) {
  return increment ? Math.round(value / increment) * increment : value;
}

function startPlaneDrag(start: Matrix4, camera: PerspectiveCamera, ray: Ray, increment: number) {
  const center = new Vector3().setFromMatrixPosition(start);
  const normal = camera.getWorldDirection(new Vector3());
  const plane = new Plane().setFromNormalAndCoplanarPoint(normal, center);
  const first = ray.intersectPlane(plane, new Vector3());
  if (!first) return;
  const right = new Vector3().setFromMatrixColumn(camera.matrixWorld, 0).normalize();
  const up = new Vector3().setFromMatrixColumn(camera.matrixWorld, 1).normalize();
  return (next: Ray) => {
    const point = next.intersectPlane(plane, new Vector3());
    if (!point) return;
    const delta = point.sub(first);
    const position = center.clone()
      .addScaledVector(right, snap(delta.dot(right), increment))
      .addScaledVector(up, snap(delta.dot(up), increment));
    return start.clone().setPosition(position);
  };
}

// Freeze the axis and the constraint plane on pointer-down. Each edit is
// measured from that same pose so snapping cannot accumulate rounding errors.
function startDrag(start: Matrix4, axis: Vector3, rotate: boolean, ray: Ray,
  increment: number, size: number) {
  const center = new Vector3().setFromMatrixPosition(start);
  const view = center.clone().sub(ray.origin).normalize();
  const side = new Vector3().crossVectors(axis, view);
  // Seen edge-on, a rotation ring projects to a line. Drag along that line.
  const edgeOn = rotate && Math.abs(axis.dot(view)) < 0.12;
  const normal = edgeOn ? view : rotate ? axis : side.clone().cross(axis).normalize();
  const plane = new Plane().setFromNormalAndCoplanarPoint(normal, center);
  const first = ray.intersectPlane(plane, new Vector3())?.sub(center);
  if (!first || normal.lengthSq() === 0) return;
  return (next: Ray) => {
    const point = next.intersectPlane(plane, new Vector3())?.sub(center);
    if (!point) return;
    if (!rotate) {
      const distance = snap(point.sub(first).dot(axis), increment);
      return start.clone().setPosition(center.clone().addScaledVector(axis, distance));
    }
    const angle = edgeOn ? -point.sub(first).dot(side.normalize()) / size :
      Math.atan2(axis.dot(first.clone().cross(point)), first.dot(point));
    return new Matrix4().makeRotationAxis(axis, snap(angle, increment)).multiply(start).setPosition(center);
  };
}

function material(color: number, opacity = 1) {
  return new MeshBasicMaterial({ color, opacity, transparent: true, depthTest: false, depthWrite: false, toneMapped: false });
}

export class GoalGizmo {
  readonly root = new Group();
  readonly accepted = new Group();
  private center: Handle;
  private handles: Handle[] = [];
  private tool = new Group();
  private raycaster = new Raycaster();
  private goal?: GoalSession;
  private hover?: Handle;
  private drag?: { id: number; pose: Matrix4; move: (ray: Ray) => Matrix4 | undefined };

  constructor(private camera: PerspectiveCamera, private canvas: HTMLCanvasElement,
    private orbit: OrbitControls, private render: () => void) {
    this.root.visible = false;
    this.root.renderOrder = 1000;
    this.accepted.visible = false;
    this.accepted.renderOrder = 999;
    const acceptedPaint = material(ACCEPTED_COLOR);
    this.accepted.add(new Mesh(new OctahedronGeometry(6), acceptedPaint));
    for (const axis of axes) {
      const line = new Mesh(new CylinderGeometry(1.4, 1.4, 22, 8).translate(0, 11, 0), acceptedPaint);
      line.quaternion.setFromUnitVectors(axes[1]!, axis);
      this.accepted.add(line);
    }
    this.tool.renderOrder = this.root.renderOrder;
    this.root.add(this.tool);
    const color = 0xe9f2fb;
    const centerMaterial = new MeshPhongMaterial({
      color, shininess: 30, transparent: true, depthTest: false, depthWrite: false, toneMapped: false,
    });
    const center = new Mesh(new SphereGeometry(9, 24, 16), centerMaterial);
    center.renderOrder = 1;
    this.center = { kind: "plane", mesh: center, material: centerMaterial, color };
    this.root.add(center);
    const invisible = new MeshBasicMaterial({ visible: false });
    axes.forEach((axis, index) => {
      const color = colors[index]!;
      for (const rotate of [false, true]) {
        const paint = material(color, rotate ? 0.8 : 1);
        // Hit areas extend beyond the narrow visible shafts and rings.
        const mesh = new Mesh(rotate ? new TorusGeometry(radius, 5, 8, 80) :
          new CylinderGeometry(7, 6, 76, 12).translate(0, 51, 0), invisible);
        mesh.quaternion.setFromUnitVectors(rotate ? axes[2]! : axes[1]!, axis);
        if (rotate) {
          mesh.add(new Mesh(new TorusGeometry(radius, 1.35, 8, 96), paint));
        } else {
          mesh.add(new Mesh(new CylinderGeometry(2, 2, 72, 12).translate(0, 36, 0), paint),
            new Mesh(new ConeGeometry(6, 17, 16).translate(0, 80, 0), paint));
        }
        this.handles.push({ axis, kind: rotate ? "rotate" : "translate", mesh, material: paint, color });
        this.root.add(mesh);
      }
      // The inner triad always shows the edited TCP orientation, even when
      // the outer arrows remain aligned with the display frame.
      const line = new Mesh(new CylinderGeometry(2.6, 2.6, 24, 10).translate(0, 12, 0), material(color));
      line.quaternion.setFromUnitVectors(axes[1]!, axis);
      this.tool.add(line);
    });
    canvas.addEventListener("pointerdown", this.down, true);
    canvas.addEventListener("pointermove", this.move);
    canvas.addEventListener("pointerleave", this.leave);
    canvas.addEventListener("pointerup", this.end);
    canvas.addEventListener("pointercancel", this.end);
    canvas.addEventListener("lostpointercapture", this.end);
    window.addEventListener("blur", this.cancel);
  }

  update(goal?: GoalSession, accepted?: Matrix4) {
    if (this.goal !== goal || !goal?.pose || (this.drag && this.drag.pose !== goal.pose)) this.cancel();
    this.goal = goal;
    this.root.visible = false;
    this.accepted.visible = false;
    if (!goal?.pose || !this.canvas.clientHeight) return;
    const { root, camera } = this;
    camera.updateMatrixWorld();
    if (accepted && goal.validation?.state !== "valid") {
      this.accepted.position.setFromMatrixPosition(accepted);
      this.accepted.quaternion.setFromRotationMatrix(accepted);
      const acceptedDepth = -this.accepted.position.clone().applyMatrix4(camera.matrixWorldInverse).z;
      this.accepted.visible = acceptedDepth >= camera.near && acceptedDepth <= camera.far;
      this.accepted.scale.setScalar(2 * acceptedDepth / (camera.projectionMatrix.elements[5]! * this.canvas.clientHeight));
    }
    this.center.color = goal.validation?.state === "valid" ? ACCEPTED_COLOR :
      goal.validation?.state === "pending" ? 0xffd189 :
      goal.validation?.state === "failed" || goal.validation?.state === "timeout" ? 0xff737a : 0xe9f2fb;
    if (this.hover !== this.center) this.center.material.color.setHex(this.center.color);
    root.position.setFromMatrixPosition(goal.pose);
    const depth = -root.position.clone().applyMatrix4(camera.matrixWorldInverse).z;
    if (depth < camera.near || depth > camera.far) return;
    root.visible = true;
    root.scale.setScalar(2 * depth / (camera.projectionMatrix.elements[5]! * this.canvas.clientHeight));
    const orientation = new Quaternion().setFromRotationMatrix(goal.pose);
    if (goal.axes === "tool") root.quaternion.copy(orientation);
    else root.quaternion.identity();
    this.tool.visible = goal.axes === "display";
    this.tool.quaternion.copy(orientation);
    root.updateMatrixWorld(true);
  }

  activeDrag(goal: GoalSession): object | undefined {
    if (this.goal === goal && this.drag?.pose === goal.pose) return this.drag;
    return undefined;
  }

  private ray(event: PointerEvent) {
    const rect = this.canvas.getBoundingClientRect();
    this.raycaster.setFromCamera(new Vector2(
      (event.clientX - rect.left) * 2 / rect.width - 1, 1 - (event.clientY - rect.top) * 2 / rect.height,
    ), this.camera);
    return this.raycaster.ray;
  }

  private pick(event: PointerEvent) {
    if (!this.root.visible) return;
    this.ray(event);
    if (this.raycaster.intersectObject(this.center.mesh, false).length) return this.center;
    const hit = this.raycaster.intersectObjects(this.handles.map((h) => h.mesh), false)[0];
    return hit && this.handles.find((h) => h.mesh === hit.object);
  }

  private highlight(handle?: Handle) {
    if (handle === this.hover) return;
    if (this.hover) this.hover.material.color.setHex(this.hover.color);
    this.hover = handle;
    handle?.material.color.setHex(0xffcb44);
    this.canvas.style.cursor = handle ? "move" : "";
    this.render();
  }

  private down = (event: PointerEvent) => {
    const goal = this.goal;
    if (event.button !== 0 || event.shiftKey || this.drag || !goal?.pose || !this.orbit.enabled) return;
    const handle = this.pick(event);
    if (!handle) return;
    const ray = this.raycaster.ray;
    const rotate = handle.kind === "rotate";
    const move = handle.kind === "plane"
      ? startPlaneDrag(goal.pose, this.camera, ray, goal.translationSnap)
      : startDrag(goal.pose, handle.axis.clone().applyQuaternion(this.root.quaternion), rotate,
        ray, rotate ? MathUtils.degToRad(goal.rotationSnap) : goal.translationSnap, radius * this.root.scale.x);
    if (!move) return;
    event.stopImmediatePropagation();
    this.canvas.setPointerCapture(event.pointerId);
    this.orbit.enabled = false;
    this.drag = { id: event.pointerId, pose: goal.pose, move };
    this.highlight(handle);
  };

  private move = (event: PointerEvent) => {
    if (!this.drag) {
      this.highlight(event.buttons ? undefined : this.pick(event));
    } else if (event.pointerId === this.drag.id) {
      if (this.drag.pose !== this.goal?.pose) return this.cancel();
      const pose = this.drag.move(this.ray(event));
      if (pose) {
        this.drag.pose = pose;
        this.goal.setPose(pose);
      }
    }
  };

  private leave = () => { if (!this.drag) this.highlight(); };
  private end = (event: PointerEvent) => { if (event.pointerId === this.drag?.id) this.cancel(); };
  private cancel = () => {
    if (this.drag) {
      const { id } = this.drag;
      this.drag = undefined;
      this.orbit.enabled = true;
      if (this.canvas.hasPointerCapture(id)) this.canvas.releasePointerCapture(id);
    }
    this.highlight();
  };

  dispose() {
    this.cancel();
    this.canvas.removeEventListener("pointerdown", this.down, true);
    this.canvas.removeEventListener("pointermove", this.move);
    this.canvas.removeEventListener("pointerleave", this.leave);
    this.canvas.removeEventListener("pointerup", this.end);
    this.canvas.removeEventListener("pointercancel", this.end);
    this.canvas.removeEventListener("lostpointercapture", this.end);
    window.removeEventListener("blur", this.cancel);
    disposeObject(this.root);
    disposeObject(this.accepted);
  }
}
