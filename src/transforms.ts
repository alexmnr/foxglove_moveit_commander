import { Matrix4, Quaternion, Vector3 } from "three";
import type { URDFJoint, URDFRobot } from "urdf-loader";

type XYZ = { x: number; y: number; z: number };
export type Transform = {
  header: { frame_id: string };
  child_frame_id: string;
  transform: { translation: XYZ; rotation: XYZ & { w: number } };
};
type Edge = { parent: string; matrix: Matrix4 };
const unit = new Vector3(1, 1, 1);
export const frameName = (name: string) => name.trim().replace(/^\/+/, "");

// Each TF child has one current parent. Keep the two streams independent so
// replacing one publisher/topic doesn't discard the other stream's history.
export class TransformTree {
  readonly dynamic = new Map<string, Edge>();
  readonly fixed = new Map<string, Edge>();

  update(transforms: Transform[], isStatic: boolean) {
    const edges = isStatic ? this.fixed : this.dynamic;
    let changed = false;
    for (const { header, child_frame_id, transform: { translation: v, rotation: q } } of transforms) {
      const parent = frameName(header.frame_id);
      const child = frameName(child_frame_id);
      const rotation = new Quaternion(q.x, q.y, q.z, q.w);
      if (!parent || !child || parent === child || rotation.lengthSq() < 1e-12 ||
          ![v.x, v.y, v.z, q.x, q.y, q.z, q.w].every(Number.isFinite)) {
        continue;
      }
      const matrix = new Matrix4().compose(new Vector3(v.x, v.y, v.z), rotation.normalize(), unit);
      const previous = edges.get(child);
      if (previous?.parent === parent && matrix.equals(previous.matrix)) continue;
      edges.set(child, { parent, matrix });
      changed = true;
    }
    return changed;
  }

  frames() {
    const names = new Set(["world"]);
    for (const stream of [this.fixed, this.dynamic]) {
      for (const [child, { parent }] of stream) {
        names.add(parent);
        names.add(child);
      }
    }
    return [...names].sort();
  }

  // A dynamic edge wins even when an older static edge is still cached.
  // Do not offer a detachable tool or anything downstream of a moving joint.
  fixedDescendants(root: string) {
    const children = new Map<string, string[]>();
    for (const [child, { parent }] of this.fixed) {
      if (this.dynamic.has(child)) continue;
      if (!children.has(parent)) children.set(parent, []);
      children.get(parent)!.push(child);
    }
    const offsets = new Map([[root, new Matrix4()]]);
    for (const [parent, pose] of offsets) {
      for (const child of children.get(parent) ?? []) {
        if (!offsets.has(child)) offsets.set(child, pose.clone().multiply(this.fixed.get(child)!.matrix));
      }
    }
    offsets.delete(root);
    return offsets;
  }

  // Resolve in both directions, including sibling frames. Never borrow an
  // origin from another disconnected tree or loop indefinitely on invalid TF.
  resolve(display: string, fallback = new Map<string, Edge>()) {
    const edge = (child: string) => this.dynamic.get(child) ?? this.fixed.get(child) ?? fallback.get(child);
    const poses = new Map<string, Matrix4>([[display, new Matrix4()]]);
    let frame = display;
    while (true) {
      const next = edge(frame);
      if (!next || poses.has(next.parent)) {
        break;
      }
      poses.set(next.parent, poses.get(frame)!.clone().multiply(next.matrix.clone().invert()));
      frame = next.parent;
    }
    return (name: string): Matrix4 | undefined => {
      const path = new Map<string, Matrix4>();
      while (!poses.has(name)) {
        const next = edge(name);
        if (!next || path.has(name)) {
          return undefined;
        }
        path.set(name, next.matrix);
        name = next.parent;
      }
      let pose = poses.get(name)!;
      for (const [child, relative] of [...path].reverse()) {
        pose = new Matrix4().multiplyMatrices(pose, relative);
        poses.set(child, pose);
      }
      return pose;
    };
  }
}

export class MeasuredRobot {
  private readonly joints: { joint: URDFJoint; parent: string; child: string; origin: Matrix4 }[];

  constructor(readonly robot: URDFRobot) {
    robot.matrixAutoUpdate = false;
    this.joints = Object.values(robot.joints).map((joint) => {
      joint.updateMatrix();
      joint.matrixAutoUpdate = false;
      return { joint, parent: joint.parent!.name, child: joint.children[0]!.name, origin: joint.matrix.clone() };
    });
  }

  place(tree: TransformTree, display: string, prefix: string): string[] {
    const name = (link: string) => frameName(prefix + link);
    // Some scene descriptions use fixed joints as placeholders for dynamic
    // tools. Use their authored origins only where TF supplies no child edge.
    const fixed = new Map<string, Edge>();
    for (const { joint, parent, child, origin } of this.joints) {
      if (joint.jointType === "fixed") {
        fixed.set(name(child), { parent: name(parent), matrix: origin });
      }
    }
    const pose = tree.resolve(display, fixed);
    const root = name(this.robot.name);
    const base = pose(root);
    this.robot.visible = !!base;
    if (!base) {
      return [root];
    }
    this.robot.matrix.copy(base);
    this.robot.matrixWorldNeedsUpdate = true;
    const missing: string[] = [];
    for (const { joint, parent, child } of this.joints) {
      const a = pose(name(parent));
      const b = pose(name(child));
      joint.visible = !!a && !!b;
      if (a && b) {
        joint.matrix.copy(a).invert().multiply(b);
        joint.matrixWorldNeedsUpdate = true;
      } else if (a) {
        missing.push(name(child));
      }
    }
    return missing;
  }
}
