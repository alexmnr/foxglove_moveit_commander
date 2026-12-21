import { Group, InstancedMesh, Line, LineBasicMaterial, Mesh, MeshStandardMaterial, Points, PointsMaterial, type Object3D } from "three";
import type { URDFJoint, URDFLink, URDFRobot } from "urdf-loader";
import { frameName, type MeasuredRobot, type TransformTree } from "./transforms";

export const ACCEPTED_COLOR = 0x35d8c5;
const tint = { color: ACCEPTED_COLOR, opacity: 0.5, transparent: true, depthWrite: false };
export const PLANNED_COLOR = 0xf4ac52;

export class IkPreview {
  readonly robot: URDFRobot;
  private readonly surface: MeshStandardMaterial;
  private readonly line: LineBasicMaterial;
  private readonly points: PointsMaterial;
  private readonly measured: [URDFJoint, URDFJoint][] = [];
  private readonly drivenLinks = new Set<URDFLink>();
  private readonly attachments = new Map<URDFLink, Group>();
  private positions?: ReadonlyMap<string, number>;

  constructor(private live: URDFRobot, joints: ReadonlyMap<string, number>, scene: Object3D, color = ACCEPTED_COLOR) {
    const style = { ...tint, color };
    this.surface = new MeshStandardMaterial({ ...style, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
    this.line = new LineBasicMaterial(style);
    this.points = new PointsMaterial(style);
    this.robot = live.clone();
    const driven = new Set(Object.values(this.robot.joints).filter((joint) => joints.has(joint.name) && !("mimicJoint" in joint)));
    for (const joint of driven) {
      for (const mimic of joint.mimicJoints) driven.add(mimic);
    }
    const drivenNodes: ReadonlySet<Object3D> = driven;
    for (const link of Object.values(this.robot.links)) {
      for (let parent = link.parent; parent; parent = parent.parent) {
        if (drivenNodes.has(parent)) {
          this.drivenLinks.add(link);
          break;
        }
      }
    }
    for (const [name, joint] of Object.entries(this.robot.joints)) {
      joint.matrixAutoUpdate = driven.has(joint);
      if (joint.matrixAutoUpdate) {
        joint.visible = true;
        joint.ignoreLimits = true;
      } else this.measured.push([joint, live.joints[name]!]);
    }
    this.applyTint(this.robot);
    this.update(joints);
    scene.add(this.robot);
  }

  update(positions: ReadonlyMap<string, number>) {
    this.robot.visible = this.live.visible;
    this.robot.matrix.copy(this.live.matrix);
    this.robot.matrixWorldNeedsUpdate = true;
    for (const [joint, live] of this.measured) {
      joint.matrix.copy(live.matrix);
      joint.matrixWorldNeedsUpdate = true;
      joint.visible = live.visible;
    }
    if (positions === this.positions) return;
    this.positions = positions;
    for (const [name, value] of positions) {
      const joint = this.robot.joints[name];
      if (joint && !("mimicJoint" in joint)) joint.setJointValue(value);
    }
  }

  updateAttachments(
    tree: TransformTree,
    robotPrefix: string,
    models: Iterable<{ model: MeasuredRobot; prefix: string }>,
  ) {
    const anchors = new Map(Object.entries(this.robot.links).map(([name, link]) => [frameName(robotPrefix + name), link]));
    const attached = new Set<URDFLink>();
    for (const { model, prefix } of models) {
      if (!model.robot.visible) continue;
      const fallback = model.fixedTransforms(prefix);
      for (const [name, link] of Object.entries(model.robot.links)) {
        const visuals = link.children.filter((child) => "isURDFVisual" in child);
        if (!visuals.length || !isVisible(link)) continue;
        const match = tree.nearestAncestor(frameName(prefix + name), anchors, fallback);
        // A tray can share the robot's mount. Only links moved by preview joints need copies.
        if (!match || !this.drivenLinks.has(match.ancestor)) continue;
        attached.add(link);
        let copy = this.attachments.get(link);
        if (!copy) {
          copy = new Group();
          copy.matrixAutoUpdate = false;
          for (const visual of visuals) copy.add(visual.clone());
          this.applyTint(copy);
          this.attachments.set(link, copy);
        }
        if (copy.parent !== match.ancestor) match.ancestor.add(copy);
        copy.matrix.copy(match.offset);
        copy.matrixWorldNeedsUpdate = true;
      }
    }
    for (const [link, copy] of this.attachments) {
      if (attached.has(link)) continue;
      disposeClone(copy);
      this.attachments.delete(link);
    }
  }

  private applyTint(root: Object3D) {
    // Clones borrow the live geometry. The preview owns its tint materials.
    root.traverse((node) => {
      if (node instanceof Mesh) node.material = this.surface;
      if (node instanceof Line) node.material = this.line;
      if (node instanceof Points) node.material = this.points;
    });
  }

  dispose() {
    disposeClone(this.robot);
    this.attachments.clear();
    this.surface.dispose();
    this.line.dispose();
    this.points.dispose();
  }
}

function isVisible(object: Object3D) {
  for (let node: Object3D | null = object; node; node = node.parent) {
    if (!node.visible) return false;
  }
  return true;
}

function disposeClone(root: Object3D) {
  root.removeFromParent();
  root.traverse((node) => {
    if (node instanceof InstancedMesh) node.dispose();
  });
}
