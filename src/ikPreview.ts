import { InstancedMesh, Line, LineBasicMaterial, Mesh, MeshStandardMaterial, Points, PointsMaterial, type Object3D } from "three";
import type { URDFJoint, URDFRobot } from "urdf-loader";

export const ACCEPTED_COLOR = 0x35d8c5;
const tint = { color: ACCEPTED_COLOR, opacity: 0.5, transparent: true, depthWrite: false };
export const PLANNED_COLOR = 0xf4ac52;

export class IkPreview {
  readonly robot: URDFRobot;
  private readonly surface: MeshStandardMaterial;
  private readonly line: LineBasicMaterial;
  private readonly points: PointsMaterial;
  private readonly measured: [URDFJoint, URDFJoint][] = [];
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
    for (const [name, joint] of Object.entries(this.robot.joints)) {
      joint.matrixAutoUpdate = driven.has(joint);
      if (joint.matrixAutoUpdate) {
        joint.visible = true;
        joint.ignoreLimits = true;
      } else this.measured.push([joint, live.joints[name]!]);
    }
    // Clones borrow the live geometry. The preview owns its tint materials.
    this.robot.traverse((node) => {
      if (node instanceof Mesh) node.material = this.surface;
      if (node instanceof Line) node.material = this.line;
      if (node instanceof Points) node.material = this.points;
    });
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

  dispose() {
    this.robot.removeFromParent();
    this.surface.dispose();
    this.line.dispose();
    this.points.dispose();
    this.robot.traverse((node) => {
      if (node instanceof InstancedMesh) node.dispose();
    });
  }
}
