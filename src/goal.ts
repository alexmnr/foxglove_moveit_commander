import { Euler, MathUtils, Matrix4, Vector3 } from "three";

type Triple = [number, number, number];
export type Coordinates = { xyz: Triple; rpy: Triple };
export type Measurement = {
  current?: Matrix4;
  descendants: Map<string, Matrix4>;
  issue?: string;
};

// ROS fixed-axis roll, pitch, yaw compose as Rz(yaw) Ry(pitch) Rx(roll).
export function poseMatrix({ xyz, rpy: [r, p, y] }: Coordinates) {
  return new Matrix4().makeRotationFromEuler(new Euler(
    MathUtils.degToRad(r), MathUtils.degToRad(p), MathUtils.degToRad(y), "ZYX",
  )).setPosition(...xyz);
}

export function coordinates(pose: Matrix4): Coordinates {
  const { x, y, z } = new Euler().setFromRotationMatrix(pose, "ZYX");
  return {
    xyz: new Vector3().setFromMatrixPosition(pose).toArray(),
    rpy: [MathUtils.radToDeg(x), MathUtils.radToDeg(y), MathUtils.radToDeg(z)],
  };
}

function triple(value: unknown): value is Triple {
  return Array.isArray(value) && value.length === 3 && value.every(Number.isFinite);
}

// One session per MoveIt instance, group, link, model and display frame.
// Only initialization and explicit resets sample the moving link. The goal
// stays independent of TF and never writes to the measured URDF.
export class GoalSession {
  axes: "display" | "tool" = "tool";
  translationSnap = 0;
  rotationSnap = 0;
  tcp = "link";
  offset: Coordinates = { xyz: [0, 0, 0], rpy: [0, 0, 0] };
  frames: string[] = [];
  issue?: string;
  pose?: Matrix4;
  values?: Coordinates;
  private linkToTcp?: Matrix4;

  constructor(readonly link: string, readonly frame: string, private changed: () => void) {}

  get linkPose() {
    // Both requested poses are expressed in the display frame.
    return this.pose && this.linkToTcp && this.pose.clone().multiply(this.linkToTcp.clone().invert());
  }

  observe({ current, descendants, issue }: Measurement) {
    const frames = [...descendants.keys()].sort();
    const offset = this.tcp === "link" ? new Matrix4() :
      this.tcp === "offset" ? poseMatrix(this.offset) : descendants.get(this.tcp.slice(3));
    if (!issue && !offset) issue = "Waiting for a fixed TF path to " + this.tcp.slice(3);
    const changed = this.issue !== issue || frames.length !== this.frames.length ||
      frames.some((name, i) => name !== this.frames[i]);
    this.frames = frames;
    this.issue = issue;
    if (!current || !offset || issue) {
      if (this.pose || changed) this.reset();
    } else if (!this.pose || !this.linkToTcp?.equals(offset)) {
      this.linkToTcp = offset;
      this.setPose(current.clone().multiply(offset));
    } else if (changed) {
      this.changed();
    }
  }

  reset() {
    this.linkToTcp = undefined;
    this.pose = this.values = undefined;
    this.changed();
  }

  setPose(pose: Matrix4, values = coordinates(pose)) {
    if (!pose.elements.every(Number.isFinite)) return;
    this.pose = pose;
    this.values = values;
    this.changed();
  }

  edit(field: string, value: unknown) {
    if (field === "tcp" && typeof value === "string" && value !== this.tcp &&
        (value === "link" || value === "offset" || this.frames.some((name) => "tf:" + name === value))) {
      this.tcp = value;
      this.reset();
    } else if ((field === "offsetXYZ" || field === "offsetRPY") && this.tcp === "offset" && triple(value)) {
      this.offset = { ...this.offset, [field === "offsetXYZ" ? "xyz" : "rpy"]: value };
      this.reset();
    } else if ((field === "xyz" || field === "rpy") && this.values && triple(value)) {
      const values = { ...this.values, [field]: value };
      // Preserve the user's Euler representation, including at pitch ±90°.
      const pose = field === "xyz" ? this.pose!.clone().setPosition(...value) : poseMatrix(values);
      this.setPose(pose, values);
    } else if (field === "axes" && (value === "display" || value === "tool")) {
      this.axes = value;
      this.changed();
    } else if ((field === "translationSnap" || field === "rotationSnap") &&
        typeof value === "number" && Number.isFinite(value) && value >= 0) {
      this[field] = value;
      this.changed();
    }
  }
}
