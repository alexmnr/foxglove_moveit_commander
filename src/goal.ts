import { Euler, MathUtils, Matrix4, Vector3 } from "three";
import { samePose, type IkStatus } from "./ik";

type Triple = [number, number, number];
export type Coordinates = { xyz: Triple; rpy: Triple };
export type Measurement = {
  current?: Matrix4;
  descendants: Map<string, Matrix4>;
  references: Map<string, Matrix4>;
  issue?: string;
};
const identity = new Matrix4();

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
  reference: string;
  issue?: string;
  pose?: Matrix4;
  values?: Coordinates;
  revision = 0;
  epoch = 0;
  validation?: IkStatus;
  private linkToTcp?: Matrix4;
  private references = new Map<string, Matrix4>();
  private displayFromReference?: Matrix4 = identity;

  constructor(readonly link: string, readonly frame: string, private changed: () => void, readonly tip = link) {
    this.reference = frame;
  }

  get referenceFrames() {
    return [...this.references.keys()].sort();
  }

  get referenceAvailable() {
    return this.displayFromReference !== undefined;
  }

  get linkPose() {
    // Both requested poses are expressed in the display frame.
    return this.pose && this.linkToTcp && this.pose.clone().multiply(this.linkToTcp.clone().invert());
  }

  private readPose(pose?: Matrix4) {
    if (!pose || !this.displayFromReference) return undefined;
    return coordinates(this.displayFromReference.clone().invert().multiply(pose));
  }

  observe({ current, descendants, references, issue }: Measurement) {
    const frames = [...descendants.keys()].sort();
    const offset = this.tcp === "link" ? identity :
      this.tcp === "offset" ? poseMatrix(this.offset) : descendants.get(this.tcp.slice(3));
    if (!issue && !offset) issue = this.tcp.slice(3) + " is no longer under " + this.tip + " in TF.";
    const reference = this.reference === this.frame ? identity : references.get(this.reference);
    const referenceMoved = reference ? !this.displayFromReference?.equals(reference) : this.referenceAvailable;
    const changed = this.issue !== issue || frames.length !== this.frames.length ||
      frames.some((name, i) => name !== this.frames[i]) || references.size !== this.references.size ||
      [...references.keys()].some((name) => !this.references.has(name));
    this.references = references;
    this.displayFromReference = reference;
    this.frames = frames;
    this.issue = issue;
    if (!current || !offset || issue) {
      if (this.pose || changed || referenceMoved) this.reset();
      return;
    }
    const offsetMoved = !this.linkToTcp || !samePose(this.linkToTcp, offset);
    if (offsetMoved) this.linkToTcp = offset;
    if (!this.pose) {
      this.setPose(current.clone().multiply(offset));
    } else if (changed || referenceMoved || offsetMoved) {
      // A moving reference or attached TCP updates the numeric conversion.
      // The requested TCP pose stays where the user placed it in the viewport.
      if (referenceMoved) this.values = this.readPose(this.pose);
      if (offsetMoved) this.revision++;
      this.changed();
    }
  }

  reset() {
    this.epoch++;
    this.revision++;
    this.validation = undefined;
    this.linkToTcp = undefined;
    this.pose = this.values = undefined;
    this.changed();
  }

  setPose(pose: Matrix4, values = this.readPose(pose)) {
    if (!pose.elements.every(Number.isFinite)) return;
    if (!this.pose || !samePose(this.pose, pose)) this.revision++;
    this.pose = pose;
    this.values = values;
    this.changed();
  }

  reportValidation(status: IkStatus) {
    if (this.validation?.message === status.message && this.validation.state === status.state) return;
    this.validation = status;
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
    } else if (field === "reference" && typeof value === "string" && value !== this.reference &&
        (value === this.frame || this.references.has(value))) {
      this.reference = value;
      this.displayFromReference = value === this.frame ? identity : this.references.get(value);
      this.values = this.readPose(this.pose);
      this.changed();
    } else if ((field === "xyz" || field === "rpy") && this.values && this.pose && this.displayFromReference && triple(value)) {
      const values = { ...this.values, [field]: value };
      // Preserve the user's Euler representation, including at pitch ±90°.
      const pose = field === "xyz"
        ? this.pose.clone().setPosition(new Vector3(...value).applyMatrix4(this.displayFromReference))
        : this.displayFromReference.clone().multiply(poseMatrix(values));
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
