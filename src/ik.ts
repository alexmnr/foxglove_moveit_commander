import { Quaternion, Vector3, type Matrix4 } from "three";
import { BridgeTimeout, errorMessage, type Bridge } from "./bridge";
import type { PlanningGroup } from "./semantic";

type Positions = ReadonlyMap<string, number>;
type Status = "waiting" | "pending" | "valid" | "timeout" | "failed";
export type IkStatus = { state: Status; message: string };
export type IkSolution = { tcpPose: Matrix4; joints: Positions };
type Target = {
  serviceId: number;
  group: PlanningGroup;
  frame: string;
  link: string;
  linkPose: Matrix4;
  tcpPose: Matrix4;
  revision: number;
  current: () => boolean;
  previewDuringDrag?: () => boolean;
  seed: () => Positions | undefined;
};

const PERIOD_MS = 120;
const MAX_DRAG_REPLY_AGE_MS = 250;
const SUCCESS = 1;
const TIMED_OUT = -6;
const NO_IK_SOLUTION = -31;
const zeroStamp = { sec: 0, nanosec: 0 };

export function samePose(a: Matrix4, b: Matrix4) {
  return a.elements.every((value, index) => Math.abs(value - b.elements[index]!) < 1e-8);
}

export function ikRequest(group: string, link: string, frame: string, pose: Matrix4, seed: Positions) {
  const { x, y, z } = new Vector3().setFromMatrixPosition(pose);
  const q = new Quaternion().setFromRotationMatrix(pose).normalize();
  return { ik_request: {
    group_name: group,
    ik_link_name: link,
    pose_stamped: {
      header: { frame_id: frame, stamp: zeroStamp },
      pose: { position: { x, y, z }, orientation: { x: q.x, y: q.y, z: q.z, w: q.w } },
    },
    // Merge just the active joints into the planning scene's current state.
    robot_state: { is_diff: true, joint_state: { name: [...seed.keys()], position: [...seed.values()] } },
    avoid_collisions: true,
    // A zero timeout uses the MoveIt group's configured solver timeout.
    timeout: zeroStamp,
  } };
}

export function ikResult(message: unknown, active: string[]): { joints: Positions } | IkStatus {
  const response = message as {
    error_code?: { val: number; message?: string };
    solution?: { joint_state?: { name: string[]; position: number[] | Float64Array } };
  };
  const code = response?.error_code;
  if (code?.val === TIMED_OUT) return { state: "timeout", message: "MoveIt IK timed out" };
  if (code?.val === NO_IK_SOLUTION) return { state: "failed", message: "No collision-free IK solution found" };
  if (code?.val !== SUCCESS) {
    return { state: "failed", message: code ? `MoveIt rejected IK (${code.val})${code.message ? " · " + code.message : ""}` :
      "Invalid IK response" };
  }
  const state = response.solution?.joint_state;
  const joints = new Map<string, number>();
  for (const name of active) {
    const index = state?.name.indexOf(name) ?? -1;
    const value = state?.position[index];
    if (index < 0 || state!.name.lastIndexOf(name) !== index || value === undefined || !Number.isFinite(value)) {
      return { state: "failed", message: "IK solution is missing a valid position for " + name };
    }
    joints.set(name, value);
  }
  return { joints };
}

// One scheduler per bridge. Even after a goal reset or selection change, let
// the previous service call finish before sending another on this connection.
export class IkValidator {
  status?: IkStatus;
  accepted?: IkSolution;
  private target?: Target;
  private sent?: Target;
  private request?: AbortController;
  private timer?: ReturnType<typeof setTimeout>;
  private nextSend = 0;

  constructor(private bridge: Pick<Bridge, "callService">, private changed: () => void) {}

  update(target: Target) {
    const previous = this.target;
    if (!previous || previous.revision !== target.revision || !samePose(previous.linkPose, target.linkPose) ||
        !samePose(previous.tcpPose, target.tcpPose)) {
      this.target = target;
      this.show({ state: "pending", message: "Validating goal…" });
    }
    this.pump();
  }

  clear() {
    clearTimeout(this.timer);
    this.timer = undefined;
    this.target = this.sent = this.accepted = this.status = undefined;
  }

  dispose() {
    this.clear();
    this.request?.abort();
  }

  private show(status: IkStatus) {
    if (this.status?.message === status.message && this.status.state === status.state) return;
    this.status = status;
    this.changed();
  }

  private pump() {
    const target = this.target;
    if (this.request || this.timer || !target || target === this.sent || !target.current()) return;
    const seed = target.seed();
    if (!seed) {
      this.show({ state: "waiting", message: "Waiting for current joint positions" });
      return;
    }
    this.show({ state: "pending", message: "Validating goal…" });
    const wait = this.nextSend - performance.now();
    if (wait > 0) {
      this.timer = setTimeout(() => {
        this.timer = undefined;
        this.pump();
      }, wait);
      return;
    }
    this.sent = target;
    this.nextSend = performance.now() + PERIOD_MS;
    void this.validate(target, this.accepted?.joints ?? seed);
  }

  private async validate(target: Target, seed: Positions) {
    const request = this.request = new AbortController();
    const { serviceId, group, link, frame, linkPose } = target;
    const started = performance.now();
    try {
      const reply = await this.bridge.callService(serviceId, ikRequest(group.name, link, frame, linkPose, seed), request.signal);
      if (this.sent !== target) return;
      const current = target === this.target && target.current();
      // A successful recent sample can advance the ghost during the same
      // gesture. Only the exact current target can settle validation status.
      if (!current && !(target.previewDuringDrag?.() && performance.now() - started <= MAX_DRAG_REPLY_AGE_MS)) return;
      const result = ikResult(reply, group.joints);
      if ("joints" in result) {
        this.accepted = { tcpPose: target.tcpPose, joints: result.joints };
        if (current) this.show({ state: "valid", message: "Collision-aware IK accepted" });
        else this.changed();
      } else if (current) {
        this.show(result);
      }
    } catch (error) {
      if (target !== this.target || !target.current()) return;
      this.show(error instanceof BridgeTimeout ? { state: "timeout", message: "IK service response timed out" } :
        { state: "failed", message: "IK service error · " + errorMessage(error) });
    } finally {
      this.request = undefined;
      this.pump();
    }
  }
}
