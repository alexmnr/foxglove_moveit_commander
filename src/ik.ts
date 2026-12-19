import { Quaternion, Vector3, type Matrix4 } from "three";
import { BridgeTimeout, errorMessage, type Bridge } from "./bridge";
import type { PlanningGroup } from "./semantic";

type Positions = ReadonlyMap<string, number>;
type Status = "waiting" | "pending" | "valid" | "timeout" | "failed";
export type GoalStatus = { state: Status; message: string };
type Solution = { tcpPose?: Matrix4; joints: Positions };
type Target = {
  serviceId: number;
  group: PlanningGroup;
  revision: number;
  current: () => boolean;
} & ({
  frame: string;
  link: string;
  linkPose: Matrix4;
  tcpPose: Matrix4;
  previewDuringDrag?: () => boolean;
  seed: () => Positions | undefined;
} | { positions: Positions });

const PERIOD_MS = 120;
const MAX_DRAG_REPLY_AGE_MS = 250;
const SUCCESS = 1;
const TIMED_OUT = -6;
const NO_IK_SOLUTION = -31;
const zeroStamp = { sec: 0, nanosec: 0 };

export function samePose(a: Matrix4, b: Matrix4) {
  return a.elements.every((value, index) => Math.abs(value - b.elements[index]!) < 1e-8);
}

export function robotState(positions: Positions) {
  return { is_diff: true, joint_state: { name: [...positions.keys()], position: [...positions.values()] } };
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
    robot_state: robotState(seed),
    avoid_collisions: true,
    // A zero timeout uses the MoveIt group's configured solver timeout.
    timeout: zeroStamp,
  } };
}

export function ikResult(message: unknown, active: string[]): { joints: Positions } | GoalStatus {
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

function sameInput(a: Target, b: Target) {
  if ("positions" in a) return "positions" in b && a.positions === b.positions;
  return !("positions" in b) && samePose(a.linkPose, b.linkPose) && samePose(a.tcpPose, b.tcpPose);
}

// One scheduler per bridge. Even after a goal reset or selection change, let
// the previous service call finish before sending another on this connection.
export class GoalValidator {
  status?: GoalStatus;
  accepted?: Solution;
  private target?: Target;
  private sent?: Target;
  private request?: AbortController;
  private timer?: ReturnType<typeof setTimeout>;
  private nextSend = 0;

  constructor(private bridge: Pick<Bridge, "callService">, private changed: () => void) {}

  update(target: Target) {
    const previous = this.target;
    if (!previous || previous.serviceId !== target.serviceId || previous.revision !== target.revision || !sameInput(previous, target)) {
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

  private show(status: GoalStatus) {
    if (this.status?.message === status.message && this.status.state === status.state) return;
    this.status = status;
    this.changed();
  }

  private pump() {
    const target = this.target;
    if (this.request || this.timer || !target || target === this.sent || !target.current()) return;
    const seed = "positions" in target ? target.positions : target.seed();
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
    void this.validate(target, this.accepted?.tcpPose ? this.accepted.joints : seed);
  }

  private async validate(target: Target, seed: Positions) {
    const request = this.request = new AbortController();
    const { serviceId, group } = target;
    const jointGoal = "positions" in target;
    const started = performance.now();
    try {
      const payload = jointGoal ? { group_name: group.name, robot_state: robotState(target.positions) } :
        ikRequest(group.name, target.link, target.frame, target.linkPose, seed);
      const reply = await this.bridge.callService(serviceId, payload, request.signal);
      if (this.sent !== target) return;
      const current = target === this.target && target.current();
      // A successful recent sample can advance the ghost during the same
      // gesture. Only the exact current target can settle validation status.
      if (!current && (jointGoal || !target.previewDuringDrag?.() || performance.now() - started > MAX_DRAG_REPLY_AGE_MS)) return;
      if (jointGoal) {
        const valid = (reply as { valid?: boolean })?.valid;
        if (typeof valid !== "boolean") throw new Error("Invalid state validity response");
        if (valid) {
          this.accepted = { joints: target.positions };
          this.show({ state: "valid", message: "Joint goal is collision-free" });
        } else {
          this.show({ state: "failed", message: "Joint goal is in collision" });
        }
        return;
      }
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
      if (jointGoal) {
        this.show({ state: "timeout", message: "State validity check unavailable · " + errorMessage(error) });
      } else {
        this.show(error instanceof BridgeTimeout ? { state: "timeout", message: "IK service response timed out" } :
          { state: "failed", message: "IK service error · " + errorMessage(error) });
      }
    } finally {
      this.request = undefined;
      this.pump();
    }
  }
}
