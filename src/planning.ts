import { Quaternion, Vector3, type Matrix4 } from "three";
import { errorMessage, type Bridge } from "./bridge";
import { robotState, samePose } from "./ik";

export type Planner = { pipeline: string; id: string; group?: string; unavailable?: string; requiresJointGoal?: boolean };
export type PlanningOptions = { planner?: Planner; velocity: number; acceleration: number };
export const DEFAULT_PLANNING: PlanningOptions = { velocity: 10, acceleration: 10 };
const START_TOLERANCE = 0.01;
const JOINT_GOAL_TOLERANCE = 0.001;
const SUCCESS = 1;
const zeroTime = { sec: 0, nanosec: 0 };
type Positions = ReadonlyMap<string, number>;
type JointState = { joint_state?: { name: string[]; position: ArrayLike<number> } };
type Trajectory = {
  joint_trajectory: {
    joint_names: string[];
    points: { positions: ArrayLike<number>; time_from_start: { sec: number; nanosec: number } }[];
  };
  multi_dof_joint_trajectory?: { points: unknown[] };
};
export type Plan = {
  startState: JointState;
  trajectory: Trajectory;
  start: Positions;
  monitored: string[];
  duration: number;
  times: number[];
};

export function plannerChoices(reply: unknown): Planner[] {
  const { planner_interfaces = [] } = (reply ?? {}) as {
    planner_interfaces?: { name?: string; pipeline_id: string; planner_ids: string[] }[];
  };
  const choices = new Map<string, Planner>();
  for (const { name: plugin, pipeline_id: pipeline, planner_ids } of planner_interfaces) {
    if (!pipeline) continue;
    const pilz = plugin === "Pilz Industrial Motion Planner" || pipeline === "pilz_industrial_motion_planner";
    // OMPL reports group-qualified keys. The request uses the config name
    // and the group in separate fields. A bare group key selects its default.
    for (const name of planner_ids) {
      const qualified = /^([^\[\]]+)\[([^\[\]]+)\]$/.exec(name);
      const unavailable = pilz && name === "CIRC" ? "Requires an auxiliary waypoint" : undefined;
      const planner = { pipeline, id: qualified?.[2] ?? name, group: qualified?.[1], unavailable,
        requiresJointGoal: plugin === "CHOMP" || undefined };
      if (name) choices.set(JSON.stringify(planner), planner);
    }
    if (!pilz && plugin !== "CHOMP") {
      const fallback = { pipeline, id: "" };
      choices.set(JSON.stringify(fallback), fallback);
    }
  }
  return [...choices.values()].sort((a, b) => a.pipeline.localeCompare(b.pipeline) || a.id.localeCompare(b.id));
}

export function defaultPlanner(planners: readonly Planner[], pipeline?: string) {
  const pipelines = new Set(planners.map((planner) => planner.pipeline));
  const effective = pipeline || (pipelines.size === 1 ? pipelines.values().next().value : undefined);
  // Pilz Jazzy requires a concrete command even when it is the default pipeline.
  return planners.find((planner) => planner.pipeline === effective && planner.id === "PTP" &&
    planners.some((other) => other.pipeline === effective && other.id === "LIN"));
}

export function plannerKey(planner?: Planner) {
  return planner ? JSON.stringify([planner.pipeline, planner.id]) : "";
}

export function validScale(value: unknown): value is number {
  // Reject values that would underflow to zero when sent as a factor.
  return typeof value === "number" && value / 100 > 0 && value <= 100;
}

type PoseGoal = { type: "pose"; link: string; frame: string; pose: Matrix4 };
export type MotionGoal = PoseGoal | { type: "joints"; positions: Positions };

function poseConstraints({ link, frame, pose }: PoseGoal) {
  const { x, y, z } = new Vector3().setFromMatrixPosition(pose);
  const q = new Quaternion().setFromRotationMatrix(pose).normalize();
  const orientation = { x: q.x, y: q.y, z: q.z, w: q.w };
  const header = { frame_id: frame, stamp: zeroTime };
  const position = { x, y, z };
  return {
    position_constraints: [{ header, link_name: link, weight: 1, constraint_region: {
      primitives: [{ type: 2, dimensions: [0.001] }], primitive_poses: [{ position, orientation }],
    } }],
    orientation_constraints: [{ header, link_name: link, orientation, weight: 1,
      absolute_x_axis_tolerance: 0.01, absolute_y_axis_tolerance: 0.01, absolute_z_axis_tolerance: 0.01 }],
  };
}

export function planRequest(group: string, goal: MotionGoal, start: Positions,
                            { planner, velocity, acceleration }: PlanningOptions) {
  if (!validScale(velocity) || !validScale(acceleration)) throw new Error("Scaling must be greater than 0% and at most 100%");
  const constraints = goal.type === "pose" ? poseConstraints(goal) : {
    joint_constraints: [...goal.positions].map(([joint_name, position]) => ({
      joint_name, position, tolerance_above: JOINT_GOAL_TOLERANCE, tolerance_below: JOINT_GOAL_TOLERANCE, weight: 1,
    })),
  };
  return { motion_plan_request: {
    group_name: group,
    pipeline_id: planner?.pipeline ?? "",
    planner_id: planner?.id ?? "",
    num_planning_attempts: 1,
    allowed_planning_time: 5,
    max_velocity_scaling_factor: velocity / 100,
    max_acceleration_scaling_factor: acceleration / 100,
    start_state: robotState(start),
    goal_constraints: [constraints],
  } };
}

export type MoveItError = { val: number; message?: string };
export function moveItError(code?: MoveItError) {
  const names: Record<number, string> = {
    [-1]: "planning failed", [-2]: "invalid motion plan", [-3]: "environment changed",
    [-4]: "controller failed", [-6]: "timed out", [-7]: "preempted", [-10]: "start state in collision",
    [-12]: "goal in collision", [-15]: "invalid group", [-16]: "invalid goal constraints", [-17]: "invalid robot state",
    [-18]: "invalid link", [-21]: "frame transform failed", [-23]: "robot state stale", [-31]: "no IK solution",
  };
  return code ? `${code.message || names[code.val] || "MoveIt error"} (${code.val})` : "missing MoveIt error code";
}

export function readPlan(message: unknown, active: readonly string[], measured: Iterable<string> = active): Plan {
  const response = (message as { motion_plan_response?: {
    error_code?: MoveItError; trajectory_start?: JointState; trajectory?: Trajectory;
  } })?.motion_plan_response;
  if (response?.error_code?.val !== SUCCESS) throw new Error(moveItError(response?.error_code));
  const { trajectory, trajectory_start: startState } = response;
  const joint = startState?.joint_state;
  const path = trajectory?.joint_trajectory;
  if (!trajectory || !startState || !joint || !path?.points.length || !path.joint_names.length) {
    throw new Error("MoveIt returned an empty trajectory or starting state");
  }
  if (trajectory.multi_dof_joint_trajectory?.points.length) throw new Error("Multi-DOF trajectory preview is unsupported");
  const start = new Map<string, number>();
  for (const [i, name] of joint.name.entries()) {
    const value = joint.position[i];
    if (!Number.isFinite(value) || start.has(name)) throw new Error("Invalid trajectory starting state");
    start.set(name, value!);
  }
  if (active.some((name) => !start.has(name)) || path.joint_names.some((name) => !start.has(name)) ||
      new Set(path.joint_names).size !== path.joint_names.length) throw new Error("Incomplete trajectory joint positions");
  const times: number[] = [];
  for (const { positions, time_from_start: { sec, nanosec } } of path.points) {
    const time = sec + nanosec / 1e9;
    if (positions.length !== path.joint_names.length || !Array.from(positions).every(Number.isFinite) ||
        !Number.isFinite(time) || time < 0 || time <= (times.at(-1) ?? -1)) {
      throw new Error("Invalid trajectory waypoint timing or joint positions");
    }
    times.push(time);
  }
  const monitored = [...measured].filter((name) => start.has(name));
  return { trajectory, startState, start, monitored, times, duration: times.at(-1)! };
}

export function samplePlan(plan: Plan, time: number): Positions {
  const { joint_names: names, points } = plan.trajectory.joint_trajectory;
  let low = 0;
  let high = plan.times.length - 1;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if (plan.times[middle]! < time) low = middle + 1;
    else high = middle;
  }
  const end = points[low]!.positions;
  const t1 = plan.times[low]!;
  const t0 = plan.times[low - 1] ?? 0;
  const fraction = t1 > t0 ? Math.min(1, Math.max(0, (time - t0) / (t1 - t0))) : 1;
  const positions = new Map(plan.start);
  names.forEach((name, i) => {
    const start = points[low - 1]?.positions[i] ?? plan.start.get(name)!;
    positions.set(name, start + fraction * (end[i]! - start));
  });
  return positions;
}

export type PlanTarget = {
  serviceId: number;
  binding: object;
  revision: number;
  group: string;
  joints: readonly string[];
  continuous: ReadonlySet<string>;
  goal: MotionGoal;
  options: PlanningOptions;
  current: () => boolean;
  measured: () => Positions | undefined;
};

function sameTarget(a: PlanTarget, b: PlanTarget) {
  const goal = a.goal;
  const next = b.goal;
  const sameGoal = goal.type === "pose" ? next.type === "pose" && goal.frame === next.frame &&
    goal.link === next.link && samePose(goal.pose, next.pose) :
    next.type === "joints" && goal.positions === next.positions;
  return a.binding === b.binding && a.revision === b.revision && a.serviceId === b.serviceId &&
    a.options === b.options && sameGoal;
}

function jointDistance(name: string, actual: number | undefined, wanted: number, continuous: ReadonlySet<string>) {
  const difference = (actual ?? NaN) - wanted;
  return Math.abs(continuous.has(name) ? Math.atan2(Math.sin(difference), Math.cos(difference)) : difference);
}

function atStart(target: PlanTarget, plan: Plan) {
  const measured = target.measured();
  return measured !== undefined && plan.monitored.every((name) =>
    jointDistance(name, measured.get(name), plan.start.get(name)!, target.continuous) <= START_TOLERANCE);
}

export class MotionPlanning {
  plan?: Plan;
  message?: string;
  playing = false;
  elapsed = 0;
  private origin = 0;
  private target?: PlanTarget;
  private pending?: AbortController;

  constructor(private bridge: Pick<Bridge, "callService">, private changed: () => void) {}

  update(target?: PlanTarget) {
    const previous = this.target;
    this.target = target;
    if (previous && (!target || !sameTarget(previous, target))) {
      this.invalidate(this.pending || this.plan ? "Goal or planning settings changed. Plan again." : undefined);
    } else if (this.plan && (!target || !atStart(target, this.plan))) {
      this.invalidate("Measured starting state changed or expired. Plan again.");
    }
  }

  get canPlan() {
    return Boolean(this.target?.current() && !this.pending && this.target.measured());
  }

  get canExecute() {
    return Boolean(this.plan && this.target?.current() && atStart(this.target, this.plan));
  }

  async request() {
    const target = this.target;
    const start = target?.measured();
    if (!target?.current() || !start || this.pending) return;
    this.invalidate();
    const pending = this.pending = new AbortController();
    this.message = "Planning…";
    this.changed();
    try {
      const reply = await this.bridge.callService(target.serviceId,
        planRequest(target.group, target.goal, start, target.options), pending.signal);
      if (pending.signal.aborted || !target.current() || !this.target || !sameTarget(this.target, target)) return;
      const plan = readPlan(reply, target.joints, start.keys());
      if (!atStart(target, plan)) throw new Error("Measured state moved while planning. Plan again.");
      if (target.goal.type === "joints") {
        const end = samplePlan(plan, plan.duration);
        for (const [name, position] of target.goal.positions) {
          // Cartesian planners such as LIN can reach the same pose using a different IK branch.
          if (!(jointDistance(name, end.get(name), position, target.continuous) <= JOINT_GOAL_TOLERANCE + 1e-9)) {
            throw new Error("Trajectory ends outside the requested joint tolerance for " + name);
          }
        }
      }
      this.plan = plan;
      this.message = undefined;
      this.playing = plan.duration > 0;
      this.origin = performance.now();
    } catch (error) {
      if (!pending.signal.aborted && target.current()) this.message = "Planning failed · " + errorMessage(error);
    } finally {
      if (this.pending === pending) this.pending = undefined;
      this.changed();
    }
  }

  invalidate(reason?: string) {
    this.message = reason;
    this.pending?.abort();
    this.pending = undefined;
    this.plan = undefined;
    this.elapsed = 0;
    this.playing = false;
  }

  tick(now: number) {
    if (this.playing && this.plan) this.elapsed = Math.max(0, (now - this.origin) / 1000) % this.plan.duration;
  }

  pauseOrPlay() {
    if (!this.plan?.duration) return;
    this.playing = !this.playing;
    if (this.playing) this.origin = performance.now() - this.elapsed * 1000;
    this.changed();
  }

  seek(time: number) {
    if (!this.plan || !Number.isFinite(time)) return;
    this.playing = false;
    this.elapsed = Math.max(0, Math.min(this.plan.duration, time));
    this.changed();
  }

  take() {
    if (!this.canExecute) return undefined;
    const plan = this.plan;
    this.invalidate();
    return plan;
  }
}
