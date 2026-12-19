import { Matrix4 } from "three";
import { expect, it, vi } from "vitest";
import { DEFAULT_PLANNING, MotionPlanning, planRequest, plannerChoices, readPlan, samplePlan,
  type PlanTarget } from "../src/planning";

const trajectory = {
  joint_trajectory: { joint_names: ["axis"], points: [
    { positions: new Float64Array([0.4]), time_from_start: { sec: 1, nanosec: 0 } },
    { positions: new Float64Array([1]), time_from_start: { sec: 3, nanosec: 0 } },
  ] },
};
const reply = {
  motion_plan_response: {
    error_code: { val: 1 },
    trajectory_start: { joint_state: { name: ["axis", "aux"], position: new Float64Array([0, 0.3]) } },
    trajectory,
  },
};

it("builds pose constraints from the selected link and measured start with independent scaling", () => {
  const options = { ...DEFAULT_PLANNING, planner: { pipeline: "pilz", id: "LIN" }, acceleration: 42 };
  const goal = { type: "pose", link: "tool", frame: "base", pose: new Matrix4().setPosition(1, 2, 3) } as const;
  const request = planRequest("arm", goal, new Map([["axis", 0.2]]), options);
  expect(request.motion_plan_request).toMatchObject({
    planner_id: "LIN", pipeline_id: "pilz", group_name: "arm",
    max_velocity_scaling_factor: 0.1, max_acceleration_scaling_factor: 0.42,
    start_state: { is_diff: true, joint_state: { name: ["axis"], position: [0.2] } },
    goal_constraints: [{ position_constraints: [{ link_name: "tool", header: { frame_id: "base" },
      constraint_region: { primitive_poses: [{ position: { x: 1, y: 2, z: 3 } }] } }],
    orientation_constraints: [{ link_name: "tool", header: { frame_id: "base" }, orientation: { x: 0, y: 0, z: 0, w: 1 } }] }],
  });
  for (const velocity of [NaN, -1, 0, 100.1]) {
    expect(() => planRequest("arm", goal, new Map(), { ...options, velocity })).toThrow(/Scaling/);
  }
  expect(plannerChoices({ planner_interfaces: [{ pipeline_id: "ompl", planner_ids: ["arm[RRTConnect]", "arm"] },
    { pipeline_id: "pilz", planner_ids: ["PTP", "LIN", "PTP"] }] })).toEqual(expect.arrayContaining([
    { pipeline: "ompl", group: "arm", id: "RRTConnect" }, { pipeline: "pilz", id: "LIN" }, { pipeline: "pilz", id: "PTP" },
  ]));
});

it("retains MoveIt's response and interpolates from its start using time-from-start", () => {
  const plan = readPlan(reply, ["axis", "aux"]);
  expect(plan.startState).toBe(reply.motion_plan_response.trajectory_start);
  expect(plan.trajectory).toBe(trajectory);
  expect(plan.duration).toBe(3);
  expect([...samplePlan(plan, 0)]).toEqual([["axis", 0], ["aux", 0.3]]);
  expect([...samplePlan(plan, 0.5)]).toEqual([["axis", 0.2], ["aux", 0.3]]);
  expect(samplePlan(plan, 2).get("axis")).toBeCloseTo(0.7);
  expect(samplePlan(plan, 3).get("axis")).toBe(1);
  expect(() => readPlan(reply, ["absent"])).toThrow(/Incomplete/);
  expect(() => readPlan({ motion_plan_response: { error_code: { val: -31 } } }, ["axis"])).toThrow(/no IK solution/);
});

it("discards superseded plans, loops and scrubs, and invalidates on measured drift or stale data", async () => {
  const start = new Map([["axis", 0], ["aux", 0.3]]);
  let measured: ReadonlyMap<string, number> | undefined = start;
  const target: PlanTarget = {
    serviceId: 1, binding: {}, revision: 0, group: "arm", joints: ["axis"], continuous: new Set(["axis"]),
    goal: { type: "pose", link: "tool", frame: "base", pose: new Matrix4() }, options: DEFAULT_PLANNING,
    current: () => true, measured: () => measured,
  };
  let respond!: (value: unknown) => void;
  const callService = vi.fn(() => new Promise((resolve) => { respond = resolve; }));
  const planning = new MotionPlanning({ callService }, () => {});
  planning.update(target);
  const obsolete = planning.request();
  const duplicate = planning.request();
  expect(callService).toHaveBeenCalledTimes(1);
  planning.update({ ...target, revision: 1, options: { ...DEFAULT_PLANNING, acceleration: 11 } });
  respond(reply);
  await obsolete;
  await duplicate;
  expect(planning.plan).toBeUndefined();

  planning.update(target);
  const pending = planning.request();
  respond(reply);
  await pending;
  expect(planning.canExecute).toBe(true);
  expect(planning.playing).toBe(true);
  planning.tick(performance.now() + 3600);
  expect(planning.elapsed).toBeCloseTo(0.6, 1);
  planning.seek(2.5);
  expect(planning.playing).toBe(false);
  expect(planning.elapsed).toBe(2.5);
  planning.pauseOrPlay();
  expect(planning.playing).toBe(true);

  measured = new Map(start).set("axis", 2 * Math.PI - 0.001);
  planning.update(target);
  expect(planning.canExecute).toBe(true);
  measured = new Map(start).set("aux", 0.32);
  expect(planning.take()).toBeUndefined();
  planning.update(target);
  expect(planning.plan).toBeUndefined();
  expect(planning.message).toContain("starting state changed");
  measured = undefined;
  expect(planning.canPlan).toBe(false);
});

it("plans from literal joint constraints and refuses a trajectory ending in a different configuration", async () => {
  const start = new Map([["axis", 0]]);
  const positions = new Map([["axis", 1]]);
  const goal = { type: "joints", positions } as const;
  const options = { ...DEFAULT_PLANNING, planner: { pipeline: "pilz", id: "LIN" } };
  expect(planRequest("arm", goal, start, options).motion_plan_request.goal_constraints).toEqual([{
    joint_constraints: [{ joint_name: "axis", position: 1, tolerance_above: 0.001, tolerance_below: 0.001, weight: 1 }],
  }]);
  const callService = vi.fn(async () => reply);
  const planning = new MotionPlanning({ callService }, () => {});
  const target: PlanTarget = {
    serviceId: 1, binding: {}, revision: 0, group: "arm", joints: ["axis"], continuous: new Set(["axis"]),
    goal, options, current: () => true, measured: () => start,
  };
  planning.update(target);
  await planning.request();
  expect(planning.canExecute).toBe(true);

  planning.update({ ...target, goal: { type: "joints", positions: new Map([["axis", 1.05]]) } });
  expect(planning.canExecute).toBe(false);
  await planning.request();
  expect(planning.plan).toBeUndefined();
  expect(planning.message).toContain("outside the requested joint tolerance for axis");

  planning.update({ ...target, goal: { type: "joints", positions: new Map([["axis", 1 + 2 * Math.PI]]) } });
  await planning.request();
  expect(planning.canExecute).toBe(true);
});
