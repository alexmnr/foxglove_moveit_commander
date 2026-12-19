import "./urdfDom";
import { Vector3 } from "three";
import { expect, it, vi } from "vitest";
import { Bridge, topic } from "../src/bridge";
import { MotionExecution } from "../src/execution";
import { MoveItDiscovery } from "../src/moveit";
import { DEFAULT_PLANNING, defaultPlanner, MotionPlanning, samplePlan, type PlanningOptions } from "../src/planning";
import { TransformTree, type Transform } from "../src/transforms";

const cell = process.env.FOXGLOVE_MOCK_CELL_URL;
const demo = process.env.FOXGLOVE_MOCK_DEMO_URL;

async function exercise(url: string, namespaces: string[], pilz: boolean) {
  const bridge = new Bridge(url);
  const discovery = new MoveItDiscovery(bridge, () => {});
  const tree = new TransformTree();
  const stops = [bridge.subscribe(() => discovery.sync(bridge.getSnapshot()))];
  const execution = new MotionExecution(() => {});
  const wait = { timeout: 15000, interval: 50 };
  execution.connect(bridge);
  bridge.start();
  try {
    await vi.waitFor(() => {
      const reports = discovery.report([]);
      for (const namespace of namespaces) {
        const arm = reports.find((entry) => entry.namespace === namespace);
        expect(arm?.groups.find(({ name }) => name.endsWith("manipulator"))?.missingJoints).toEqual([]);
        expect(arm?.planners?.some(({ id }) => pilz ? id === "LIN" : !!id)).toBe(true);
      }
      for (const name of ["/tf_static", "/tf"]) expect(topic(bridge.getSnapshot(), name, "tf2_msgs/msg/TFMessage")).toBeDefined();
    }, wait);
    for (const name of ["/tf_static", "/tf"]) {
      stops.push(bridge.listen(topic(bridge.getSnapshot(), name, "tf2_msgs/msg/TFMessage")!, (message) => {
        tree.update((message as { transforms: Transform[] }).transforms, name === "/tf_static");
      }, (error) => { throw new Error(error); }));
    }

    for (const namespace of namespaces) {
      const server = discovery.report([]).find((entry) => entry.namespace === namespace)!;
      const arm = server.groups.find(({ name }) => name.endsWith("manipulator"))!;
      const { group, root } = discovery.kinematics(server.id, arm.name)!;
      const liveArm = () => {
        const latest = discovery.report([]).find((entry) => entry.namespace === namespace);
        return latest && discovery.kinematics(latest.id, arm.name);
      };
      const measured = () => liveArm()?.measured();
      await vi.waitFor(() => expect(tree.resolve(root)(group.tip)).toBeDefined(), wait);
      const selectedPlanner = (id: string) => server.planners!.find((entry) => entry.id === id &&
        (!entry.group || entry.group === group.name));
      const planning = new MotionPlanning(bridge, () => {});
      const current = () => tree.resolve(root)(group.tip)!;
      const request = async (pose = current(), options: PlanningOptions = DEFAULT_PLANNING) => {
        await vi.waitFor(() => {
          expect(liveArm()?.plan).toBeDefined();
          expect(measured()).toBeDefined();
        }, wait);
        planning.update({ serviceId: liveArm()!.plan!.id, binding: {}, revision: 0,
          group: group.name, joints: group.joints, continuous: new Set(),
          goal: { type: "pose", link: group.tip, frame: root, pose }, options, current: () => true, measured });
        await planning.request();
        return planning.plan;
      };
      const initial = current().clone();
      await vi.waitFor(() => expect(measured()).toBeDefined(), wait);
      const start = measured()!;
      const ptp = pilz ? selectedPlanner("PTP") :
        server.planners!.find((planner) => planner.pipeline === "ompl" && planner.id === "");
      expect(ptp).toBeDefined();
      const lin = pilz ? selectedPlanner("LIN") : ptp;
      let goal = initial;
      for (const delta of [[0, 0, 0.04], [0, 0, -0.04], [0.04, 0, 0], [-0.04, 0, 0], [0, 0.04, 0], [0, -0.04, 0]]) {
        goal = initial.clone().setPosition(new Vector3().setFromMatrixPosition(initial).add(new Vector3(...delta)));
        const plan = await request(goal, { ...DEFAULT_PLANNING, planner: ptp });
        if (plan && plan.duration > 0.05) {
          const final = samplePlan(plan, plan.duration);
          if (group.joints.every((joint) => Math.abs(final.get(joint)! - start.get(joint)!) < 0.35)) break;
        }
        planning.invalidate();
      }
      expect(planning.plan, namespace + " " + planning.message).toBeDefined();
      if (pilz) {
        await request(goal, { ...DEFAULT_PLANNING, planner: defaultPlanner(server.planners!, server.defaultPipeline) });
        expect(planning.plan, namespace + " default pipeline · " + planning.message).toBeDefined();
      }
      await request(initial.clone().setPosition(20, 20, 20), { ...DEFAULT_PLANNING, planner: ptp });
      expect(planning.plan).toBeUndefined();
      expect(planning.message).toMatch(/Planning failed/);

      const normal = await request(goal, { ...DEFAULT_PLANNING, planner: lin });
      expect(normal, namespace + " " + planning.message).toBeDefined();
      if (pilz) {
        const velocityOnly = await request(goal, { ...DEFAULT_PLANNING, planner: lin, velocity: 1 });
        expect(velocityOnly?.duration).toBeGreaterThan(normal!.duration);
        const accelerationOnly = await request(goal, { ...DEFAULT_PLANNING, planner: lin, acceleration: 0.2 });
        expect(accelerationOnly?.duration).toBeGreaterThan(normal!.duration);
      }
      const slow = await request(goal, { planner: lin, velocity: 1, acceleration: 1 });
      expect(slow, namespace + " " + planning.message).toBeDefined();
      if (pilz) expect(slow!.duration).toBeGreaterThan(normal!.duration);
      expect(group.joints.some((joint) => Math.abs(samplePlan(slow!, slow!.duration).get(joint)! - start.get(joint)!) > 0.01)).toBe(true);

      execution.select(server.node);
      await vi.waitFor(() => expect(execution.state.canExecute, execution.state.unavailable).toBe(true), wait);
      execution.execute(() => planning.take());
      await vi.waitFor(() => expect(execution.state.message).toBe("Execution succeeded"), {
        ...wait, timeout: Math.max(wait.timeout, slow!.duration * 1500 + 5000),
      });
      expect(planning.plan).toBeUndefined();
      await vi.waitFor(() => {
        expect(new Vector3().setFromMatrixPosition(current()).distanceTo(new Vector3().setFromMatrixPosition(goal))).toBeLessThan(0.007);
      }, wait);

      const returnPlan = await request(initial, { planner: lin, velocity: 1, acceleration: 1 });
      expect(returnPlan, namespace + " " + planning.message).toBeDefined();
      const beforeStop = measured()!;
      execution.execute(() => planning.take());
      await vi.waitFor(() => {
        expect(execution.state.canStop, execution.state.message).toBe(true);
        expect(group.joints.some((joint) => Math.abs(measured()?.get(joint)! - beforeStop.get(joint)!) > 0.001)).toBe(true);
      }, wait);
      execution.stop();
      await vi.waitFor(() => expect(execution.state.message).toBe("Execution stopped"), wait);
      expect(execution.state.busy).toBe(false);
      expect(new Vector3().setFromMatrixPosition(current()).distanceTo(new Vector3().setFromMatrixPosition(initial))).toBeGreaterThan(0.003);
      console.info(`${namespace || "/"}: executed ${lin?.id || lin?.pipeline}, stopped its return trajectory, and tracked the action result`);

      if (pilz && namespace === namespaces.at(-1)) {
        const reconnectPlan = await request(initial, { planner: lin, velocity: 0.5, acceleration: 0.5 });
        expect(reconnectPlan, planning.message).toBeDefined();
        execution.execute(() => planning.take());
        await vi.waitFor(() => expect(execution.state.canStop, execution.state.message).toBe(true), wait);
        bridge.stop();
        expect(execution.state.message).toContain("outcome unknown");
        bridge.start();
        await vi.waitFor(() => expect(execution.state.message).toBe("Execution succeeded"), {
          ...wait, timeout: Math.max(wait.timeout, reconnectPlan!.duration * 1500 + 5000),
        });
        console.info(`${namespace}: recovered the action result after closing and reconnecting the panel's WebSocket`);
      }
    }
  } finally {
    stops.forEach((stop) => stop());
    execution.dispose();
    discovery.dispose();
    bridge.stop();
  }
}

it.skipIf(!cell)("plans, executes and stops both mock cell arms through Foxglove Bridge", async () => {
  await exercise(cell!, ["/ur20", "/nex10"], true);
}, 120000);

it.skipIf(!demo)("plans, executes and stops a standard mock MoveIt demo through Foxglove Bridge", async () => {
  await exercise(demo!, [""], false);
}, 90000);
