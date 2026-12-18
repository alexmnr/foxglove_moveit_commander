import "./urdfDom";
import { expect, it, vi } from "vitest";
import { Bridge } from "../src/bridge";
import { MoveItDiscovery } from "../src/moveit";

const cell = process.env.FOXGLOVE_CELL_URL;
const demo = process.env.FOXGLOVE_DEMO_URL;

async function observe(url: string, check: (discovery: MoveItDiscovery) => Promise<void>) {
  const bridge = new Bridge(url);
  const discovery = new MoveItDiscovery(bridge, () => {});
  const stop = bridge.subscribe(() => discovery.sync(bridge.getSnapshot()));
  bridge.start();
  try {
    await vi.waitFor(() => expect(bridge.getSnapshot().status).toBe("connected"), { timeout: 10000 });
    await check(discovery);
  } finally {
    stop();
    discovery.dispose();
    bridge.stop();
  }
}

it.skipIf(!cell)("discovers both live MoveIt servers and their complete joint states without sending goals", async () => {
  await observe(cell!, async (discovery) => {
    await vi.waitFor(() => {
      const instances = discovery.report([]);
      for (const robot of ["ur20", "nex10"]) {
        const ns = "/" + robot;
        const instance = instances.find((entry) => entry.namespace === ns);
        expect(instance).toMatchObject({
          robot, node: ns + "/move_group", ik: ns + "/compute_ik", plan: ns + "/plan_kinematic_path",
          execution: ns + "/execute_trajectory", jointTopic: ns + "/joint_states",
          groups: [{ name: robot + "_manipulator", tip: robot + "_tool0",
            solver: expect.stringContaining("KDL"), missingJoints: [] }],
        });
        expect(instance!.groups[0]!.joints).toHaveLength(6);
      }
      expect(instances.some((entry) => entry.namespace === "/rgt" || entry.namespace === "/gripper")).toBe(false);
    }, { timeout: 15000, interval: 250 });
  });
}, 20000);

it.skipIf(!demo)("discovers a late UR MoveIt demo, withdraws it, and reads the restarted server", async () => {
  await observe(demo!, async (discovery) => {
    const ready = async () => {
      await vi.waitFor(() => {
        expect(discovery.report([])).toMatchObject([{
          namespace: "", ik: "/compute_ik", plan: "/plan_kinematic_path",
          groups: [{ name: "ur_manipulator", tip: "tool0", solver: expect.stringContaining("KDL"), missingJoints: [] }],
        }]);
      }, { timeout: 90000, interval: 250 });
      return discovery.report([])[0]!.id;
    };
    await new Promise((resolve) => setTimeout(resolve, 1500));
    expect(discovery.report([])).toEqual([]);
    console.info("Bridge connected. Start the demo move_group.");
    const first = await ready();
    console.info("Demo ready. Stop the demo move_group.");
    await vi.waitFor(() => expect(discovery.report([])).toEqual([]), { timeout: 90000, interval: 250 });
    console.info("Demo withdrawn. Restart the demo move_group.");
    expect(await ready()).not.toBe(first);
  });
}, 280000);
