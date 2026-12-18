import "./urdfDom";
import { Group, Matrix4, Quaternion, Vector3 } from "three";
import URDFLoader from "urdf-loader";
import { expect, it, vi } from "vitest";
import { Bridge, topic } from "../src/bridge";
import { GoalSession } from "../src/goal";
import { ikRequest, ikResult } from "../src/ik";
import { IkPreview } from "../src/ikPreview";
import { MoveItDiscovery } from "../src/moveit";
import { MeasuredRobot, TransformTree, type Transform } from "../src/transforms";

const url = process.env.FOXGLOVE_IK_URL;
const foldedSeeds = {
  ur20: [-3.12515, -3.24722, -2.99221, 3.36417, -2.76370, 4.00746],
  nex10: [-2.90049, 2.46943, 1.50184, 1.64247, 0.58765, 4.67972],
};

it.skipIf(!url)("validates reachable, unreachable, near-singular and self-colliding goals on both mock arms", async () => {
  const bridge = new Bridge(url!);
  const tree = new TransformTree();
  const discovery = new MoveItDiscovery(bridge, () => {});
  const subscriptions = [bridge.subscribe(() => discovery.sync(bridge.getSnapshot()))];
  bridge.start();
  try {
    const robots = ["ur20", "nex10"] as const;
    await vi.waitFor(() => {
      for (const robot of robots) {
        const server = discovery.report([]).find(({ namespace }) => namespace === "/" + robot);
        expect(server?.groups.find(({ name }) => name === robot + "_manipulator")?.missingJoints).toEqual([]);
      }
    }, { timeout: 10000 });
    const state = bridge.getSnapshot();
    for (const name of ["/tf_static", "/tf"]) {
      subscriptions.push(bridge.listen(topic(state, name, "tf2_msgs/msg/TFMessage")!, (message) => {
        tree.update((message as { transforms: Transform[] }).transforms, name === "/tf_static");
      }, (error) => { throw new Error(error); }));
    }

    for (const robot of robots) {
      const server = discovery.report([]).find(({ namespace }) => namespace === "/" + robot)!;
      const { group, root, serviceId, seed } = discovery.kinematics(server.id, robot + "_manipulator")!;
      await vi.waitFor(() => expect(tree.resolve(root)(group.tip)).toBeDefined(), { timeout: 5000 });
      const current = tree.resolve(root)(group.tip)!;
      const goal = new GoalSession(group.tip, root, () => {});
      const measurement = { current, descendants: new Map(), references: new Map() };
      goal.edit("tcp", "offset");
      goal.edit("offsetXYZ", [0.08, -0.04, 0.03]);
      goal.edit("offsetRPY", [20, 0, -10]);
      goal.observe(measurement);

      const solve = async (pose: Matrix4, positions: ReadonlyMap<string, number> = seed()!) => {
        const response = await bridge.callService(serviceId, ikRequest(group.name, group.tip, root, pose, positions));
        return ikResult(response, group.joints);
      };
      const atCurrent = await solve(goal.linkPose!);
      expect(atCurrent, robot + " current TCP").toHaveProperty("joints");
      if (!("joints" in atCurrent)) throw new Error(atCurrent.message);

      const authored = state.services.find(({ name }) => name === server.node + "/get_parameters")!;
      const urdf = await bridge.callService(authored.id, { names: ["robot_description"] }) as {
        values: { string_value: string }[];
      };
      const loader = new URDFLoader();
      loader.parseVisual = false;
      const model = new MeasuredRobot(loader.parse(urdf.values[0]!.string_value));
      expect(model.place(tree, root, "")).toEqual([]);

      const start = goal.pose!.clone();
      let found = false;
      for (const direction of [[1, 0, 0], [-1, 0, 0], [0, 0, 1], [0, 0, -1]]) {
        const position = new Vector3().setFromMatrixPosition(start).addScaledVector(new Vector3(...direction), 0.01);
        goal.setPose(start.clone().setPosition(position));
        const moved = await solve(goal.linkPose!, atCurrent.joints);
        if (!("joints" in moved)) continue;
        const preview = new IkPreview(model.robot, moved.joints, new Group());
        const link = preview.robot.links[group.tip]!;
        expect(link.getWorldPosition(new Vector3()).distanceTo(new Vector3().setFromMatrixPosition(goal.linkPose!)))
          .toBeLessThan(0.001);
        expect(link.getWorldQuaternion(new Quaternion()).angleTo(new Quaternion().setFromRotationMatrix(goal.linkPose!)))
          .toBeLessThan(0.005);
        preview.dispose();
        found = true;
        break;
      }
      expect(found, robot + " nearby TCP edit").toBe(true);

      const unreachable = await solve(goal.linkPose!.setPosition(20, 20, 20), atCurrent.joints);
      expect(unreachable, robot + " unreachable goal").toMatchObject({ state: "failed" });

      const fk = state.services.find(({ name }) => name === server.namespace + "/compute_fk")!;
      const validity = state.services.find(({ name }) => name === server.namespace + "/check_state_validity")!;
      const robotState = (positions: ReadonlyMap<string, number>) => ({
        is_diff: true, joint_state: { name: [...positions.keys()], position: [...positions.values()] },
      });
      const check = async (positions: ReadonlyMap<string, number>) =>
        await bridge.callService(validity.id, { group_name: group.name, robot_state: robotState(positions) }) as {
          valid: boolean; contacts: { contact_body_1: string; contact_body_2: string }[];
        };
      const forward = async (positions: ReadonlyMap<string, number>) => {
        type XYZ = { x: number; y: number; z: number };
        const reply = await bridge.callService(fk.id, {
          header: { frame_id: root }, fk_link_names: [group.tip], robot_state: robotState(positions),
        }) as { error_code: { val: number }; pose_stamped: { pose: { position: XYZ; orientation: XYZ & { w: number } } }[] };
        expect(reply.error_code.val).toBe(1);
        const { position: p, orientation: q } = reply.pose_stamped[0]!.pose;
        return new Matrix4().makeRotationFromQuaternion(new Quaternion(q.x, q.y, q.z, q.w)).setPosition(p.x, p.y, p.z);
      };

      const wrist = group.joints.find((name) => name.endsWith(robot === "ur20" ? "wrist_2_joint" : "joint_5"))!;
      expect(wrist).toBeTruthy();
      const nearSingular = new Map(atCurrent.joints).set(wrist, 0.01);
      expect((await check(nearSingular)).valid, robot + " near-singular seed").toBe(true);
      expect(await solve(await forward(nearSingular), nearSingular), robot + " near-singular goal").toHaveProperty("joints");

      // MoveIt may reject the folded pose or find another collision-free branch.
      const folded = new Map(group.joints.map((name, index) => [name, foldedSeeds[robot][index]!]));
      const pose = await forward(folded);
      const uncheckedRequest = ikRequest(group.name, group.tip, root, pose, folded);
      uncheckedRequest.ik_request.avoid_collisions = false;
      const unchecked = ikResult(await bridge.callService(serviceId, uncheckedRequest), group.joints);
      if (!("joints" in unchecked)) throw new Error(unchecked.message);
      const { contacts } = await check(unchecked.joints);
      expect(contacts.some(({ contact_body_1, contact_body_2 }) =>
        model.robot.links[contact_body_1] && model.robot.links[contact_body_2]), robot + " self-contact").toBe(true);
      const checked = await solve(pose, folded);
      if ("joints" in checked) expect((await check(checked.joints)).valid).toBe(true);
      else expect(checked.state).toBe("failed");
    }
  } finally {
    subscriptions.forEach((stop) => stop());
    discovery.dispose();
    bridge.stop();
  }
}, 25000);
