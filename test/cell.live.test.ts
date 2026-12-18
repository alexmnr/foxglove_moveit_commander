import "./urdfDom";
import { Quaternion, Vector3 } from "three";
import URDFLoader from "urdf-loader";
import { expect, it, vi } from "vitest";
import { Bridge } from "../src/bridge";
import { discoverTopics } from "../src/models";
import { MeasuredRobot, TransformTree, type Transform } from "../src/transforms";

const url = process.env.FOXGLOVE_CELL_URL;
const names = ["ur20", "nex10", "rgt"];
const topics = names.map((name) => "/" + name + "/robot_description");

it.skipIf(!url)("places the live cell's URDF links at their TF poses using read-only bridge subscriptions", async () => {
  const bridge = new Bridge(url!);
  const stop: (() => void)[] = [];
  bridge.start();
  try {
    await vi.waitFor(() => {
      const state = bridge.getSnapshot();
      expect(discoverTopics(state)).toEqual(expect.arrayContaining(topics));
      expect(state.channels.map((c) => c.topic)).toEqual(expect.arrayContaining(["/tf", "/tf_static"]));
    }, { timeout: 10000 });

    const tree = new TransformTree();
    const transforms = new Map<string, Transform>();
    const descriptions = new Map<string, string>();
    const errors: string[] = [];
    for (const name of [...topics, "/tf_static", "/tf"]) {
      const channel = bridge.getSnapshot().channels.find((c) => c.topic === name)!;
      stop.push(bridge.listen(channel, (message) => {
        if (topics.includes(name)) {
          descriptions.set(name, (message as { data: string }).data);
        } else {
          const batch = (message as { transforms: Transform[] }).transforms;
          tree.update(batch, name === "/tf_static");
          for (const tf of batch) transforms.set(tf.child_frame_id, tf);
        }
      }, (error) => errors.push(error)));
    }

    const loader = new URDFLoader();
    loader.parseVisual = false; // Validate kinematics here. Mesh decoding requires a browser.
    await vi.waitFor(() => {
      expect(descriptions.size).toBe(3);
      expect(transforms.has("ur20_tool0")).toBe(true);
      expect(transforms.has("nex10_tool0")).toBe(true);
      expect(transforms.has("grinder")).toBe(true);
      for (const xml of descriptions.values()) {
        const robot = loader.parse(xml);
        const model = new MeasuredRobot(robot);
        expect(model.place(tree, "world", "")).toEqual([]);
        for (const [name, link] of Object.entries(robot.links)) {
          // Independently walk raw ROS edges from the link back to world.
          const expected = new Vector3();
          const rotation = new Quaternion();
          let frame = name;
          const visited = new Set<string>();
          while (frame !== "world") {
            expect(visited.has(frame), frame).toBe(false);
            visited.add(frame);
            const edge = transforms.get(frame);
            expect(edge, frame).toBeDefined();
            const { translation: t, rotation: q } = edge!.transform;
            const parent = new Quaternion(q.x, q.y, q.z, q.w).normalize();
            expected.applyQuaternion(parent).add(new Vector3(t.x, t.y, t.z));
            rotation.premultiply(parent);
            frame = edge!.header.frame_id;
          }
          expect(link.getWorldPosition(new Vector3()).distanceTo(expected), name).toBeLessThan(1e-6);
          expect(link.getWorldQuaternion(new Quaternion()).angleTo(rotation), name).toBeLessThan(1e-6);
        }
      }
    }, { timeout: 10000, interval: 200 });
    expect(errors).toEqual([]);
    for (const name of ["ur20", "nex10"]) {
      const node = "/" + name + "/robot_state_publisher";
      const service = bridge.getSnapshot().services.find((s) => s.name === node + "/get_parameters")!;
      const reply = await bridge.callService(service.id, { names: ["robot_description"] });
      expect(reply).toMatchObject({ values: [{ type: 4, string_value: descriptions.get("/" + name + "/robot_description") }] });
    }
  } finally {
    stop.forEach((unsubscribe) => unsubscribe());
    bridge.stop();
  }
}, 35000);
