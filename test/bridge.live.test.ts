import { expect, it, vi } from "vitest";
import { Bridge, LIST_PARAMETERS, canCallCdr, diagnoseBridge } from "../src/bridge";

const url = process.env.FOXGLOVE_TEST_URL;

it.skipIf(!url)("discovers Jazzy schemas, checks hidden actions, reads a parameter, fetches an asset and calls a read-only service", async () => {
  const bridge = new Bridge(url!);
  bridge.start();
  try {
    const expectHidden = process.env.FOXGLOVE_TEST_HIDDEN !== "false";
    await vi.waitFor(() => {
      const state = bridge.getSnapshot();
      expect(state.status).toBe("connected");
      expect(state.includeHidden).toBe(expectHidden);
      expect(state.channels.find(({ topic }) => topic === "/parameter_events")).toMatchObject({
        schemaName: "rcl_interfaces/msg/ParameterEvent",
        schema: expect.stringContaining("Parameter[] new_parameters"),
      });
      expect(state.services.find(({ name }) => name === "/fibonacci_action_server/list_parameters")?.type).toBe(LIST_PARAMETERS);
      if (expectHidden) {
        expect(state.channels.some(({ topic }) => topic === "/fibonacci/_action/feedback")).toBe(true);
        expect(state.services.some(({ name }) => name === "/fibonacci/_action/send_goal")).toBe(true);
      }
    }, { timeout: 10_000 });

    const state = bridge.getSnapshot();
    expect(state.protocol).toBe("foxglove.sdk.v1");
    expect(state.info?.metadata?.ROS_DISTRO).toBe("jazzy");
    const diagnostic = diagnoseBridge(state);
    expect(diagnostic.missing).toEqual([]);
    expect(diagnostic.cdr).toBe(true);
    expect(diagnostic.actionEndpointCount > 0).toBe(expectHidden);
    expect(await bridge.getParameters(["/fibonacci_action_server.use_sim_time"])).toEqual([
      { name: "/fibonacci_action_server.use_sim_time", value: false },
    ]);

    const uri = "package://ynx_description/urdf/nex10/nex10.urdf.xacro";
    const asset = await bridge.fetchAsset(uri);
    expect(new TextDecoder().decode(asset)).toContain('<robot name="nex10"');
    await expect(bridge.fetchAsset("package://ynx_description/missing-phase1-file.xacro")).rejects.toThrow();

    const service = state.services.find(({ name }) => name === "/foxglove_bridge/list_parameters");
    expect(service && canCallCdr(service)).toBe(true);
    expect(await bridge.callService(service!.id, { prefixes: [], depth: 0n })).toMatchObject({
      result: { names: expect.arrayContaining(["include_hidden", "port"]) },
    });
  } finally {
    bridge.stop();
  }
}, 25_000);
