import { describe, expect, it } from "vitest";
import { readBridgeNode } from "../src/settings";
import { readIncludeHidden } from "../src/source";

describe("active Foxglove source", () => {
  it.each([true, false])("reads a boolean include_hidden value of %s", (enabled) => {
    expect(readIncludeHidden({ values: [{ type: 1, bool_value: enabled }] })).toBe(enabled);
  });

  it("leaves missing and non-boolean bridge parameters unverified", () => {
    expect(readIncludeHidden(undefined)).toBeUndefined();
    expect(readIncludeHidden({ values: [] })).toBeUndefined();
    expect(readIncludeHidden({ values: [{ type: 0, bool_value: false }] })).toBeUndefined();
  });

  it("accepts a saved bridge node and uses the default for older layouts", () => {
    expect(readBridgeNode({ bridgeNode: "/cell/foxglove_bridge" })).toBe("/cell/foxglove_bridge");
    expect(readBridgeNode({ bridgeUrl: "ws://test:8765" })).toBe("/foxglove_bridge");
    expect(readBridgeNode({ bridgeNode: "/cell//foxglove_bridge" })).toBe("/foxglove_bridge");
  });
});
