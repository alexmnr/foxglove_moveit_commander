import { describe, expect, it } from "vitest";
import { readIncludeHidden } from "../src/bridge";
import { readSettings, VIEW_DEFAULTS } from "../src/settings";

describe("active Foxglove source", () => {
  it.each([true, false])("reads a boolean include_hidden value of %s", (enabled) => {
    expect(readIncludeHidden({ values: [{ type: 1, bool_value: enabled }] })).toBe(enabled);
  });

  it("leaves missing and non-boolean bridge parameters unverified", () => {
    expect(readIncludeHidden(undefined)).toBeUndefined();
    expect(readIncludeHidden({ values: [] })).toBeUndefined();
    expect(readIncludeHidden({ values: [{ type: 0, bool_value: false }] })).toBeUndefined();
  });

  it("restores a cleared display frame and ignores obsolete settings", () => {
    expect(readSettings({ frame: "", bridgeNode: "/cell/foxglove_bridge", tf: "/cell/tf", tfStatic: "/cell/tf_static" }))
      .toEqual({ frame: "", ...VIEW_DEFAULTS, models: [] });
    expect(readSettings({}).frame).toBe("world");
  });
});
