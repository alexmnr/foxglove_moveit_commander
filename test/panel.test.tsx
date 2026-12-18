// @vitest-environment jsdom
import type { Immutable, PanelExtensionContext, SettingsTree, SettingsTreeAction } from "@foxglove/extension";
import { act, useEffect } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";
import { EMPTY_REPORT, type SceneReport } from "../src/models";
import type { MoveItReport } from "../src/moveit";
import { Panel } from "../src/panel";
import { VIEW_DEFAULTS } from "../src/settings";

let update: (value: SceneReport) => void;
vi.mock("../src/viewport", () => ({
  Viewport: ({ report }: { report: (value: SceneReport) => void }) => {
    useEffect(() => {
      update = report;
      report({ ...EMPTY_REPORT, topics: ["/nex10/robot_description", "/ur20/robot_description"] });
    }, [report]);
    return null;
  },
}));

it("selects a late MoveIt server, maps ambiguous models, and clears obsolete groups, links and instances", async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  vi.stubGlobal("matchMedia", () => ({ matches: false }));
  let editor: Immutable<SettingsTree>;
  const context = {
    watch: vi.fn(), saveState: vi.fn(),
    updatePanelSettingsEditor: (tree: Immutable<SettingsTree>) => { editor = tree; },
  } as unknown as PanelExtensionContext;
  const root = createRoot(document.createElement("div"));
  const fields = () => editor.nodes.moveit!.fields!;
  const status = () => editor.nodes.moveit!.children?.status?.children;
  const select = (field: string, value: string) => act(() => {
    editor.actionHandler({ action: "update", payload: { path: ["moveit", field], input: "select", value } });
  });
  const group = { name: "arm", joints: ["axis"], solver: "kdl", missingJoints: ["axis"],
    tip: "tool0", links: ["flange", "tool0"], sources: ["/a/robot_description", "/b/robot_description"] };
  const instance: MoveItReport = {
    id: "one", node: "/demo/move_group", namespace: "/demo", ik: "/demo/ik", plan: "/demo/plan",
    groups: [{ ...group, name: "hand", solver: "" }, group, { ...group, name: "other", tip: "flange" }],
  };
  const publish = (...moveit: MoveItReport[]) => act(() => update({ ...EMPTY_REPORT, moveit }));
  try {
    await act(() => root.render(<Panel context={context} />));
    expect(fields().robot?.disabled).toBe(true);
    expect(status()).toBeUndefined();
    await publish({ ...instance, plan: undefined });
    expect(fields().robot?.disabled).toBe(true);
    await publish(instance);
    expect(fields().robot?.disabled).toBe(false);
    await select("robot", "one");
    const goal = () => editor.nodes.goal!;
    const goalChildren = () => goal().children!;
    expect(goal().fields?.tcp?.value).toBe("link");
    expect(Object.keys(goal().fields!)).toEqual(["axes", "tcp"]);
    expect(Object.keys(goalChildren())).toEqual(["coordinates", "snap"]);
    expect(goalChildren().coordinates?.fields?.xyz?.disabled).toBe(true);
    expect(goal().actions?.[0]).toMatchObject({ label: "Reset goal to current pose", disabled: true });
    expect(fields().group?.value).toBe("arm");
    expect(fields().link?.value).toBe("tool0");
    expect(Object.keys(fields())).toEqual(["robot", "model", "group", "link"]);
    expect(status()?.ik).toMatchObject({ label: "IK · Available", icon: "Check", help: "/demo/ik\nkdl" });
    expect(status()?.plan?.label).toBe("Planning · Available");
    expect(status()?.joints).toMatchObject({ label: "Joint state · Waiting for 1 of 1", icon: "Clock" });
    expect(status()?.joints?.warning).toContain("axis");
    expect(status()?.execution?.label).toBe("Execution · Action unavailable");
    expect(Object.values(status()!).every((row) => row && !row.fields)).toBe(true);
    expect(fields().model?.warning).toContain("Choose");
    await select("model", "/b/robot_description");
    expect(fields().model?.value).toBe("/b/robot_description");
    const offset = () => act(() => editor.actionHandler({
      action: "update", payload: { path: ["goal", "tcp"], input: "select", value: "offset" },
    }));
    await act(() => editor.actionHandler({
      action: "update", payload: { path: ["goal", "snap", "translationSnap"], input: "number", value: 0.02 },
    }));
    expect(goalChildren().snap?.fields?.translationSnap?.value).toBe(0.02);
    await offset();
    expect(goalChildren().offset?.fields?.offsetXYZ?.value).toEqual([0, 0, 0]);
    await act(() => editor.actionHandler({
      action: "update", payload: { path: ["goal", "offset", "offsetXYZ"], input: "vec3", value: [0.1, 0, 0] },
    }));
    expect(goalChildren().offset?.fields?.offsetXYZ?.value).toEqual([0.1, 0, 0]);
    await publish(instance);
    expect(goal().fields?.tcp?.value).toBe("offset");
    await select("link", "flange");
    expect(fields().link?.value).toBe("flange");
    expect(goal().fields?.tcp?.value).toBe("link");
    expect(goalChildren().offset).toBeUndefined();
    await offset();
    await select("group", "other");
    expect(goal().fields?.tcp?.value).toBe("link");
    await select("group", "arm");
    await select("link", "tool0");
    await select("group", "other");
    expect(fields().link?.value).toBe("flange");
    await publish({ ...instance, execution: "/demo/run", groups: [{ ...group,
      sources: ["/a/robot_description"], automatic: "/a/robot_description", missingJoints: [] }] });
    expect(fields().group?.value).toBe("arm");
    expect(fields().link?.value).toBe("tool0");
    expect(fields().model?.warning).toBeUndefined();
    expect(fields().model?.value).toBeUndefined();
    expect(status()?.execution?.label).toBe("Execution · Action available");
    expect(status()?.joints?.label).toBe("Joint state · Current");
    await publish({ ...instance, id: "new" });
    expect(goal()).toBeUndefined();
    expect(fields().robot?.value).toBeUndefined();
    expect(status()).toBeUndefined();
    expect(fields().group).toBeUndefined();
    await select("robot", "new");
    await publish();
    expect(fields().robot?.disabled).toBe(true);
    expect(fields().link).toBeUndefined();
  } finally {
    await act(() => root.unmount());
    vi.unstubAllGlobals();
  }
});

it("keeps the display frame editable when the last character is deleted", async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  vi.stubGlobal("matchMedia", () => ({ matches: false }));
  let editor: Immutable<SettingsTree> | undefined;
  const saveState = vi.fn();
  const context = {
    watch: vi.fn(),
    saveState,
    updatePanelSettingsEditor: (tree: Immutable<SettingsTree>) => { editor = tree; },
  } as unknown as PanelExtensionContext;
  const root = createRoot(document.createElement("div"));

  try {
    await act(() => root.render(<Panel context={context} />));
    const frameValue = () => editor?.nodes.view?.fields?.frame?.value;
    expect(Object.keys(editor!.nodes)).toEqual(["moveit", "view", "models"]);
    expect(frameValue()).toBe("world");

    for (const value of ["worl", "wor", "wo", "w", "", "/ur20_base_link"]) {
      await act(() => editor!.actionHandler({
        action: "update",
        payload: { path: ["view", "frame"], input: "autocomplete", value },
      }));
      expect(frameValue()).toBe(value);
      expect(saveState).toHaveBeenLastCalledWith({ frame: value, ...VIEW_DEFAULTS, models: [] });
    }

    const viewEdits: Extract<SettingsTreeAction, { action: "update" }>["payload"][] = [
      { path: ["view", "gridVisible"], input: "boolean", value: false },
      { path: ["view", "gridSpacing"], input: "number", value: 0.2 },
      { path: ["view", "axesVisible"], input: "boolean", value: false },
      { path: ["view", "axesLength"], input: "number", value: 1.5 },
    ];
    for (const payload of viewEdits) {
      await act(() => editor!.actionHandler({ action: "update", payload }));
      expect(editor?.nodes.view?.fields?.[payload.path[1]!]?.value).toBe(payload.value);
    }
    expect(saveState).toHaveBeenLastCalledWith(expect.objectContaining({
      gridVisible: false, gridSpacing: 0.2, axesVisible: false, axesLength: 1.5,
    }));
  } finally {
    await act(() => root.unmount());
    vi.unstubAllGlobals();
  }
});

it("adds sources from the settings dropdown and removes models with a direct action", async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  vi.stubGlobal("matchMedia", () => ({ matches: false }));
  const saveState = vi.fn();
  let editor: Immutable<SettingsTree> | undefined;
  const context = {
    watch: vi.fn(),
    saveState,
    updatePanelSettingsEditor: (tree: Immutable<SettingsTree>) => { editor = tree; },
  } as unknown as PanelExtensionContext;
  const host = document.createElement("div");
  const root = createRoot(host);

  try {
    await act(() => root.render(<Panel context={context} />));
    expect(host.querySelector("input, select, [role=combobox]")).toBeNull();
    const choices = () => {
      const field = editor?.nodes.models?.fields?.source;
      expect(field?.input).toBe("select");
      return field?.input === "select" ? field.options.map((option) => option.value) : [];
    };
    const select = (value: string) => act(() => {
      editor!.actionHandler({ action: "update", payload: { path: ["models", "source"], input: "select", value } });
    });
    const savedSources = () => saveState.mock.lastCall?.[0].models.map((model: { source: string }) => model.source);

    expect(choices()).toEqual([undefined, "/nex10/robot_description", "/ur20/robot_description"]);
    expect(editor?.nodes.models?.children).toEqual({});
    await select("/nex10/robot_description");
    expect(savedSources()).toEqual(["/nex10/robot_description"]);
    expect(choices()).toEqual([undefined, "/ur20/robot_description"]);
    await select("/nex10/robot_description");
    await select("/ur20/robot_description");
    expect(savedSources()).toEqual(["/nex10/robot_description", "/ur20/robot_description"]);
    await act(() => editor!.actionHandler({
      action: "update",
      payload: { path: ["models", "/nex10/robot_description", "opacity"], input: "number", value: 35 },
    }));
    expect(editor?.nodes.models?.children?.["/nex10/robot_description"]?.fields?.opacity?.value).toBe(35);
    expect(editor?.nodes.models?.children?.["/ur20/robot_description"]?.fields?.opacity?.value).toBe(100);

    const actions = editor?.nodes.models?.children?.["/nex10/robot_description"]?.actions;
    expect(actions).toEqual([
      expect.objectContaining({ id: "focus", display: "inline", icon: "Camera" }),
      expect.objectContaining({ id: "remove", display: "inline", icon: "Delete" }),
    ]);
    await act(() => editor!.actionHandler({
      action: "perform-node-action",
      payload: { path: ["models", "/nex10/robot_description"], id: "remove" },
    }));
    expect(savedSources()).toEqual(["/ur20/robot_description"]);
    expect(editor?.nodes.models?.children?.["/nex10/robot_description"]).toBeUndefined();
    expect(choices()).toEqual([undefined, "/nex10/robot_description"]);
  } finally {
    await act(() => root.unmount());
    vi.unstubAllGlobals();
  }
});
