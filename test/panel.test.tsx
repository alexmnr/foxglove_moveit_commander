// @vitest-environment jsdom
import type { Immutable, PanelExtensionContext, SettingsTree, SettingsTreeAction } from "@foxglove/extension";
import { act, useEffect } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";
import { EMPTY_REPORT, type SceneReport } from "../src/models";
import { Panel } from "../src/panel";
import { VIEW_DEFAULTS } from "../src/settings";

vi.mock("../src/viewport", () => ({
  Viewport: ({ report }: { report: (value: SceneReport) => void }) => {
    useEffect(() => {
      report({ ...EMPTY_REPORT, topics: ["/nex10/robot_description", "/ur20/robot_description"] });
    }, [report]);
    return null;
  },
}));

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
    expect(Object.keys(editor!.nodes)).toEqual(["view", "models"]);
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
