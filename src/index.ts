import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { createElement } from "react";
import { createRoot } from "react-dom/client";
import { Panel } from "./panel";

const panelName = "MoveIt Commander";

function initPanel(context: PanelExtensionContext) {
  context.setDefaultPanelTitle(panelName);
  const root = createRoot(context.panelElement);
  root.render(createElement(Panel, { context }));
  return () => root.unmount();
}

export function activate(context: ExtensionContext): void {
  context.registerPanel({ name: panelName, initPanel });
}
