import type { PanelExtensionContext } from "@foxglove/extension";
import { useEffect, useState } from "react";
import { DEFAULT_BRIDGE_NODE, isBridgeNode, readBridgeNode } from "./settings";
import { useFoxgloveSource, useHiddenEndpoints } from "./source";
import { Viewport } from "./viewport";
import "./panel.css";

const hiddenStatusText = {
  disconnected: "No live WebSocket",
  checking: "Checking…",
  enabled: "Enabled",
  disabled: "Disabled",
  visible: "Action topics visible",
  unverified: "Unverified",
};

const hiddenError = "Hidden ROS 2 action endpoints are disabled.";
const enableHiddenCommand = "ros2 run foxglove_bridge foxglove_bridge --ros-args -p include_hidden:=true";

export function Panel({ context }: { context: PanelExtensionContext }) {
  const source = useFoxgloveSource(context);
  const [bridgeNode, setBridgeNode] = useState(() => readBridgeNode(context.initialState));
  const [nodeDraft, setNodeDraft] = useState(bridgeNode);
  const [resetCount, setResetCount] = useState(0);
  const hidden = useHiddenEndpoints(context, source, bridgeNode);
  const error = hidden === "disabled" ? hiddenError : undefined;

  useEffect(() => {
    context.updatePanelSettingsEditor({
      nodes: {
        view: {
          label: "View",
          actions: [{ type: "action", id: "reset-camera", label: "Reset camera" }],
        },
        bridge: {
          label: "Bridge",
          fields: {
            node: {
              label: "ROS node",
              input: "string",
              value: nodeDraft,
              placeholder: DEFAULT_BRIDGE_NODE,
              help: "Bridge node name on the current Foxglove data source.",
              error: isBridgeNode(nodeDraft) ? undefined : "Enter a fully qualified ROS node name.",
            },
            hidden: {
              label: "Hidden endpoints",
              input: "string",
              value: hiddenStatusText[hidden],
              readonly: true,
              error: error ? `${error} Run ${enableHiddenCommand}` : undefined,
              warning: hidden === "unverified"
                ? "Enable bridge services and allow the bridge node’s get_parameters service to verify include_hidden."
                : undefined,
            },
          },
        },
      },
      actionHandler: (action) => {
        if (action.action === "perform-node-action" && action.payload.id === "reset-camera") {
          setResetCount((count) => count + 1);
        }
        if (action.action === "update" && action.payload.path.join(".") === "bridge.node") {
          const name = typeof action.payload.value === "string" ? action.payload.value.trim() : "";
          setNodeDraft(name);
          if (isBridgeNode(name)) {
            setBridgeNode(name);
            context.saveState({ bridgeNode: name });
          }
        }
      },
    });
  }, [context, error, hidden, nodeDraft]);

  return (
    <div className="fgmc" data-theme={source.theme}>
      <Viewport theme={source.theme} resetCount={resetCount} />
      {error && (
        <div className="fgmc-bridge-error" role="alert">
          {error} Restart the bridge using this command.
          <code>{enableHiddenCommand}</code>
        </div>
      )}
    </div>
  );
}
