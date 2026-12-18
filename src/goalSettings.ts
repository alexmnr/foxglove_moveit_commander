import type { SettingsTreeChildren, SettingsTreeNode } from "@foxglove/extension";
import type { GoalSession } from "./goal";

export function goalSettings(goal: GoalSession): SettingsTreeNode {
  const xyz = { input: "vec3", labels: ["X", "Y", "Z"] as [string, string, string], precision: 6, step: 0.001 } as const;
  const rpy = { input: "vec3", labels: ["R", "P", "Y"] as [string, string, string], precision: 4, step: 1 } as const;
  const referenceWarning = !goal.referenceAvailable ? "Waiting for TF to " + goal.reference : undefined;
  const children: SettingsTreeChildren = {
    coordinates: {
      label: "Coordinates",
      defaultExpansionState: "expanded",
      fields: {
        reference: { label: "Coordinate frame", input: "select", value: goal.reference, options: [
          { label: goal.frame + " · Display frame", value: goal.frame },
          ...goal.referenceFrames.filter((name) => name !== goal.frame).map((name) => ({ label: name, value: name })),
          ...(referenceWarning ? [{ label: goal.reference + " · unavailable", value: goal.reference, disabled: true }] : []),
        ], help: "Reference frame for XYZ and orientation. Changing it keeps the goal marker in place.",
        warning: referenceWarning },
        xyz: { ...xyz, label: "Position (m)", value: goal.values?.xyz, disabled: !goal.values,
          help: "Goal TCP position in " + goal.reference + "." },
        rpy: { ...rpy, label: "Orientation (°)", value: goal.values?.rpy, disabled: !goal.values,
          help: "Fixed-axis roll, pitch and yaw in " + goal.reference + ". Gizmo axes affect dragging only." },
      },
    },
    snap: {
      label: "Snap",
      defaultExpansionState: "collapsed",
      fields: {
        translationSnap: { label: "Move snap (m)", input: "number", min: 0, step: 0.001, precision: 6,
          value: goal.translationSnap, help: "Translation increment from the drag start. The center sphere snaps along the camera’s horizontal and vertical axes. Zero disables snapping." },
        rotationSnap: { label: "Rotate snap (°)", input: "number", min: 0, step: 1, precision: 3,
          value: goal.rotationSnap, help: "Rotation increment from the drag start. Zero disables snapping." },
      },
    },
  };
  if (goal.tcp === "offset") {
    children.offset = {
      label: "TCP Offset",
      defaultExpansionState: "expanded",
      fields: {
        offsetXYZ: { ...xyz, label: "Offset (m)", value: goal.offset.xyz },
        offsetRPY: { ...rpy, label: "Offset RPY (°)", value: goal.offset.rpy },
      },
    };
  }
  return {
    label: "Goal", defaultExpansionState: "expanded", children, warning: goal.issue,
    fields: {
      axes: { label: "Gizmo axes", input: "toggle", value: goal.axes, options: [
        { label: "Display", value: "display" }, { label: "Tool", value: "tool" },
      ] },
      tcp: { label: "TCP", input: "select", value: goal.tcp, options: [
        { label: goal.link, value: "link" }, { label: "Rigid offset", value: "offset" },
        ...goal.frames.map((name) => ({ label: name, value: "tf:" + name })),
        ...(goal.tcp.startsWith("tf:") && !goal.frames.includes(goal.tcp.slice(3))
          ? [{ label: goal.tcp.slice(3) + " · unavailable", value: goal.tcp, disabled: true }] : []),
      ], help: "Choose the link, a rigid offset in link coordinates, or a live TF frame under " + goal.tip + "." },
    },
    actions: [{ type: "action", id: "reset-goal", label: "Reset goal to current pose",
      display: "inline", icon: "Cached", tooltip: "Reset goal to current pose", disabled: !goal.pose }],
  };
}
