import type { SettingsTreeFields, SettingsTreeNode } from "@foxglove/extension";
import { coordinates, type GoalSession } from "./goal";

export function goalSettings(goal: GoalSession): SettingsTreeNode {
  const xyz = { input: "vec3", labels: ["X", "Y", "Z"] as [string, string, string], precision: 6, step: 0.001 } as const;
  const rpy = { input: "vec3", labels: ["R", "P", "Y"] as [string, string, string], precision: 4, step: 1 } as const;
  const fields: SettingsTreeFields = {
    axes: { label: "Gizmo axes", input: "toggle", value: goal.axes, options: [
      { label: "Display", value: "display" }, { label: "Tool", value: "tool" },
    ] },
    tcp: { label: "TCP", input: "select", value: goal.tcp, options: [
      { label: goal.link, value: "link" }, { label: "Rigid offset", value: "offset" },
      ...goal.frames.map((name) => ({ label: name, value: "tf:" + name })),
      ...(goal.tcp.startsWith("tf:") && !goal.frames.includes(goal.tcp.slice(3))
        ? [{ label: goal.tcp.slice(3) + " · unavailable", value: goal.tcp, disabled: true }] : []),
    ], help: "Choose the link, an offset in link coordinates, or a descendant connected only by static TF." },
  };
  if (goal.tcp === "offset") {
    fields.offsetXYZ = { ...xyz, label: "TCP offset (m)", value: goal.offset.xyz };
    fields.offsetRPY = { ...rpy, label: "TCP RPY (°)", value: goal.offset.rpy };
  }
  fields.xyz = { ...xyz, label: "Position (m)", value: goal.values?.xyz, disabled: !goal.pose,
    help: "Goal TCP position in " + goal.frame + "." };
  fields.rpy = { ...rpy, label: "Orientation (°)", value: goal.values?.rpy, disabled: !goal.pose,
    help: "Fixed-axis roll, pitch and yaw in " + goal.frame + ". Gizmo axes affect dragging only." };
  fields.translationSnap = { label: "Move snap (m)", input: "number", min: 0, step: 0.001, precision: 6,
    value: goal.translationSnap, help: "Translation increment from the drag start. The center sphere snaps along the camera’s horizontal and vertical axes. Zero disables snapping." };
  fields.rotationSnap = { label: "Rotate snap (°)", input: "number", min: 0, step: 1, precision: 3,
    value: goal.rotationSnap, help: "Rotation increment from the drag start. Zero disables snapping." };
  const link = goal.linkPose;
  if (link && goal.tcp !== "link") {
    const converted = coordinates(link);
    fields.linkXYZ = { ...xyz, label: "Link position (m)", value: converted.xyz, readonly: true };
    fields.linkRPY = { ...rpy, label: "Link RPY (°)", value: converted.rpy, readonly: true };
  }
  return {
    label: "Goal · " + goal.frame, defaultExpansionState: "expanded", fields, warning: goal.issue,
    actions: [{ type: "action", id: "reset-goal", label: "Reset goal to current pose",
      display: "inline", icon: "Cached", tooltip: "Reset goal to current pose", disabled: !goal.pose }],
  };
}
