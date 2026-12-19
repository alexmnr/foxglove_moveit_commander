import type { SettingsTreeChildren, SettingsTreeFields, SettingsTreeNode } from "@foxglove/extension";
import { jointDisplayValue, outsideJointLimits, type GoalSession } from "./goal";
import type { PositionJoint } from "./semantic";

export function goalSettings(goal: GoalSession, joints?: readonly PositionJoint[]): SettingsTreeNode {
  const jointMode = goal.mode === "joints";
  const reset = jointMode ? "Reset to current joint positions" : "Reset goal to current pose";
  const base: SettingsTreeNode = {
    label: "Goal", defaultExpansionState: "expanded",
    actions: [{ type: "action", id: "reset-goal", label: reset, display: "inline", icon: "Cached",
      tooltip: reset, disabled: jointMode ? !goal.jointPositions : !goal.pose }],
  };
  const target: SettingsTreeFields = {
    target: { label: "Goal type", input: "toggle", value: goal.mode, options: [
      { label: "TCP pose", value: "pose" }, { label: "Joint positions", value: "joints" },
    ], disabled: !joints?.length, help: joints?.length ? undefined : "Joint goals require a group with single-axis joints." },
  };
  if (jointMode) {
    const fields: SettingsTreeFields = {};
    for (const joint of joints ?? []) {
      const angular = joint.type !== "prismatic";
      const value = goal.jointPositions?.get(joint.name);
      const lower = jointDisplayValue(joint, joint.lower);
      const upper = jointDisplayValue(joint, joint.upper);
      const limits = lower !== undefined && upper !== undefined ?
        `URDF limits ${Number(lower.toFixed(4))} to ${Number(upper.toFixed(4))} ${angular ? "°" : "m"}` : undefined;
      fields[joint.name] = {
        label: joint.name + (angular ? " (°)" : " (m)"), input: "number",
        value: jointDisplayValue(joint, value), step: angular ? 1 : 0.001, precision: angular ? 4 : 6,
        disabled: value === undefined, help: limits,
        error: outsideJointLimits(joint, value) ? "Outside the joint limits" : undefined,
      };
    }
    return { ...base, fields: target, children: {
      joints: { label: "Joint positions", defaultExpansionState: "expanded", fields,
        warning: goal.jointPositions ? undefined : "Waiting for current joint positions" },
    } };
  }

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
    ...base, children, warning: goal.issue,
    fields: {
      ...target,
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
  };
}
