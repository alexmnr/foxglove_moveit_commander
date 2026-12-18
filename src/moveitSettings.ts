import type { SettingsTreeFields, SettingsTreeNode } from "@foxglove/extension";
import type { MoveItReport } from "./moveit";

export type Selection = { id?: string; group?: string; link?: string; model?: string };

function unavailable(instance: MoveItReport) {
  if (!instance.ik || !instance.plan) {
    return [!instance.ik && "IK", !instance.plan && "planning"].filter(Boolean).join(" and ") + " unavailable";
  }
  if (instance.issue) return instance.issue;
  if (!instance.groups.some((group) => group.solver !== "")) return "No configured IK solver";
  return undefined;
}

// Selection belongs to a live instance. A server coming back with the same
// namespace must not silently take over the active selection.
export function selectMoveIt(instances: MoveItReport[], selection: Selection, field?: string, value?: string): Selection {
  const id = field === "robot" ? value : selection.id;
  const instance = instances.find((entry) => entry.id === id);
  if (!instance || unavailable(instance)) return {};
  const previous = id === selection.id ? selection : {};
  const groups = instance.groups.filter((group) => group.solver !== "");
  const wanted = field === "group" ? value : previous.group;
  const group = groups.find((entry) => entry.name === wanted) ?? groups.find((entry) => entry.solver) ?? groups[0]!;
  const link = field === "link" ? value : previous.group === group.name ? previous.link : undefined;
  const model = field === "model" ? value : previous.model;
  return {
    id, group: group.name, link: link && group.links.includes(link) ? link : group.tip,
    model: model && group.sources.includes(model) ? model : undefined,
  };
}

export function moveItSettings(instances: MoveItReport[], selection: Selection): SettingsTreeNode {
  const choices = instances.map((instance) => {
    const reason = unavailable(instance);
    const path = instance.node.endsWith("/move_group") ? instance.namespace || "/" : instance.node;
    const label = instance.robot && path !== "/" + instance.robot ? instance.robot + " (" + path + ")" : path;
    return { label: reason ? label + " · " + reason : label, value: instance.id, disabled: !!reason };
  });
  const fields: SettingsTreeFields = {
    robot: {
      label: "Robot", input: "select", value: selection.id,
      options: [
        { label: choices.length ? "Choose a robot" : "Waiting for MoveIt", value: undefined, disabled: true },
        ...choices,
      ],
      disabled: !choices.some((choice) => !choice.disabled),
      help: "MoveIt servers with ROS 2 IK and motion planning services. The robot namespace identifies each arm.",
    },
  };
  const node: SettingsTreeNode = { label: "MoveIt", defaultExpansionState: "expanded", fields };
  const instance = instances.find((entry) => entry.id === selection.id);
  const group = instance?.groups.find((entry) => entry.name === selection.group);
  if (!instance || !group) {
    if (instances.length && fields.robot?.disabled) node.warning = choices.map((choice) => choice.label).join("\n");
    return node;
  }

  const { sources, automatic, solver, missingJoints } = group;
  const model = selection.model ?? automatic;
  fields.model = {
    label: "Model", input: "select", value: selection.model,
    options: [
      { label: automatic ? "Auto · " + automatic : sources.length ? "Choose a model" : "No matching model", value: undefined },
      ...sources.map((source) => ({ label: source, value: source })),
    ],
    disabled: !sources.length,
    warning: model ? undefined : sources.length ? "Choose the matching visual model." :
      "Add the robot description under Models or wait for it to load.",
    help: "Auto matches the namespace, robot description, joints and links. Choose a source to override the match.",
  };
  fields.group = {
    label: "Planning group", input: "select", value: group.name,
    options: instance.groups.map(({ name, solver }) => ({
      label: solver === "" ? name + " · No IK solver" : name, value: name, disabled: solver === "",
    })),
  };
  fields.link = {
    label: "End-effector link", input: "select", value: selection.link,
    options: group.links.map((link) => ({ label: link, value: link })),
    help: "The default is " + group.tip + ". Other links are rigidly connected to the end of the group.",
  };
  fields.joints = {
    label: "Joint state", input: "string", readonly: true,
    value: missingJoints.length ? "Waiting for " + missingJoints.length + " of " + group.joints.length : "Current",
    warning: missingJoints.length ? "Missing or stale positions for " + missingJoints.join(", ") : undefined,
    help: instance.jointTopic ?? "Waiting for a sensor_msgs/JointState publisher.",
  };
  fields.ik = {
    label: "IK", input: "string", readonly: true, value: solver ? "Available" : "Solver unverified",
    help: [instance.ik, solver].filter(Boolean).join("\n"),
  };
  fields.plan = { label: "Planning", input: "string", readonly: true, value: "Available", help: instance.plan };
  fields.execution = {
    label: "Execution", input: "string", readonly: true,
    value: !instance.execution ? "Action unavailable" : missingJoints.length ? "Waiting for joints" : "Action available",
    help: instance.execution ? instance.execution + " endpoints are advertised. Controller health is not checked." :
      "Requires all five ExecuteTrajectory endpoints and include_hidden on the bridge.",
  };
  return node;
}
