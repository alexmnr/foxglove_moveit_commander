// Only direct children describe the kinematic tree. ros2_control and group_state
// also contain <joint> elements with very different meanings.
function children(root: Element, tag: string) {
  return Array.from(root.children).filter((element) => element.tagName === tag);
}

function robot(xml: string, kind: string) {
  const root = new DOMParser().parseFromString(xml, "application/xml").documentElement;
  if (root.tagName !== "robot" || !root.getAttribute("name")) throw new Error("Invalid " + kind);
  return root;
}

export type PlanningGroup = {
  name: string;
  joints: string[];
  positionJoints?: PositionJoint[];
  tip: string;
  links: string[];
};

export type RobotShape = { name: string; links: string[]; joints: string[] };
export type SemanticRobot = RobotShape & { root: string; groups: PlanningGroup[]; continuous: Set<string> };

export type PositionJoint = {
  name: string;
  type: "revolute" | "continuous" | "prismatic";
  lower?: number;
  upper?: number;
};

type Joint = { name: string; parent: string; child: string; fixed: boolean; mimic: boolean; position?: PositionJoint };

function positionJoint(name: string, element: Element): PositionJoint | undefined {
  const type = element.getAttribute("type");
  if (type === "continuous") return { name, type };
  if (type !== "revolute" && type !== "prismatic") return undefined;
  const limit = children(element, "limit")[0];
  const lower = Number(limit?.getAttribute("lower") ?? NaN);
  const upper = Number(limit?.getAttribute("upper") ?? NaN);
  return { name, type, lower: Number.isFinite(lower) ? lower : undefined, upper: Number.isFinite(upper) ? upper : undefined };
}

export function parseDescriptions(urdf: string, srdf: string): SemanticRobot {
  const structure = robot(urdf, "URDF");
  const semantic = robot(srdf, "SRDF");
  const name = structure.getAttribute("name")!;
  const links = new Set(children(structure, "link").map((link) => link.getAttribute("name")!));
  const joints = new Map<string, Joint>();
  const upstream = new Map<string, Joint>();
  const fixed = new Map<string, string[]>();
  for (const element of children(structure, "joint")) {
    const jointName = element.getAttribute("name")!;
    const joint: Joint = {
      name: jointName,
      parent: children(element, "parent")[0]?.getAttribute("link") ?? "",
      child: children(element, "child")[0]?.getAttribute("link") ?? "",
      fixed: element.getAttribute("type") === "fixed",
      mimic: children(element, "mimic").length > 0,
      position: positionJoint(jointName, element),
    };
    const { parent, child } = joint;
    if (!joint.name || !links.has(parent) || !links.has(child) || upstream.has(child) || joints.has(joint.name)) {
      throw new Error("Invalid URDF joint " + joint.name);
    }
    joints.set(joint.name, joint);
    upstream.set(child, joint);
    if (joint.fixed) {
      fixed.set(parent, [...(fixed.get(parent) ?? []), child]);
      fixed.set(child, [...(fixed.get(child) ?? []), parent]);
    }
  }

  const definitions = new Map(children(semantic, "group").map((g) => [g.getAttribute("name")!, g]));
  const effectors = children(semantic, "end_effector");
  const passive = new Set(children(semantic, "passive_joint").map((j) => j.getAttribute("name")));
  const groups: PlanningGroup[] = [];
  for (const [groupName, definition] of definitions) {
    if (!groupName) continue;
    const members = new Set<Joint>();
    const tips = new Set<string>();
    const visiting = new Set<Element>();
    function expand(group: Element | undefined): boolean {
      if (!group || visiting.has(group)) return false;
      visiting.add(group);
      for (const element of group.children) {
        const ref = element.getAttribute("name") ?? "";
        if (element.tagName === "group") {
          if (!expand(definitions.get(ref))) return false;
        } else if (element.tagName === "chain") {
          const base = element.getAttribute("base_link");
          let link = element.getAttribute("tip_link") ?? "";
          tips.add(link);
          const path = new Set<Joint>();
          while (link !== base) {
            const joint = upstream.get(link);
            if (!joint || path.has(joint)) return false;
            path.add(joint);
            link = joint.parent;
          }
          for (const joint of [...path].reverse()) members.add(joint);
        } else if (element.tagName === "joint" || element.tagName === "link") {
          if (element.tagName === "link" && links.has(ref) && !upstream.has(ref)) continue;
          const joint = element.tagName === "joint" ? joints.get(ref) : upstream.get(ref);
          if (!joint) return false;
          members.add(joint);
        }
      }
      visiting.delete(group);
      return true;
    }
    if (!expand(definition)) continue;
    const active = [...members].filter((j) => !j.fixed && !j.mimic && !passive.has(j.name));
    if (!active.length) continue;

    // Joint and link lists need not be in kinematic order. Find the distal
    // joint(s) even when fixed adapters are omitted from the SRDF list.
    const distal = new Set(members);
    for (const joint of members) {
      const seen = new Set<Joint>();
      let parent = upstream.get(joint.parent);
      while (parent && !seen.has(parent)) {
        seen.add(parent);
        distal.delete(parent);
        parent = upstream.get(parent.parent);
      }
    }
    const targets = new Set<string>();
    for (const joint of distal) targets.add(joint.child);
    // A fixed flange, tool or hand frame is a valid alternative to the tip.
    // Never offer links across an additional movable joint.
    for (const link of targets) {
      for (const neighbor of fixed.get(link) ?? []) targets.add(neighbor);
    }
    const applicable = effectors.filter((e) => targets.has(e.getAttribute("parent_link") ?? ""));
    const configured = applicable.find((e) => e.getAttribute("parent_group") === groupName) ??
      applicable.find((e) => !e.hasAttribute("parent_group"));
    const tip = [...tips].find((link) => targets.has(link)) ?? configured?.getAttribute("parent_link") ??
      targets.values().next().value;
    if (!tip) continue;
    const positionJoints = active.flatMap((joint) => joint.position ? [joint.position] : []);
    groups.push({ name: groupName, joints: active.map((joint) => joint.name), tip,
      positionJoints: positionJoints.length === active.length ? positionJoints : undefined,
      links: [tip, ...[...targets].filter((link) => link !== tip).sort()] });
  }
  if (!groups.length) throw new Error("No usable SRDF groups for this URDF");
  const roots = [...links].filter((link) => !upstream.has(link));
  if (roots.length !== 1) throw new Error("Expected one URDF root link");
  const continuous = new Set([...joints.values()].filter((joint) => joint.position?.type === "continuous").map((joint) => joint.name));
  return { name, root: roots[0]!, links: [...links], joints: [...joints.keys()], groups, continuous };
}

export type VisualModel = RobotShape & { source: string };

export function matchModels(namespace: string, robot: SemanticRobot, group: PlanningGroup, models: VisualModel[]) {
  const matches = models.filter((model) => model.links.includes(group.tip) &&
    group.joints.every((joint) => model.joints.includes(joint)));
  const scored = matches.map((model) => {
    const nodeOrTopic = model.source.split(".")[0]!;
    const local = nodeOrTopic.slice(0, nodeOrTopic.lastIndexOf("/")) === namespace;
    const sameTree = robot.links.every((link) => model.links.includes(link)) &&
      robot.joints.every((joint) => model.joints.includes(joint));
    return { source: model.source, score: Number(local) * 4 + Number(sameTree) * 2 + Number(model.name === robot.name) };
  });
  const best = Math.max(...scored.map((entry) => entry.score));
  const winners = scored.filter((entry) => entry.score === best && entry.score > 0);
  return { sources: matches.map((model) => model.source), automatic: winners.length === 1 ? winners[0]!.source : undefined };
}
