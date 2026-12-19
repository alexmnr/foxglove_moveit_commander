import "./urdfDom";
import { expect, it } from "vitest";
import { matchModels, parseDescriptions } from "../src/semantic";

const urdf = `<robot name="arm">
  <link name="base"/><link name="elbow"/><link name="wrist"/><link name="flange"/>
  <link name="tool"/><link name="finger"/><link name="other_finger"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="elbow"/></joint>
  <joint name="rotate" type="continuous"><parent link="elbow"/><child link="wrist"/></joint>
  <joint name="adapter" type="fixed"><parent link="wrist"/><child link="flange"/></joint>
  <joint name="tcp" type="fixed"><parent link="flange"/><child link="tool"/></joint>
  <joint name="grip" type="prismatic"><parent link="flange"/><child link="finger"/></joint>
  <joint name="copy" type="prismatic"><parent link="flange"/><child link="other_finger"/><mimic joint="grip"/></joint>
  <ros2_control><joint name="shoulder"/></ros2_control>
</robot>`;
const chain = '<group name="manipulator"><chain base_link="base" tip_link="flange"/></group>';
const srdf = `<robot name="arm">
  ${chain}
  <group name="hand"><joint name="grip"/><joint name="copy"/></group>
  <group name="by_name"><link name="wrist"/><joint name="shoulder"/></group>
  <group name="nested"><group name="manipulator"/></group>
  <end_effector name="gripper" parent_group="by_name" group="hand" parent_link="tool"/>
  <group_state name="home" group="manipulator"><joint name="other" value="0"/></group_state>
</robot>`;

it("resolves chain tips, explicit joints, links, end effectors and subgroups without crossing a movable joint", () => {
  const robot = parseDescriptions(urdf, srdf);
  expect(robot.groups).toMatchObject([
    { name: "manipulator", joints: ["shoulder", "rotate"], tip: "flange", links: ["flange", "tool", "wrist"] },
    { name: "hand", joints: ["grip"], tip: "finger", links: ["finger", "other_finger"] },
    { name: "by_name", joints: ["rotate", "shoulder"], tip: "tool", links: ["tool", "flange", "wrist"] },
    { name: "nested", joints: ["shoulder", "rotate"], tip: "flange", links: ["flange", "tool", "wrist"] },
  ]);
  expect(robot.groups[0]?.positionJoints).toMatchObject([
    { name: "shoulder", type: "revolute" }, { name: "rotate", type: "continuous" },
  ]);
  expect(robot.groups[1]?.positionJoints).toMatchObject([{ name: "grip", type: "prismatic" }]);
  const bounded = parseDescriptions(urdf.replace('</joint>', '<limit lower="-1.5" upper="2.5"/></joint>'), srdf);
  expect(bounded.groups[0]?.positionJoints?.[0]).toMatchObject({ lower: -1.5, upper: 2.5 });
});

it("isolates broken groups and rejects malformed documents, disconnected chains and recursive subgroups", () => {
  const broken = '<group name="loop"><group name="loop"/></group>' +
    '<group name="missing"><joint name="unknown"/></group>' +
    '<group name="backwards"><chain base_link="tool" tip_link="base"/></group>';
  expect(parseDescriptions(urdf, '<robot name="arm">' + chain + broken + '</robot>').groups).toHaveLength(1);
  expect(() => parseDescriptions(urdf, '<robot name="arm">' + broken + '</robot>')).toThrow("No usable");
  expect(() => parseDescriptions("<robot", srdf)).toThrow("URDF");
  expect(() => parseDescriptions(urdf, "<foo/>")).toThrow("SRDF");
});

it("prefers the matching namespace, excludes unrelated models, and asks for mapping on a tie", () => {
  const robot = parseDescriptions(urdf, srdf);
  const group = robot.groups[0]!;
  const a = { ...robot, source: "/a/robot_description" };
  const b = { ...robot, source: "/b/robot_description" };
  const other = { ...robot, source: "/scene/robot_description", joints: ["rotate"] };
  expect(matchModels("/a", robot, group, [b, a, other])).toEqual({
    sources: [b.source, a.source], automatic: a.source,
  });
  expect(matchModels("/remapped", robot, group, [b, a]).automatic).toBeUndefined();
  expect(matchModels("/remapped", robot, group, [a]).automatic).toBe(a.source);
  expect(matchModels("/scene", robot, group, [other]).sources).toEqual([]);
});
