import type { Channel, Service } from "@foxglove/ws-protocol";
import type { Matrix4, Object3D } from "three";
import type { URDFRobot } from "urdf-loader";
import { createModelOpacity, disposeObject, loadRobot } from "./assets";
import { Bridge, errorMessage, topic, type BridgeState } from "./bridge";
import { outsideJointLimits, type GoalSession, type Measurement } from "./goal";
import { GoalValidator } from "./ik";
import { IkPreview, PLANNED_COLOR } from "./ikPreview";
import { MoveItDiscovery, type MoveItReport } from "./moveit";
import { MotionPlanning, samplePlan, type MotionGoal, type PlanningOptions } from "./planning";
import type { PlanningGroup, VisualModel } from "./semantic";
import { DEFAULT_FRAME, type Model, type Settings } from "./settings";
import { frameName, MeasuredRobot, TransformTree, type Transform } from "./transforms";

export type ModelStatus = { message: string; issues: string[]; placed: boolean };
export type SceneReport = {
  connection: string;
  includeHidden?: boolean;
  topics: string[];
  frames: string[];
  models: Record<string, ModelStatus>;
  moveit: MoveItReport[];
  tfErrors: string[];
};
export const EMPTY_REPORT: SceneReport = {
  connection: "No live WebSocket", topics: [], frames: [DEFAULT_FRAME], models: {}, moveit: [], tfErrors: [],
};

export function discoverTopics(state: BridgeState) {
  const topics = state.channels.filter((c) => c.schemaName === "std_msgs/msg/String" &&
    (!state.publishedTopics || state.publishedTopics.has(c.topic)) &&
    c.topic.endsWith("/robot_description")).map((c) => c.topic);
  return [...new Set(topics)].sort();
}

function endpoint(state: BridgeState, source: string) {
  const dot = source.indexOf(".");
  if (dot === -1) {
    return topic(state, source, "std_msgs/msg/String");
  }
  const service = state.services.find((s) => s.name === source.slice(0, dot) + "/get_parameters" &&
    s.type === "rcl_interfaces/srv/GetParameters");
  return service ?? (state.info?.capabilities.includes("parameters") ? "parameters" : undefined);
}

class Description {
  private xml?: string;
  private load?: AbortController;
  private stop?: () => void;
  private disposed = false;
  private message = "Waiting for description";
  private assets: string[] = [];
  private setOpacity?: ReturnType<typeof createModelOpacity>;
  model?: MeasuredRobot;

  constructor(
    private bridge: Bridge,
    readonly source: string,
    readonly binding: Channel | Service | "parameters" | undefined,
    private scene: Object3D,
    private render: () => void,
  ) {
    if (!binding) return;
    if (binding !== "parameters" && "topic" in binding) {
      try {
        this.stop = bridge.listen(binding,
          (value) => this.receive((value as { data: string }).data),
          (error) => this.unavailable(error));
      } catch (error) {
        this.unavailable(errorMessage(error));
      }
    } else {
      let timer: ReturnType<typeof setTimeout>;
      const refresh = async () => {
        try {
          const value = await this.parameter(binding);
          if (this.disposed) return;
          if (typeof value === "string" && value.trim()) {
            this.receive(value);
          } else {
            this.unavailable("Waiting for a string parameter");
          }
        } catch (error) {
          if (!this.disposed) this.unavailable(errorMessage(error));
        }
        if (!this.disposed) timer = setTimeout(refresh, 5000);
      };
      void refresh();
      this.stop = () => clearTimeout(timer);
    }
  }

  private async parameter(binding: Service | "parameters") {
    if (binding === "parameters") {
      const values = await this.bridge.getParameters([this.source]);
      return values.find((p) => p.name === this.source)?.value;
    }
    const name = this.source.slice(this.source.indexOf(".") + 1);
    const reply = await this.bridge.callService(binding.id, { names: [name] }) as {
      values: { type: number; string_value: string }[];
    };
    return reply.values[0]?.type === 4 ? reply.values[0].string_value : undefined;
  }

  private receive(xml: string) {
    if (!xml?.trim()) {
      this.unavailable("Empty description");
      return;
    }
    if (xml === this.xml) return;
    this.clear();
    this.xml = xml;
    this.message = "Loading visuals…";
    this.render();
    const load = this.load = new AbortController();
    void loadRobot(xml, (uri) => this.bridge.fetchAsset(uri), load.signal).then(({ robot, errors }) => {
      if (load.signal.aborted) {
        disposeObject(robot);
        return;
      }
      this.model = new MeasuredRobot(robot);
      this.setOpacity = createModelOpacity(robot);
      this.assets = errors;
      this.scene.add(robot);
      this.render();
    }).catch((error) => {
      if (!load.signal.aborted) this.unavailable(errorMessage(error));
    });
  }

  private unavailable(message: string) {
    this.clear();
    this.message = message;
    this.render();
  }

  private clear() {
    this.load?.abort();
    if (this.model) disposeObject(this.model.robot);
    this.model = undefined;
    this.setOpacity = undefined;
    this.assets = [];
    this.xml = undefined;
  }

  dispose() {
    this.disposed = true;
    this.stop?.();
    this.clear();
  }

  update(tree: TransformTree, frame: string, model: Model): ModelStatus {
    if (!this.model) return { message: this.message, issues: [], placed: false };
    const missing = this.model.place(tree, frame, model.prefix);
    const robot = this.model.robot;
    const visible = model.visible && model.opacity > 0;
    robot.visible &&= visible;
    this.setOpacity?.(model.opacity / 100);
    const issues = [...this.assets];
    if (missing.length) issues.unshift("Waiting for TF to " + frame + " from " + missing.join(", "));
    const message = !visible ? "Hidden" : !robot.visible ? "Waiting for TF" :
      robot.robotName + " · " + Object.keys(robot.links).length + " links";
    return { message, issues, placed: robot.visible };
  }
}

type Stream = { channel?: Channel; stop?: () => void; error?: string };
const TF_TOPICS = ["/tf", "/tf_static"] as const;

export class LiveModels {
  private moveit: MoveItDiscovery;
  private validator: GoalValidator;
  readonly motion: MotionPlanning;
  private preview?: IkPreview;
  private planPreview?: IkPreview;
  private binding?: { goal: GoalSession; epoch: number; group: PlanningGroup; robot?: URDFRobot };
  private descriptions = new Map<string, Description>();
  private tree = new TransformTree();
  private streams: Record<(typeof TF_TOPICS)[number], Stream> = { "/tf": {}, "/tf_static": {} };
  private unsubscribe: () => void;
  private lastReport = "";

  constructor(
    private bridge: Bridge,
    private settings: Settings,
    private scene: Object3D,
    private render: () => void,
    private report: (value: SceneReport) => void,
  ) {
    this.moveit = new MoveItDiscovery(bridge, render);
    this.validator = new GoalValidator(bridge, render);
    this.motion = new MotionPlanning(bridge, render);
    this.unsubscribe = bridge.subscribe(() => this.sync(this.settings));
    this.sync(settings);
  }

  sync(settings: Settings) {
    this.settings = settings;
    const state = this.bridge.getSnapshot();
    const connected = state.status === "connected";
    this.moveit.sync(state);
    for (const key of TF_TOPICS) {
      const channel = connected ? topic(state, key, "tf2_msgs/msg/TFMessage") : undefined;
      if (this.streams[key].channel === channel) continue;
      this.streams[key].stop?.();
      const stream: Stream = { channel };
      this.streams[key] = stream;
      const isStatic = key === "/tf_static";
      (isStatic ? this.tree.fixed : this.tree.dynamic).clear();
      if (!channel) continue;
      try {
        stream.stop = this.bridge.listen(channel, (message) => {
          const changed = this.tree.update((message as { transforms: Transform[] }).transforms, isStatic);
          if (changed || stream.error) this.render();
          stream.error = undefined;
        }, (error) => { stream.error = error; this.render(); });
      } catch (error) {
        stream.error = errorMessage(error);
      }
    }

    const selected = new Set(settings.models.map((m) => m.source));
    for (const [source, entry] of this.descriptions) {
      if (!selected.has(source) || !connected || entry.binding !== endpoint(state, source)) {
        if (this.binding?.robot && this.binding.robot === entry.model?.robot) this.clearGoal();
        entry.dispose();
        this.descriptions.delete(source);
      }
    }
    if (connected) {
      for (const source of selected) {
        if (!this.descriptions.has(source)) {
          this.descriptions.set(source,
            new Description(this.bridge, source, endpoint(state, source), this.scene, this.render));
        }
      }
    }
    this.render();
  }

  // Coalesce high-rate TF traffic into the viewport's requestAnimationFrame.
  update() {
    const state = this.bridge.getSnapshot();
    const report: SceneReport = {
      connection: state.detail ?? state.status,
      includeHidden: state.includeHidden,
      topics: discoverTopics(state),
      frames: this.tree.frames(),
      models: {},
      moveit: [],
      tfErrors: [],
    };
    for (const key of TF_TOPICS) {
      const stream = this.streams[key];
      if (stream.error) report.tfErrors.push(key + " — " + stream.error);
      else if (!stream.channel && state.status === "connected") report.tfErrors.push("Waiting for " + key);
    }
    const frame = frameName(this.settings.frame) || DEFAULT_FRAME;
    const visuals: VisualModel[] = [];
    for (const model of this.settings.models) {
      const entry = this.descriptions.get(model.source);
      if (entry) report.models[model.source] = entry.update(this.tree, frame, model);
      const robot = entry?.model?.robot;
      if (robot) visuals.push({ source: model.source, name: robot.robotName,
        links: Object.keys(robot.links), joints: Object.keys(robot.joints) });
    }
    report.moveit = this.moveit.report(visuals);
    const signature = JSON.stringify(report);
    if (signature !== this.lastReport) {
      this.lastReport = signature;
      this.report(report);
    }
  }

  robot(source: string) {
    return this.descriptions.get(source)?.model?.robot;
  }

  updateGoal(goal: GoalSession, source: string | undefined, id: string, name: string,
             activeDrag: () => object | undefined, options: PlanningOptions) {
    const kinematics = this.moveit.kinematics(id, name);
    const robot = source ? this.robot(source) : undefined;
    let target: MotionGoal | undefined;
    let issue: string | undefined;
    let invalidJoint: string | undefined;
    if (goal.mode === "pose") {
      goal.observe(this.measure(source, goal.link, goal.tip));
      const root = kinematics && robot?.links[kinematics.root];
      const linkPose = goal.linkPose;
      if (root && linkPose) {
        root.updateWorldMatrix(true, false);
        target = { type: "pose", link: goal.link, frame: kinematics.root,
          pose: root.matrixWorld.clone().invert().multiply(linkPose) };
      } else {
        issue = goal.issue ?? (kinematics ? "Waiting for IK reference frame " + kinematics.root : "Waiting for MoveIt IK");
      }
    } else {
      if (!goal.jointPositions) goal.observeJoints(kinematics?.seed());
      const positions = goal.jointPositions;
      const joints = kinematics?.group.positionJoints;
      invalidJoint = joints?.find((joint) => outsideJointLimits(joint, positions?.get(joint.name)))?.name;
      if (positions && joints && !invalidJoint) target = { type: "joints", positions };
      else issue = invalidJoint ? "Joint goal is outside the limits for " + invalidJoint :
        joints ? "Waiting for current joint positions" : "Waiting for MoveIt joint definitions";
    }
    if (!kinematics || !target) {
      this.clearGoal();
      goal.reportValidation({ state: invalidJoint ? "failed" : "waiting", message: issue ?? "Waiting for MoveIt" });
      return undefined;
    }

    const { epoch, revision } = goal;
    const { group, serviceId, seed, validity, continuous, plan: planService, measured } = kinematics;
    if (this.binding?.goal !== goal || this.binding.epoch !== epoch ||
        this.binding.robot !== robot || this.binding.group !== group) {
      this.clearGoal();
      this.binding = { goal, epoch, group, robot };
    }
    const binding = this.binding;
    const active = () => this.binding === binding && goal.epoch === epoch && (!source || this.robot(source) === robot) &&
      this.moveit.kinematics(id, name)?.group === group;
    const current = () => goal.revision === revision && active();
    let ready = true;
    if (target.type === "pose") {
      const drag = activeDrag();
      this.validator.update({ serviceId, group, frame: target.frame, link: target.link, tcpPose: goal.pose!,
        revision, seed, linkPose: target.pose, current,
        previewDuringDrag: drag ? () => activeDrag() === drag && active() : undefined });
    } else if (validity) {
      this.validator.update({ serviceId: validity.id, group, revision, positions: target.positions, current });
      const status = this.validator.status?.state;
      ready = status === "valid" || status === "timeout";
    } else {
      this.validator.clear();
      goal.reportValidation({ state: "waiting", message: "Joint goal will be checked during planning" });
    }
    if (this.validator.status) goal.reportValidation(this.validator.status);
    this.motion.update(planService && ready ? {
      serviceId: planService.id, binding, revision, group: group.name, joints: group.joints, continuous,
      goal: target, options, current: () => current() && !activeDrag(), measured,
    } : undefined);
    const plan = this.motion.plan;
    if (plan) this.motion.tick(performance.now());
    if (plan && robot) {
      const positions = samplePlan(plan, this.motion.elapsed);
      if (!this.planPreview) this.planPreview = new IkPreview(robot, positions, this.scene, PLANNED_COLOR);
      else this.planPreview.update(positions);
      this.preview?.dispose();
      this.preview = undefined;
    } else {
      this.planPreview?.dispose();
      this.planPreview = undefined;
    }
    const accepted = this.validator.accepted;
    if (accepted && !plan && robot) {
      if (!this.preview) this.preview = new IkPreview(robot, accepted.joints, this.scene);
      else this.preview.update(accepted.joints);
    } else {
      this.preview?.dispose();
      this.preview = undefined;
    }
    const preview = this.planPreview ?? this.preview;
    if (preview && source) {
      const robotPrefix = this.settings.models.find((entry) => entry.source === source)?.prefix ?? "";
      const externalModels = this.settings.models.flatMap(({ source: external, prefix }) => {
        const model = this.descriptions.get(external)?.model;
        return external !== source && model ? [{ model, prefix }] : [];
      });
      preview.updateAttachments(this.tree, robotPrefix, externalModels);
    }
    return accepted?.tcpPose;
  }

  clearGoal() {
    this.binding = undefined;
    this.validator.clear();
    this.motion.update();
    this.preview?.dispose();
    this.preview = undefined;
    this.planPreview?.dispose();
    this.planPreview = undefined;
  }

  measure(source: string | undefined, link: string, tip: string): Measurement {
    const display = frameName(this.settings.frame) || DEFAULT_FRAME;
    const resolve = this.tree.resolve(display);
    const references = new Map<string, Matrix4>([[display, resolve(display)!]]);
    for (const frame of this.tree.frames()) {
      const pose = resolve(frame);
      if (pose) references.set(frame, pose);
    }
    const descendants = new Map<string, Matrix4>();
    const model = this.settings.models.find((entry) => entry.source === source);
    const robot = model && this.robot(model.source);
    if (!model || !robot) return { descendants, references, issue: "Add or select the matching robot model." };
    const name = frameName(model.prefix + link);
    const tipName = frameName(model.prefix + tip);
    const linkToTip = this.tree.resolve(name)(tipName);
    if (linkToTip) {
      if (tipName !== name) descendants.set(tipName, linkToTip);
      for (const [frame, tipToFrame] of this.tree.descendants(tipName)) {
        if (frame !== name) descendants.set(frame, linkToTip.clone().multiply(tipToFrame));
      }
    }
    if (!model.visible || !model.opacity) return { descendants, references, issue: "Show the selected robot model." };
    const node = robot.links[link];
    if (!node) return { descendants, references, issue: "Model has no link " + link };
    for (let parent: Object3D | null = node; parent; parent = parent.parent) {
      if (!parent.visible) return { descendants, references, issue: "Waiting for TF to " + name };
    }
    node.updateWorldMatrix(true, false);
    return { current: node.matrixWorld, descendants, references };
  }

  dispose() {
    this.clearGoal();
    this.validator.dispose();
    this.unsubscribe();
    this.moveit.dispose();
    for (const stream of Object.values(this.streams)) stream.stop?.();
    for (const entry of this.descriptions.values()) entry.dispose();
    this.descriptions.clear();
  }
}
