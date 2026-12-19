import type { Channel } from "@foxglove/ws-protocol";
import { Bridge, errorMessage, type BridgeState } from "./bridge";
import { discoverMoveIt, type MoveItEndpoints } from "./interfaces";
import { plannerChoices, type Planner } from "./planning";
import { matchModels, parseDescriptions, type PlanningGroup, type SemanticRobot, type VisualModel } from "./semantic";

export type GroupReport = PlanningGroup & {
  solver?: string;
  missingJoints: string[];
  sources: string[];
  automatic?: string;
};
export type MoveItReport = {
  id: string;
  node: string;
  namespace: string;
  robot?: string;
  issue?: string;
  ik?: string;
  plan?: string;
  execution?: string;
  jointTopic?: string;
  planners?: Planner[];
  defaultPipeline?: string;
  plannerIssue?: string;
  groups: GroupReport[];
};

const URDF = "robot_description";
const SRDF = "robot_description_semantic";
const STALE_MS = 2000;
let generation = 0;

// The graph may keep the same node name through a restart. Keep selection and
// async work scoped to this particular set of advertisements.
class Instance {
  private readonly id = String(++generation);
  private readonly stop: (() => void)[] = [];
  private readonly topics = new Map<string, string>();
  private request?: AbortController;
  private retry?: ReturnType<typeof setTimeout>;
  private previous?: { urdf: string; srdf: string };
  private robot?: SemanticRobot;
  private issue?: string;
  private solvers = new Map<string, string>();
  private samples = new Map<string, { position: number; stamp: number }>();
  private missing = new Map<string, string[]>();
  private jointStop?: () => void;
  private expiry: ReturnType<typeof setInterval>;
  private plannerRequest?: AbortController;
  private planners?: Planner[];
  private plannerIssue?: string;
  private defaultPipeline?: string;

  constructor(private bridge: Bridge, public endpoints: MoveItEndpoints, private changed: () => void) {
    const { urdf, srdf, jointStates } = endpoints;
    this.watch(URDF, urdf);
    this.watch(SRDF, srdf);
    this.watchJoints(jointStates);
    this.expiry = setInterval(() => this.checkJoints(), 500);
    this.schedule();
    this.queryPlanners();
  }

  sync(next: MoveItEndpoints) {
    const plannersChanged = this.endpoints.queryPlanners?.id !== next.queryPlanners?.id;
    if (this.endpoints.jointStates !== next.jointStates) this.watchJoints(next.jointStates);
    this.endpoints = next;
    if (plannersChanged) this.queryPlanners();
  }

  private queryPlanners() {
    this.plannerRequest?.abort();
    this.planners = undefined;
    this.defaultPipeline = undefined;
    const service = this.endpoints.queryPlanners;
    this.plannerIssue = service ? "Reading available planners…" : "Planner discovery service unavailable";
    if (!service) return;
    const { signal } = this.plannerRequest = new AbortController();
    void this.parameter("default_planning_pipeline", signal).then((pipeline) => {
      if (signal.aborted) return;
      this.defaultPipeline = pipeline || undefined;
      this.changed();
    }).catch(() => {});
    void this.bridge.callService(service.id, {}, signal).then((reply) => {
      if (signal.aborted) return;
      this.planners = plannerChoices(reply);
      this.plannerIssue = this.planners.length ? undefined : "MoveIt reported no planners";
      this.changed();
    }).catch((error) => {
      if (signal.aborted) return;
      this.plannerIssue = errorMessage(error);
      this.changed();
    });
  }

  private watch(name: string, channel?: Channel) {
    if (!channel) return;
    try {
      this.stop.push(this.bridge.listen(channel, (message) => {
        const xml = (message as { data: string }).data;
        if (this.topics.get(name) === xml) return;
        this.topics.set(name, xml);
        this.schedule();
      }, () => {
        this.topics.delete(name);
        this.schedule();
      }));
    } catch {
      // A parameter read can still supply a type-incompatible topic.
    }
  }

  private watchJoints(channel?: Channel) {
    this.jointStop?.();
    this.samples.clear();
    this.checkJoints();
    if (!channel) return;
    try {
      this.jointStop = this.bridge.listen(channel, (message) => {
        const { name, position } = message as { name: string[]; position: number[] };
        if (name.length !== position.length) return;
        const now = performance.now();
        let moved = false;
        for (const [index, joint] of name.entries()) {
          const value = position[index]!;
          if (Number.isFinite(value)) {
            moved ||= this.samples.get(joint)?.position !== value;
            this.samples.set(joint, { position: value, stamp: now });
          } else if (this.samples.delete(joint)) moved = true;
        }
        this.checkJoints();
        if (moved) this.changed();
      }, () => {
        this.samples.clear();
        this.checkJoints();
      });
    } catch {
      // Keep the description usable even without decodable joint samples.
    }
  }

  private checkJoints() {
    const cutoff = performance.now() - STALE_MS;
    let expired = false;
    for (const [name, { stamp }] of this.samples) {
      if (stamp >= cutoff) continue;
      expired = this.samples.delete(name) || expired;
    }
    if (expired) this.changed();
    for (const group of this.robot?.groups ?? []) {
      const missing = group.joints.filter((joint) => !this.samples.has(joint));
      if (missing.join() === this.missing.get(group.name)?.join()) continue;
      this.missing.set(group.name, missing);
      this.changed();
    }
  }

  kinematics(id: string, name: string) {
    if (id !== this.id || !this.robot || !this.endpoints.ik) return undefined;
    const group = this.robot.groups.find((entry) => entry.name === name);
    if (!group || this.solvers.get(name) === "") return undefined;
    const seed = () => {
      const cutoff = performance.now() - STALE_MS;
      const positions = new Map<string, number>();
      for (const joint of group.joints) {
        const sample = this.samples.get(joint);
        if (!sample || sample.stamp < cutoff) return undefined;
        positions.set(joint, sample.position);
      }
      return positions;
    };
    const measured = () => {
      const positions = seed();
      if (!positions) return undefined;
      const cutoff = performance.now() - STALE_MS;
      for (const joint of this.robot?.joints ?? []) {
        const sample = this.samples.get(joint);
        if (sample && sample.stamp >= cutoff) positions.set(joint, sample.position);
      }
      return positions;
    };
    const { ik, validity, plan, node } = this.endpoints;
    return { group, root: this.robot.root, continuous: this.robot.continuous, serviceId: ik.id, validity, plan, node, seed, measured };
  }

  private async parameter(name: string, signal: AbortSignal): Promise<string | undefined> {
    const { parameters, node } = this.endpoints;
    const fallback = this.bridge.getSnapshot().info?.capabilities.includes("parameters");
    if (parameters) {
      try {
        const reply = await this.bridge.callService(parameters.id, { names: [name] }, signal) as {
          values: { type: number; string_value: string }[];
        };
        const value = reply.values[0];
        return value?.type === 4 ? value.string_value.trim() : "";
      } catch (error) {
        if (!fallback || signal.aborted) throw error;
      }
    }
    if (!fallback) return undefined;
    const key = node + "." + name;
    const values = await this.bridge.getParameters([key], signal);
    const value = values.find((p) => p.name === key)?.value;
    return typeof value === "string" ? value.trim() : undefined;
  }

  private async description(name: string, signal: AbortSignal) {
    const xml = this.topics.get(name)?.trim();
    // A state publisher in this namespace may include different links, or
    // belong to another server. Prefer this provider's own description.
    if (xml && !this.endpoints.parameters) return xml;
    try {
      return await this.parameter(name, signal) || xml;
    } catch (error) {
      if (xml) return xml;
      throw error;
    }
  }

  private schedule() {
    clearTimeout(this.retry);
    this.request?.abort();
    // Let transient-local topics arrive first. Read missing parts independently
    // because some nodes reject an entire GetParameters batch for one unset key.
    this.retry = setTimeout(() => void this.refresh(), this.topics.size === 2 ? 0 : 100);
  }

  private async refresh() {
    const { signal } = this.request = new AbortController();
    try {
      const [urdf, srdf] = await Promise.all([this.description(URDF, signal), this.description(SRDF, signal)]);
      if (signal.aborted) return;
      if (!urdf || !srdf) throw new Error("Waiting for " + (!urdf ? "URDF" : "SRDF"));
      if (!this.robot || urdf !== this.previous?.urdf || srdf !== this.previous.srdf) {
        this.robot = parseDescriptions(urdf, srdf);
        this.previous = { urdf, srdf };
        this.solvers.clear();
        this.missing.clear();
        this.checkJoints();
      }
      this.issue = undefined;
      const solvers = await Promise.all(this.robot.groups.map(async ({ name }) => {
        const key = "robot_description_kinematics." + name + ".kinematics_solver";
        const value = await this.parameter(key, signal).catch(() => undefined);
        return { name, value };
      }));
      if (signal.aborted) return;
      this.solvers.clear();
      for (const { name, value } of solvers) if (value !== undefined) this.solvers.set(name, value);
    } catch (error) {
      if (signal.aborted) return;
      this.request.abort();
      this.issue = errorMessage(error);
      this.robot = this.previous = undefined;
    }
    this.changed();
    this.retry = setTimeout(() => void this.refresh(), this.robot ? 10000 : 2000);
  }

  report(models: VisualModel[]): MoveItReport {
    const { node, namespace, ik, plan, execution, jointStates } = this.endpoints;
    const robot = this.robot;
    return {
      id: this.id, node, namespace, robot: robot?.name,
      issue: robot ? undefined : this.issue ?? "Reading descriptions…",
      ik: ik?.name, plan: plan?.name, execution, jointTopic: jointStates?.topic,
      planners: this.planners, plannerIssue: this.plannerIssue, defaultPipeline: this.defaultPipeline,
      groups: robot?.groups.map((group) => ({
        ...group, solver: this.solvers.get(group.name), missingJoints: this.missing.get(group.name) ?? group.joints,
        ...matchModels(namespace, robot, group, models),
      })) ?? [],
    };
  }

  dispose() {
    this.request?.abort();
    this.plannerRequest?.abort();
    clearTimeout(this.retry);
    clearInterval(this.expiry);
    this.jointStop?.();
    this.stop.forEach((unsubscribe) => unsubscribe());
  }
}

export class MoveItDiscovery {
  private instances = new Map<string, Instance>();

  constructor(private bridge: Bridge, private changed: () => void) {}

  sync(state: BridgeState) {
    const endpoints = discoverMoveIt(state);
    for (const [node, instance] of this.instances) {
      const next = endpoints.find((e) => e.node === node);
      const old = instance.endpoints;
      if (!next || old.ik?.id !== next.ik?.id || old.plan?.id !== next.plan?.id ||
          old.parameters?.id !== next.parameters?.id || old.urdf !== next.urdf || old.srdf !== next.srdf) {
        instance.dispose();
        this.instances.delete(node);
      }
    }
    for (const next of endpoints) {
      const current = this.instances.get(next.node);
      if (current) current.sync(next);
      else this.instances.set(next.node, new Instance(this.bridge, next, this.changed));
    }
  }

  report(models: VisualModel[]) {
    return [...this.instances.values()].map((instance) => instance.report(models))
      .sort((a, b) => a.node.localeCompare(b.node));
  }

  kinematics(id: string, group: string) {
    for (const instance of this.instances.values()) {
      const match = instance.kinematics(id, group);
      if (match) return match;
    }
    return undefined;
  }

  dispose() {
    for (const instance of this.instances.values()) instance.dispose();
    this.instances.clear();
  }
}
