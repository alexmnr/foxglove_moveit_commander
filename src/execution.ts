import { errorMessage, type Bridge } from "./bridge";
import { discoverMoveIt, type ExecutionEndpoints } from "./interfaces";
import { moveItError, type MoveItError, type Plan } from "./planning";

type Action = ExecutionEndpoints & { node: string };
type GoalId = { uuid: Uint8Array };
type StatusArray = { status_list: { goal_info: { goal_id: GoalId }; status: number }[] };
type Feedback = { goal_id: GoalId; state?: string; feedback?: { state: string } };
type Result = { status: number; error_code?: MoveItError; result?: { error_code?: MoveItError } };
type Outcome = { node: string; message: string };
type Run = {
  id: GoalId;
  node: string;
  base: string;
  url: string;
  accepted: boolean;
  readyToStop: boolean;
  executingSince?: number;
  stopping: boolean;
  terminal: boolean;
  feedback?: string;
  unknown?: string;
  resultUnknown?: boolean;
  submitting: boolean;
};

function goalId(): GoalId {
  const uuid = crypto.getRandomValues(new Uint8Array(16));
  uuid[6] = (uuid[6]! & 0x0f) | 0x40;
  uuid[8] = (uuid[8]! & 0x3f) | 0x80;
  return { uuid };
}

function sameGoal(expected: GoalId, received?: GoalId) {
  return received?.uuid?.length === 16 && expected.uuid.every((byte, i) => byte === received.uuid[i]);
}

export class MotionExecution {
  private bridge?: Bridge;
  private unsubscribe?: () => void;
  private action?: Action;
  private selected?: string;
  private run?: Run;
  private outcome?: Outcome;
  private publisher?: ReturnType<Bridge["advertiseCdr"]>;
  private stopTopic?: string;
  private stopReadyAt = Infinity;
  private stopTimer?: ReturnType<typeof setTimeout>;
  private watch?: AbortController;
  private unlisten: (() => void)[] = [];
  private resultRetry?: ReturnType<typeof setTimeout>;
  private stopFallback?: ReturnType<typeof setTimeout>;
  private resultPending = false;

  constructor(private changed: () => void) {}

  connect(bridge?: Bridge) {
    if (bridge === this.bridge) return;
    this.unsubscribe?.();
    this.unbind();
    this.prepareStop(undefined);
    this.bridge = bridge;
    this.unsubscribe = bridge?.subscribe(() => this.sync());
    this.sync();
  }

  select(node?: string) {
    if (this.selected === node) return;
    this.selected = node;
    this.sync();
  }

  private sync() {
    const bridge = this.bridge;
    const run = this.run;
    const target = run ? run.url === bridge?.url ? run.node : undefined : this.selected;
    const match = bridge && target && discoverMoveIt(bridge.getSnapshot()).find(({ node }) => node === target);
    const action = match && match.action && (!run || run.base === match.action.base) ?
      { ...match.action, node: match.node } : undefined;
    if (this.action?.node !== action?.node || this.action?.sendGoal.id !== action?.sendGoal.id ||
        this.action?.getResult.id !== action?.getResult.id || this.action?.feedback !== action?.feedback ||
        this.action?.status !== action?.status) {
      if (run?.submitting && this.watch) {
        run.submitting = false;
        run.unknown = "Goal submission uncertain · MoveIt action connection changed";
      }
      this.unbind();
    }
    this.action = action;
    this.prepareStop(action?.stopTopic);
    if (run && !action) {
      run.unknown = "Execution outcome unknown · waiting for its MoveIt action to return";
      run.submitting = false;
    }
    if (run && action && !this.watch) this.track(action, run);
    this.changed();
  }

  private prepareStop(topic?: string) {
    if (topic === this.stopTopic) return;
    this.publisher?.dispose();
    clearTimeout(this.stopTimer);
    this.publisher = undefined;
    this.stopReadyAt = Infinity;
    this.stopTopic = topic;
    if (topic && this.bridge) {
      try {
        this.publisher = this.bridge.advertiseCdr(topic, "std_msgs/msg/String", "string data");
        // Discovery of the pre-advertised ROS publisher happens asynchronously.
        this.stopReadyAt = performance.now() + 750;
        this.stopTimer = setTimeout(this.changed, 750);
      } catch {
        // The execution control remains disabled until a Stop publisher is available.
      }
    }
  }

  get state() {
    const run = this.run;
    const outcome = !this.selected || this.outcome?.node === this.selected ? this.outcome : undefined;
    const stopReady = this.publisher !== undefined && performance.now() >= this.stopReadyAt;
    const message = run ? (run.unknown ?? (run.stopping ? "Stop sent · waiting for the action result" :
      run.submitting ? "Submitting trajectory…" : run.feedback ? "Executing trajectory · " + run.feedback :
        "Trajectory accepted")) : outcome?.message;
    const executing = run && (run.readyToStop || (run.executingSince !== undefined &&
      performance.now() - run.executingSince >= 750));
    return {
      node: run?.node ?? outcome?.node,
      message,
      busy: Boolean(run),
      canExecute: !run && Boolean(this.action && this.action.node === this.selected && stopReady),
      canStop: Boolean(run && !run.terminal && !run.resultUnknown && !run.stopping && executing &&
        this.action?.node === this.selected && this.selected === run.node && stopReady),
      canDismiss: Boolean(run?.resultUnknown),
      unavailable: !this.action ? "ExecuteTrajectory action unavailable" :
        !this.publisher ? "Stop requires clientPublish and the selected MoveIt execution event subscriber" :
        !stopReady ? "Preparing Stop publisher…" : undefined,
    };
  }

  execute(plan: () => Plan | undefined) {
    const { bridge, action } = this;
    if (!bridge || !action || !this.state.canExecute) return;
    const retained = plan();
    if (!retained) return;
    const run: Run = { id: goalId(), node: action.node, base: action.base, url: bridge.url,
      accepted: false, readyToStop: false, stopping: false, terminal: false, submitting: true };
    this.run = run;
    this.outcome = undefined;
    this.track(action, run);
    this.changed();
    const watch = this.watch;
    if (!watch) {
      this.finish(run, "Execution unavailable · action tracking could not start");
      return;
    }
    // Foxglove Bridge 3.6.3 flattens the ROS action payloads in ros2msg.
    // The CDR writer consumes only the fields in the advertised schema.
    const goal = { trajectory: retained.trajectory, controller_names: [] };
    void bridge.callService(action.sendGoal.id, { goal_id: run.id, ...goal, goal }, watch.signal).then((reply) => {
      if (this.watch !== watch || this.run !== run) return;
      run.submitting = false;
      const accepted = (reply as { accepted?: boolean })?.accepted;
      if (accepted === false) return this.finish(run, "MoveIt rejected the trajectory goal");
      if (accepted !== true) throw new Error("Invalid goal acceptance response");
      run.accepted = true;
      run.unknown = undefined;
      this.getResult(run);
      this.changed();
    }).catch((error) => {
      if (this.watch !== watch || this.run !== run) return;
      run.submitting = false;
      if (!run.accepted) run.unknown = "Goal submission uncertain · " + errorMessage(error);
      this.getResult(run);
      this.changed();
    });
  }

  private track(action: Action, run: Run) {
    const bridge = this.bridge!;
    const watch = this.watch = new AbortController();
    const failed = (error: string) => {
      if (this.watch !== watch || this.run !== run) return;
      run.unknown = "Execution feedback unavailable · " + error;
      this.changed();
    };
    try {
      this.unlisten.push(bridge.listen(action.feedback, (message) => {
        const { goal_id, state, feedback } = message as Feedback;
        if (!sameGoal(run.id, goal_id)) return;
        run.feedback = state ?? feedback?.state;
        run.readyToStop = true;
        this.observed(run);
      }, failed));
      this.unlisten.push(bridge.listen(action.status, (message) => {
        const status = (message as StatusArray).status_list.find(({ goal_info }) => sameGoal(run.id, goal_info.goal_id))?.status;
        if (!status) return;
        run.terminal = status >= 4;
        // A late subscriber can miss MONITOR. Give the action callback time
        // to hand off to the trajectory manager before sending a Stop event.
        if (status === 2 && run.executingSince === undefined) {
          run.executingSince = performance.now();
          this.stopFallback = setTimeout(this.changed, 750);
        }
        if (run.terminal) clearTimeout(this.resultRetry);
        this.observed(run);
      }, failed));
    } catch {
      this.unbind();
    }
    if (!run.submitting) this.getResult(run);
  }

  private observed(run: Run) {
    run.accepted = true;
    run.unknown = undefined;
    run.resultUnknown = false;
    this.getResult(run);
    this.changed();
  }

  private getResult(run: Run) {
    const { bridge, action, watch } = this;
    if (!bridge || !action || !watch || this.resultPending || run.resultUnknown) return;
    clearTimeout(this.resultRetry);
    this.resultPending = true;
    void bridge.callService(action.getResult.id, { goal_id: run.id }, watch.signal).then((reply) => {
      if (this.watch !== watch || this.run !== run) return;
      const { status, error_code, result } = reply as Result;
      const code = error_code ?? result?.error_code;
      if (status === 4 && code?.val === 1) return this.finish(run, "Execution succeeded");
      if (status === 5 || (status === 6 && code?.val === -7)) {
        return this.finish(run, run.stopping ? "Execution stopped" : "Execution preempted");
      }
      if (status === 4 || status === 6) return this.finish(run, "Execution failed · " + moveItError(code));
      this.resultPending = false;
      if (status === 0 && !run.submitting) {
        run.resultUnknown = true;
        run.unknown = "MoveIt has no result for this goal. Confirm the robot is idle before clearing this execution.";
        this.changed();
      } else {
        this.retryResult(run);
      }
    }).catch((error) => {
      if (this.watch !== watch || this.run !== run) return;
      this.resultPending = false;
      if (!run.submitting && (!run.accepted || run.terminal)) {
        run.unknown = "Waiting for execution result · " + errorMessage(error);
        this.changed();
      }
      // get_result is read-only. Never repeat send_goal or Stop.
      this.retryResult(run);
    });
  }

  private retryResult(run: Run) {
    this.resultRetry = setTimeout(() => this.getResult(run), 1000);
  }

  stop() {
    const run = this.run;
    if (!run || !this.state.canStop) return;
    try {
      this.publisher!.send({ data: "stop" });
      run.stopping = true;
    } catch (error) {
      run.unknown = "Stop delivery uncertain · " + errorMessage(error);
    }
    this.changed();
  }

  dismiss() {
    if (this.run?.resultUnknown) this.finish(this.run, "Unknown execution cleared");
  }

  private finish(run: Run, message: string) {
    this.run = undefined;
    this.outcome = { node: run.node, message };
    this.unbind();
    this.sync();
  }

  private unbind() {
    clearTimeout(this.resultRetry);
    clearTimeout(this.stopFallback);
    this.watch?.abort();
    this.watch = undefined;
    this.unlisten.splice(0).forEach((stop) => stop());
    this.resultPending = false;
  }

  dispose() {
    this.connect(undefined);
  }
}
