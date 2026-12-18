import type { PanelExtensionContext, SettingsTreeChildren } from "@foxglove/extension";
import { useCallback, useEffect, useMemo, useReducer, useState } from "react";
import { GoalSession } from "./goal";
import { goalSettings } from "./goalSettings";
import { EMPTY_REPORT, type SceneReport } from "./models";
import { moveItSettings, selectMoveIt, type Selection } from "./moveitSettings";
import { boundedNumber, connectionUrl, DEFAULT_FRAME, DEFAULT_OPACITY, readSettings, VIEW_LIMITS } from "./settings";
import { useFoxgloveSource } from "./source";
import { frameName } from "./transforms";
import { Viewport, type CameraAction } from "./viewport";
import "./panel.css";

const hiddenError = "Hidden ROS 2 action endpoints are disabled.";
const enableHiddenCommand = "ros2 run foxglove_bridge foxglove_bridge --ros-args -p include_hidden:=true";

export function Panel({ context }: { context: PanelExtensionContext }) {
  const source = useFoxgloveSource(context);
  const [settings, setSettings] = useState(() => readSettings(context.initialState));
  const [camera, setCamera] = useState<CameraAction>();
  const [report, setReport] = useState(EMPTY_REPORT);
  const [selection, setSelection] = useState<Selection>({});
  const { id, group, link } = selection;
  const selectedGroup = report.moveit.find((entry) => entry.id === id)?.groups.find((entry) => entry.name === group);
  const model = selection.model ?? selectedGroup?.automatic;
  const tip = selectedGroup?.tip ?? link;
  const prefix = settings.models.find((entry) => entry.source === model)?.prefix;
  const frame = frameName(settings.frame) || DEFAULT_FRAME;
  const [revision, refreshGoal] = useReducer((n: number) => n + 1, 0);
  const goal = useMemo(() => link && tip ? new GoalSession(link, frame, refreshGoal, tip) : undefined,
    [id, group, link, tip, model, prefix, frame]);
  const updateReport = useCallback((next: SceneReport) => {
    setReport(next);
    setSelection((current) => selectMoveIt(next.moveit, current));
  }, []);

  useEffect(() => { context.saveState(settings); }, [context, settings]);

  useEffect(() => {
    const selected = new Set(settings.models.map((model) => model.source));
    const available = report.topics.filter((topic) => !selected.has(topic));
    const children: SettingsTreeChildren = {};

    function addModel(name: string) {
      setSettings((previous) => {
        if (previous.models.some((model) => model.source === name)) return previous;
        return { ...previous, models: [...previous.models, { source: name, prefix: "", visible: true, opacity: DEFAULT_OPACITY }] };
      });
    }

    for (const model of settings.models) {
      const status = report.models[model.source];
      children[model.source] = {
        label: model.source,
        icon: "Cube",
        visible: model.visible,
        defaultExpansionState: "collapsed",
        warning: status?.issues.join("\n") || undefined,
        actions: [
          { type: "action", id: "focus", label: "Focus on model", tooltip: "Focus on model",
            display: "inline", icon: "Camera", disabled: !status?.placed },
          { type: "action", id: "remove", label: "Remove model", tooltip: "Remove model",
            display: "inline", icon: "Delete", color: "error" },
        ],
        fields: {
          status: { label: "Status", input: "string", readonly: true, value: status?.message ?? report.connection },
          prefix: { label: "Frame prefix", input: "string", value: model.prefix, placeholder: "None",
            help: "Prepended literally to each URDF link. Include any trailing slash or underscore." },
          opacity: { label: "Opacity (%)", input: "number", value: model.opacity, min: 0, max: 100, step: 1 },
        },
      };
    }
    context.updatePanelSettingsEditor({
      nodes: {
        moveit: moveItSettings(report.moveit, selection),
        ...(goal ? { goal: goalSettings(goal) } : {}),
        view: {
          label: "View",
          warning: report.tfErrors.join("\n") || undefined,
          actions: [{ type: "action", id: "reset-camera", label: "Reset camera" }],
          fields: {
            frame: {
              label: "Display frame", input: "autocomplete", value: settings.frame,
              placeholder: DEFAULT_FRAME, items: report.frames,
            },
            gridVisible: { label: "Show grid", input: "boolean", value: settings.gridVisible },
            gridSpacing: {
              label: "Grid spacing (m)", input: "number", value: settings.gridSpacing,
              ...VIEW_LIMITS.gridSpacing, step: 0.05, precision: 2,
            },
            axesVisible: { label: "Show axes", input: "boolean", value: settings.axesVisible },
            axesLength: {
              label: "Axis length (m)", input: "number", value: settings.axesLength,
              ...VIEW_LIMITS.axesLength, step: 0.1, precision: 2,
            },
          },
        },
        models: {
          label: "Models",
          defaultExpansionState: "expanded",
          fields: {
            source: {
              label: "Add model", input: "select",
              options: [
                { label: available.length ? "Choose a source" : "No available description topics", value: undefined, disabled: true },
                ...available.map((topic) => ({ label: topic, value: topic })),
              ],
              disabled: available.length === 0,
            },
          },
          children,
        },
      },
      actionHandler: (action) => {
        if (action.action === "perform-node-action") {
          const { id, path } = action.payload;
          const key = path[1];
          if (id === "reset-camera") setCamera({});
          if (id === "reset-goal") goal?.reset();
          if (id === "focus" && key) setCamera({ focus: key });
          if (id === "remove" && path[0] === "models" && key) {
            setSettings((s) => ({ ...s, models: s.models.filter((m) => m.source !== key) }));
          }
        }
        if (action.action !== "update") return;
        const { path, value } = action.payload;
        const [section, key, field] = path;
        const text = typeof value === "string" ? value.trim() : "";
        if (section === "goal" && key) {
          goal?.edit(field ?? key, value);
        } else if (section === "moveit") {
          setSelection((current) => selectMoveIt(report.moveit, current, key, text));
        } else if (section === "models" && key === "source") {
          if (available.includes(text)) addModel(text);
        } else if (section === "models" && key) {
          setSettings((s) => ({ ...s, models: s.models.map((m) => {
            if (m.source !== key) return m;
            if (field === "prefix") return { ...m, prefix: text };
            if (field === "opacity") return { ...m, opacity: boundedNumber(value, m.opacity, 0, 100) };
            if ((field === "visible" || field === "visibility") && typeof value === "boolean") {
              return { ...m, visible: value };
            }
            return m;
          }) }));
        } else if (section === "view") {
          if (key === "frame") {
            setSettings((s) => ({ ...s, frame: typeof value === "string" ? value : "" }));
          } else if ((key === "gridVisible" || key === "axesVisible") && typeof value === "boolean") {
            setSettings((s) => ({ ...s, [key]: value }));
          } else if (key === "gridSpacing" || key === "axesLength") {
            const { min, max } = VIEW_LIMITS[key];
            setSettings((s) => ({ ...s, [key]: boundedNumber(value, s[key], min, max) }));
          }
        }
      },
    });
  }, [context, settings, report, selection, goal, revision]);

  return (
    <div className="fgmc" data-theme={source.theme}>
      <Viewport theme={source.theme} settings={settings} url={connectionUrl(source.connection)}
        camera={camera} report={updateReport} goal={goal} model={model} robotId={id} group={group} revision={revision} />
      {goal?.validation && (
        <div className="fgmc-ik" data-state={goal.validation.state} role="status">{goal.validation.message}</div>
      )}
      <div className="fgmc-hint" role="status">
        {!source.connection ? "Connect a Foxglove WebSocket to load models"
          : report.connection !== "connected" ? "Model connection · " + report.connection
          : settings.models.map(({ source: name, visible, opacity }) => {
            const status = report.models[name];
            if (!visible || opacity === 0 || !status || (status.placed && !status.issues.length)) return null;
            const issue = status.issues[0] ?? status.message;
            return <div key={name}>{name} · {issue}</div>;
          })}
      </div>
      {report.includeHidden === false && (
        <div className="fgmc-bridge-error" role="alert">
          {hiddenError} Restart the bridge using this command.
          <code>{enableHiddenCommand}</code>
        </div>
      )}
    </div>
  );
}
