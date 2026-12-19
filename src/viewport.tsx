import { forwardRef, useEffect, useImperativeHandle, useLayoutEffect, useRef, useState } from "react";
import {
  AxesHelper,
  Box3,
  BufferGeometry,
  Color,
  DirectionalLight,
  Float32BufferAttribute,
  HemisphereLight,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  MOUSE,
  PerspectiveCamera,
  Scene,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { Bridge } from "./bridge";
import { MotionExecution } from "./execution";
import { GoalGizmo } from "./gizmo";
import type { GoalSession } from "./goal";
import { EMPTY_REPORT, LiveModels, type SceneReport } from "./models";
import { DEFAULT_PLANNING, type PlanningOptions } from "./planning";
import { VIEW_DEFAULTS, type Settings } from "./settings";

export type Theme = "light" | "dark";

const palettes = {
  light: { background: 0xf2f4f5, grid: 0xbed0dd, major: 0x89aac3 },
  dark: { background: 0x15191d, grid: 0x344b5c, major: 0x4d728e },
};

// Keep grid segments short. A long line crossing the camera plane can
// disappear entirely on some WebGL renderers when focusing on a small tool.
function groundGridGeometry(spacing: number) {
  const positions: number[] = [];
  const count = Math.floor(10 / spacing);
  for (let line = -count; line <= count; line++) {
    const i = line * spacing;
    for (let j = -10; j < 10; j += 0.5) {
      positions.push(i, j, 0, i, j + 0.5, 0, j, i, 0, j + 0.5, i, 0);
    }
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new Float32BufferAttribute(positions, 3));
  return geometry;
}

function groundGrid(spacing: number, z: number) {
  const lines = new LineSegments(groundGridGeometry(spacing), new LineBasicMaterial({ toneMapped: false }));
  lines.position.z = z;
  return lines;
}

export type MotionReport = {
  canPlan: boolean;
  hasPlan: boolean;
  duration: number;
  elapsed: number;
  playing: boolean;
  message?: string;
  execution: MotionExecution["state"];
};

function mountScene(host: HTMLDivElement, onContextError: (lost: boolean) => void, reportMotion: (motion: MotionReport) => void) {
  const renderer = new WebGLRenderer({ antialias: true });
  const scene = new Scene();
  const sky = new HemisphereLight(0xffffff, 0xabb9cc, 1.8);
  sky.position.set(0, 0, 1);
  const sun = new DirectionalLight(0xffffff, 2.2);
  sun.position.set(4, -4, 7);
  scene.add(sky, sun);
  const camera = new PerspectiveCamera(43, 1, 0.03, 200);
  camera.up.set(0, 0, 1);
  camera.position.set(3.4, -2.8, 2.7);

  let gridSpacing = VIEW_DEFAULTS.gridSpacing;
  const grid = groundGrid(gridSpacing, -0.01);
  scene.add(grid);
  const majorGrid = groundGrid(gridSpacing * 4, -0.004);
  scene.add(majorGrid);

  const axes = new AxesHelper(1);
  axes.scale.setScalar(VIEW_DEFAULTS.axesLength);
  axes.setColors(new Color(0xf46f76), new Color(0x49d891), new Color(0x58a7ff));
  scene.add(axes);

  const canvas = renderer.domElement;
  canvas.setAttribute("aria-label", "3D model viewport");
  canvas.setAttribute("role", "img");
  host.appendChild(canvas);

  const controls = new OrbitControls(camera, canvas);
  controls.mouseButtons = { LEFT: MOUSE.PAN, MIDDLE: MOUSE.PAN, RIGHT: MOUSE.ROTATE };
  controls.screenSpacePanning = false;
  controls.minDistance = 0.15;
  controls.maxDistance = 60;
  controls.target.set(0, 0, 0.45);
  controls.update();
  controls.saveState();

  let frame: number | undefined;
  let models: LiveModels | undefined;
  let bridge: Bridge | undefined;
  let lost = false;
  let goal: GoalSession | undefined;
  let model: string | undefined;
  let robotId: string | undefined;
  let group: string | undefined;
  let options = DEFAULT_PLANNING;
  let disposed = false;
  let lastMotion = "";
  const execution = new MotionExecution(render);
  const gizmo = new GoalGizmo(camera, canvas, controls, render);
  scene.add(gizmo.root, gizmo.accepted);
  function updateGoal() {
    const session = goal;
    return models && session && robotId && group
      ? models.updateGoal(session, model, robotId, group, () => gizmo.activeDrag(session), options) : undefined;
  }
  function updateMotion() {
    const motion = models?.motion;
    const state = execution.state;
    const report: MotionReport = {
      canPlan: !state.busy && motion?.canPlan === true,
      hasPlan: motion?.plan !== undefined,
      duration: motion?.plan?.duration ?? 0,
      elapsed: motion?.playing ? Math.min(motion.plan?.duration ?? 0, Math.round(motion.elapsed * 10) / 10) : motion?.elapsed ?? 0,
      playing: motion?.playing ?? false,
      message: motion?.message,
      execution: { ...state, canExecute: state.canExecute && motion?.canExecute === true },
    };
    const signature = JSON.stringify(report);
    if (signature !== lastMotion) {
      lastMotion = signature;
      reportMotion(report);
    }
  }
  function render() {
    if (frame === undefined && !disposed) {
      frame = requestAnimationFrame(() => {
        frame = undefined;
        models?.update();
        const accepted = updateGoal();
        gizmo.update(models && goal, accepted);
        if (!lost) renderer.render(scene, camera);
        updateMotion();
        if (models?.motion.playing) render();
      });
    }
  }

  function resize() {
    const width = host.clientWidth;
    const height = host.clientHeight;
    if (width === 0 || height === 0) {
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    render();
  }

  const contextLost = () => {
    lost = true;
    if (frame !== undefined) {
      cancelAnimationFrame(frame);
      frame = undefined;
    }
    onContextError(true);
    render();
  };
  const contextRestored = () => {
    lost = false;
    onContextError(false);
    render();
  };

  controls.addEventListener("change", render);
  canvas.addEventListener("webglcontextlost", contextLost);
  canvas.addEventListener("webglcontextrestored", contextRestored);
  const resizeObserver = new ResizeObserver(resize);
  resizeObserver.observe(host);
  window.addEventListener("resize", resize);
  resize();

  return {
    edit(next: GoalSession | undefined, source: string | undefined, id: string | undefined,
         groupName: string | undefined, node: string | undefined, planning: PlanningOptions) {
      if (goal !== next || model !== source || robotId !== id || group !== groupName) models?.clearGoal();
      goal = next;
      model = source;
      robotId = id;
      group = groupName;
      options = planning;
      execution.select(node);
      render();
    },
    command(action: MotionCommand, time?: number) {
      if (action === "stop") execution.stop();
      if (action === "dismiss") execution.dismiss();
      if (lost) return;
      models?.update();
      updateGoal();
      if (action === "plan" && !execution.state.busy) void models?.motion.request();
      if (action === "execute") execution.execute(() => models?.motion.take());
      if (action === "play") models?.motion.pauseOrPlay();
      if (action === "seek" && time !== undefined) models?.motion.seek(time);
      render();
    },
    configure(url: string | undefined, settings: Settings, report: (value: SceneReport) => void) {
      if (gridSpacing !== settings.gridSpacing) {
        gridSpacing = settings.gridSpacing;
        grid.geometry.dispose();
        majorGrid.geometry.dispose();
        grid.geometry = groundGridGeometry(gridSpacing);
        majorGrid.geometry = groundGridGeometry(gridSpacing * 4);
      }
      grid.visible = majorGrid.visible = settings.gridVisible;
      axes.visible = settings.axesVisible;
      axes.scale.setScalar(settings.axesLength);
      render();

      if (url === bridge?.url) {
        models?.sync(settings);
        return;
      }
      models?.dispose();
      execution.connect(undefined);
      bridge?.stop();
      models = undefined;
      bridge = undefined;
      report(EMPTY_REPORT);
      if (url) {
        bridge = new Bridge(url);
        models = new LiveModels(bridge, settings, scene, render, report);
        execution.connect(bridge);
        bridge.start();
      }
    },
    applyTheme(theme: Theme) {
      const palette = palettes[theme];
      scene.background = new Color(palette.background);
      grid.material.color.setHex(palette.grid);
      majorGrid.material.color.setHex(palette.major);
      render();
    },
    reset() {
      controls.reset();
    },
    focus(source: string) {
      const robot = models?.robot(source);
      if (!robot?.visible) return;
      const bounds = new Box3();
      robot.updateMatrixWorld(true);
      robot.traverseVisible((node) => {
        if (node instanceof Mesh) bounds.expandByObject(node);
      });
      if (bounds.isEmpty()) return;
      const direction = camera.position.clone().sub(controls.target).normalize();
      const fov = camera.fov * Math.PI / 360;
      const angle = Math.min(fov, Math.atan(Math.tan(fov) * camera.aspect));
      const distance = bounds.getSize(new Vector3()).length() * 0.55 / Math.sin(angle);
      bounds.getCenter(controls.target);
      camera.position.copy(controls.target).addScaledVector(direction, distance);
      controls.update();
    },
    dispose() {
      disposed = true;
      execution.dispose();
      gizmo.dispose();
      models?.dispose();
      bridge?.stop();
      if (frame !== undefined) {
        cancelAnimationFrame(frame);
      }
      resizeObserver.disconnect();
      window.removeEventListener("resize", resize);
      controls.removeEventListener("change", render);
      controls.dispose();
      canvas.removeEventListener("webglcontextlost", contextLost);
      canvas.removeEventListener("webglcontextrestored", contextRestored);
      for (const lines of [grid, majorGrid]) {
        lines.geometry.dispose();
        lines.material.dispose();
      }
      axes.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
      canvas.remove();
    },
  };
}

export type CameraAction = { focus?: string };
export type MotionCommand = "plan" | "execute" | "stop" | "play" | "seek" | "dismiss";
export type ViewportHandle = { command: (action: MotionCommand, time?: number) => void };

export const Viewport = forwardRef<ViewportHandle, {
  theme: Theme;
  settings: Settings;
  url?: string;
  camera?: CameraAction;
  goal?: GoalSession;
  model?: string;
  robotId?: string;
  group?: string;
  node?: string;
  planning: PlanningOptions;
  revision: number;
  report: (value: SceneReport) => void;
  reportMotion: (value: MotionReport) => void;
}>(function Viewport({ theme, settings, url, camera, report, goal, model, robotId, group, node, planning, revision, reportMotion }, ref) {
  const host = useRef<HTMLDivElement>(null);
  const scene = useRef<ReturnType<typeof mountScene>>();
  const [error, setError] = useState<string>();
  useImperativeHandle(ref, () => ({ command: (action, time) => scene.current?.command(action, time) }), []);
  useLayoutEffect(() => {
    if (!host.current) {
      return;
    }
    try {
      const mounted = mountScene(host.current, (lost) => setError(lost ? "WebGL context lost" : undefined), reportMotion);
      scene.current = mounted;
      return () => {
        mounted.dispose();
        scene.current = undefined;
      };
    } catch (cause) {
      setError(cause instanceof Error ? cause.message : String(cause));
      return;
    }
  }, [reportMotion]);
  useEffect(() => {
    scene.current?.applyTheme(theme);
  }, [theme]);
  useLayoutEffect(() => {
    scene.current?.configure(url, settings, report);
  }, [url, settings, report]);
  useLayoutEffect(() => {
    scene.current?.edit(goal, model, robotId, group, node, planning);
  }, [goal, model, robotId, group, node, planning, revision]);
  useEffect(() => {
    if (camera?.focus) scene.current?.focus(camera.focus);
    else if (camera) scene.current?.reset();
  }, [camera]);

  return (
    <>
      <div className="fgmc-canvas" ref={host} />
      {error && <p className="fgmc-scene-error" role="alert">3D viewport unavailable. {error}</p>}
    </>
  );
});
