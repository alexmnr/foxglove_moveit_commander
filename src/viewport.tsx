import { useEffect, useRef, useState } from "react";
import {
  AxesHelper,
  Color,
  GridHelper,
  MOUSE,
  PerspectiveCamera,
  Scene,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

export type Theme = "light" | "dark";

const palettes = {
  light: { background: 0xf2f4f5, grid: 0xbed0dd, major: 0x89aac3 },
  dark: { background: 0x15191d, grid: 0x344b5c, major: 0x4d728e },
};

function mountScene(host: HTMLDivElement, onContextError: (lost: boolean) => void) {
  const renderer = new WebGLRenderer({ antialias: true });
  const scene = new Scene();
  const camera = new PerspectiveCamera(43, 1, 0.03, 200);
  camera.up.set(0, 0, 1);
  camera.position.set(5, -7, 5.5);

  const grid = new GridHelper(20, 40, 0xffffff, 0xffffff);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.01;
  scene.add(grid);
  const majorGrid = new GridHelper(20, 10, 0xffffff, 0xffffff);
  majorGrid.rotation.x = Math.PI / 2;
  majorGrid.position.z = -0.004;
  scene.add(majorGrid);

  const axes = new AxesHelper(0.9);
  axes.setColors(new Color(0xf46f76), new Color(0x49d891), new Color(0x58a7ff));
  scene.add(axes);

  const canvas = renderer.domElement;
  canvas.setAttribute("aria-label", "3D viewport with XY grid and XYZ axes");
  canvas.setAttribute("role", "img");
  host.appendChild(canvas);

  const controls = new OrbitControls(camera, canvas);
  controls.mouseButtons = { LEFT: MOUSE.PAN, MIDDLE: MOUSE.PAN, RIGHT: MOUSE.ROTATE };
  controls.screenSpacePanning = false;
  controls.minDistance = 0.15;
  controls.maxDistance = 60;

  let frame: number | undefined;
  let lost = false;
  function render() {
    if (frame === undefined && !lost) {
      frame = requestAnimationFrame(() => {
        frame = undefined;
        renderer.render(scene, camera);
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
    dispose() {
      if (frame !== undefined) {
        cancelAnimationFrame(frame);
      }
      resizeObserver.disconnect();
      window.removeEventListener("resize", resize);
      controls.removeEventListener("change", render);
      controls.dispose();
      canvas.removeEventListener("webglcontextlost", contextLost);
      canvas.removeEventListener("webglcontextrestored", contextRestored);
      grid.dispose();
      majorGrid.dispose();
      axes.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
      canvas.remove();
    },
  };
}

export function Viewport({ theme, resetCount }: { theme: Theme; resetCount: number }) {
  const host = useRef<HTMLDivElement>(null);
  const scene = useRef<ReturnType<typeof mountScene>>();
  const [error, setError] = useState<string>();
  useEffect(() => {
    if (!host.current) {
      return;
    }
    try {
      const mounted = mountScene(host.current, (lost) => setError(lost ? "WebGL context lost" : undefined));
      scene.current = mounted;
      return () => {
        mounted.dispose();
      };
    } catch (cause) {
      setError(cause instanceof Error ? cause.message : String(cause));
      return;
    }
  }, []);
  useEffect(() => {
    scene.current?.applyTheme(theme);
  }, [theme]);
  useEffect(() => {
    scene.current?.reset();
  }, [resetCount]);

  return (
    <>
      <div className="fgmc-canvas" ref={host} />
      {error && <p className="fgmc-scene-error" role="alert">3D viewport unavailable. {error}</p>}
    </>
  );
}
