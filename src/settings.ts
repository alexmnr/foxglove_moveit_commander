export const DEFAULT_FRAME = "world";

export const VIEW_DEFAULTS = {
  gridVisible: true,
  gridSpacing: 0.5,
  axesVisible: true,
  axesLength: 0.9,
};
export const VIEW_LIMITS = {
  gridSpacing: { min: 0.05, max: 10 },
  axesLength: { min: 0.01, max: 20 },
};
export const DEFAULT_OPACITY = 100;

export type Model = { source: string; prefix: string; visible: boolean; opacity: number };
export type Settings = typeof VIEW_DEFAULTS & {
  frame: string;
  models: Model[];
};

export function boundedNumber(value: unknown, fallback: number, min: number, max: number) {
  return typeof value === "number" && Number.isFinite(value)
    ? Math.min(max, Math.max(min, value))
    : fallback;
}

// Foxglove's ROS 2 bridge names parameters as /namespace/node.parameter.
export function isSource(value: string) {
  const [name, ...parameter] = value.split(".");
  return !!name && /^(\/[A-Za-z_][A-Za-z0-9_]*)+$/.test(name) &&
    parameter.every((part) => /^\w+$/.test(part));
}

export function readSettings(state: unknown): Settings {
  const saved = (state ?? {}) as Partial<Settings>;
  const models = new Map<string, Model>();
  if (Array.isArray(saved.models)) {
    for (const model of saved.models) {
      if (typeof model?.source === "string" && isSource(model.source)) {
        models.set(model.source, {
          source: model.source,
          visible: model.visible !== false,
          prefix: typeof model.prefix === "string" ? model.prefix : "",
          opacity: boundedNumber(model.opacity, DEFAULT_OPACITY, 0, 100),
        });
      }
    }
  }
  return {
    frame: typeof saved.frame === "string" ? saved.frame : DEFAULT_FRAME,
    gridVisible: saved.gridVisible !== false,
    gridSpacing: boundedNumber(saved.gridSpacing, VIEW_DEFAULTS.gridSpacing, VIEW_LIMITS.gridSpacing.min, VIEW_LIMITS.gridSpacing.max),
    axesVisible: saved.axesVisible !== false,
    axesLength: boundedNumber(saved.axesLength, VIEW_DEFAULTS.axesLength, VIEW_LIMITS.axesLength.min, VIEW_LIMITS.axesLength.max),
    models: [...models.values()],
  };
}

export function connectionUrl(connection?: { host: string; port: number }) {
  if (!connection) return undefined;
  const { host, port } = connection;
  const hostname = host.includes(":") && !host.startsWith("[") ? "[" + host + "]" : host;
  return (port === 443 ? "wss://" : "ws://") + hostname + ":" + port;
}
