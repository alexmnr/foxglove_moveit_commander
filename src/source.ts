import type { PanelExtensionContext, RenderState } from "@foxglove/extension";
import { useEffect, useRef, useState } from "react";
import type { Theme } from "./viewport";

type Connection = Readonly<NonNullable<RenderState["connection"]>>;

type Source = {
  theme: Theme;
  connection?: Connection;
  servicesAvailable: boolean;
  actionTopicsVisible: boolean;
};

export function useFoxgloveSource(context: PanelExtensionContext): Source {
  const [source, setSource] = useState<Source>(() => ({
    theme: window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light",
    servicesAvailable: false,
    actionTopicsVisible: false,
  }));
  const latest = useRef(source);
  const pending = useRef<(() => void)[]>([]);

  useEffect(() => {
    context.onRender = (update, done) => {
      const previous = latest.current;
      const connection = Object.hasOwn(update, "connection") ? update.connection : previous.connection;
      const changedConnection = connection?.host !== previous.connection?.host ||
        connection?.port !== previous.connection?.port;
      const next: Source = {
        theme: update.colorScheme ?? previous.theme,
        connection,
        servicesAvailable: context.callService != undefined,
        actionTopicsVisible: connection != undefined && (
          update.topics?.some(({ name }) => /\/_action\/(feedback|status)$/.test(name)) ??
          (!changedConnection && previous.actionTopicsVisible)
        ),
      };
      if (!changedConnection && next.theme === previous.theme &&
          next.servicesAvailable === previous.servicesAvailable &&
          next.actionTopicsVisible === previous.actionTopicsVisible) {
        done();
        return;
      }
      latest.current = next;
      pending.current.push(done);
      setSource(next);
    };
    context.watch("connection");
    context.watch("topics");
    context.watch("colorScheme");
    return () => {
      context.onRender = undefined;
      pending.current.splice(0).forEach((done) => done());
    };
  }, [context]);

  useEffect(() => {
    pending.current.splice(0).forEach((done) => done());
  }, [source]);
  return source;
}

export function readIncludeHidden(response: unknown): boolean | undefined {
  const reply = response as { values?: { type?: number; bool_value?: boolean }[] } | undefined;
  const value = reply?.values?.[0];
  // rcl_interfaces/msg/ParameterType.PARAMETER_BOOL
  return value?.type === 1 && typeof value.bool_value === "boolean" ? value.bool_value : undefined;
}

type ProbeResult = "enabled" | "disabled" | "unverified";

export function useHiddenEndpoints(context: PanelExtensionContext, source: Source, bridgeNode: string) {
  const { connection, servicesAvailable } = source;
  const service = `${bridgeNode}/get_parameters`;
  const key = connection && servicesAvailable ? JSON.stringify([connection.host, connection.port, service]) : undefined;
  const [lastProbe, setLastProbe] = useState<{ key: string; result: ProbeResult }>();

  useEffect(() => {
    if (!key) {
      setLastProbe(undefined);
      return;
    }
    let disposed = false;
    let refresh: ReturnType<typeof setTimeout>;
    async function check(probeKey: string) {
      let result: ProbeResult = "unverified";
      try {
        const reply = await context.callService?.(service, { names: ["include_hidden"] });
        const enabled = readIncludeHidden(reply);
        if (enabled !== undefined) {
          result = enabled ? "enabled" : "disabled";
        }
      } catch {
        // The service can be unavailable during discovery or a reconnect.
      }
      if (!disposed) {
        setLastProbe((previous) => previous?.key === probeKey && previous.result === result
          ? previous
          : { key: probeKey, result });
        refresh = setTimeout(() => void check(probeKey), result === "unverified" ? 2_000 : 5_000);
      }
    }
    void check(key);
    return () => {
      disposed = true;
      clearTimeout(refresh);
    };
  }, [context, key, service]);

  if (!connection) {
    return "disconnected";
  }
  const result = lastProbe?.key === key ? lastProbe?.result : undefined;
  if (result === "enabled" || result === "disabled") {
    return result;
  }
  if (source.actionTopicsVisible) {
    return "visible";
  }
  return key && !result ? "checking" : "unverified";
}
