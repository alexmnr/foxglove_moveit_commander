import type { PanelExtensionContext, RenderState } from "@foxglove/extension";
import { useEffect, useRef, useState } from "react";
import type { Theme } from "./viewport";

type Connection = Readonly<NonNullable<RenderState["connection"]>>;

type Source = {
  theme: Theme;
  connection?: Connection;
};

export function useFoxgloveSource(context: PanelExtensionContext): Source {
  const [source, setSource] = useState<Source>(() => ({
    theme: window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light",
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
      };
      if (!changedConnection && next.theme === previous.theme) {
        done();
        return;
      }
      latest.current = next;
      pending.current.push(done);
      setSource(next);
    };
    context.watch("connection");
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
