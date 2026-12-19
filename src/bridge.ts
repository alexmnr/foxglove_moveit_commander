import { parse } from "@foxglove/rosmsg";
import { MessageReader, MessageWriter } from "@foxglove/rosmsg2-serialization";
import {
  BinaryOpcode,
  FetchAssetStatus,
  FoxgloveClient,
  type Channel,
  type ConnectionGraphUpdate,
  type FetchAssetResponse,
  type IWebSocket,
  type MessageData,
  type Parameter,
  type ParameterValues,
  type ServerInfo,
  type Service,
  type ServiceCallResponse,
} from "@foxglove/ws-protocol";

export const PROTOCOLS = ["foxglove.sdk.v1", FoxgloveClient.SUPPORTED_SUBPROTOCOL];
export const CAPABILITIES = ["parameters", "services", "assets", "connectionGraph"] as const;
export const LIST_PARAMETERS = "rcl_interfaces/srv/ListParameters";
const GET_PARAMETERS = "rcl_interfaces/srv/GetParameters";

type Reply = ParameterValues | ServiceCallResponse | FetchAssetResponse;
type Listener = { receive: (message: unknown) => void; failed: (error: string) => void };
type Stream = { listeners: Set<Listener>; stop: () => void; last?: unknown };
type Pending = {
  op: Reply["op"];
  serviceId?: number;
  complete: (result: Reply | Error) => void;
};
type Session = {
  socket: IWebSocket;
  client: FoxgloveClient;
  handshake: ReturnType<typeof setTimeout>;
  info?: ServerInfo;
  hiddenProbe?: number;
  graphRefresh?: ReturnType<typeof setTimeout>;
  awaitingGraph?: boolean;
};

type Graph = ReadonlyMap<string, readonly string[]>;

function graphChanged(before: Graph | undefined, after: Graph) {
  return !before || before.size !== after.size ||
    [...before].some(([name, ids]) => after.get(name)?.join() !== ids.join());
}

export type BridgeState = Readonly<{
  status: "connecting" | "connected" | "retrying" | "closed";
  detail?: string;
  protocol?: string;
  info?: ServerInfo;
  channels: readonly Channel[];
  publishedTopics?: Graph;
  subscribedTopics?: Graph;
  serviceProviders?: Graph;
  services: readonly Service[];
  includeHidden?: boolean;
}>;

export const EMPTY_STATE: BridgeState = { status: "closed", channels: [], services: [] };

export function topic(state: BridgeState, name: string, type: string) {
  if (state.publishedTopics && !state.publishedTopics.has(name)) return undefined;
  return state.channels.find((c) => c.topic === name && c.schemaName === type);
}

export function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

export class BridgeTimeout extends Error {}

export function readIncludeHidden(response: unknown): boolean | undefined {
  const reply = response as { values?: { type?: number; bool_value?: boolean }[] } | undefined;
  const value = reply?.values?.[0];
  // rcl_interfaces/msg/ParameterType.PARAMETER_BOOL
  return value?.type === 1 && typeof value.bool_value === "boolean" ? value.bool_value : undefined;
}

export function serviceSchemas(service: Service) {
  return {
    request: service.request?.schema ?? service.requestSchema,
    response: service.response?.schema ?? service.responseSchema,
  };
}

export function canCallCdr(service: Service): boolean {
  const schemas = serviceSchemas(service);
  return (
    schemas.request != undefined &&
    schemas.response != undefined &&
    [service.request, service.response].every(
      (schema) => schema == undefined || (schema.encoding === "cdr" && schema.schemaEncoding === "ros2msg"),
    )
  );
}

export function diagnoseBridge(state: BridgeState) {
  const missing = CAPABILITIES.filter((capability) => !state.info?.capabilities.includes(capability));
  const actionServices = state.services.filter(({ name }) => /\/_action\/(send_goal|get_result|cancel_goal)$/.test(name));
  const actionTopics = state.channels.filter(({ topic }) => /\/_action\/(feedback|status)$/.test(topic));
  return {
    missing,
    cdr: state.info?.supportedEncodings?.includes("cdr") === true,
    actionEndpointCount: actionServices.length + actionTopics.length,
  };
}

export class Bridge {
  #state = EMPTY_STATE;
  #listen = new Set<() => void>();
  #session?: Session;
  #retry?: ReturnType<typeof setTimeout>;
  #failures = 0;
  #requestId = 0;
  #pending = new Map<number, Pending>();
  #streams = new Map<Channel, Stream>();

  constructor(
    readonly url: string,
    private readonly createSocket: (url: string, protocols: string[]) => IWebSocket =
      (url, protocols) => new WebSocket(url, protocols),
  ) {}

  getSnapshot = (): BridgeState => this.#state;

  subscribe = (listener: () => void): (() => void) => {
    this.#listen.add(listener);
    return () => { this.#listen.delete(listener); };
  };

  start(): void {
    if (this.#session || this.#retry !== undefined) {
      return;
    }
    this.#update({ ...EMPTY_STATE, status: "connecting" });
    try {
      const socket = this.createSocket(this.url, PROTOCOLS);
      const client = new FoxgloveClient({ ws: socket });
      const session: Session = {
        socket,
        client,
        handshake: setTimeout(() => this.#disconnect(session, "No server information received"), 5_000),
      };
      this.#session = session;

      const active = <T>(handler: (event: T) => void) => (event: T) => {
        if (this.#session === session) {
          handler(event);
        }
      };
      client.on("serverInfo", active<ServerInfo>((info) => {
        if (!PROTOCOLS.includes(socket.protocol)) {
          this.#disconnect(session, "The server did not negotiate a Foxglove WebSocket protocol");
          return;
        }
        clearTimeout(session.handshake);
        this.#failures = 0;
        session.info = info;
        this.#update({ ...this.#state, status: "connected", info, protocol: socket.protocol, detail: undefined });
        if (info.capabilities.includes("connectionGraph")) {
          session.awaitingGraph = true;
          client.subscribeConnectionGraph();
        }
        this.#checkHidden(session);
      }));
      client.on("connectionGraphUpdate", active<ConnectionGraphUpdate>((update) => {
        const snapshot = session.awaitingGraph;
        session.awaitingGraph = false;
        // A bridge can return an entirely uninitialized graph even while
        // advertising active topics. Keep using those advertisements.
        if (snapshot && !update.publishedTopics.length && !update.subscribedTopics.length &&
            !update.advertisedServices.length && !update.removedTopics.length && !update.removedServices?.length) return;
        const previous = this.#state.publishedTopics;
        const publishedTopics = new Map(snapshot ? [] : previous);
        if (!snapshot && !previous) {
          for (const channel of this.#state.channels) publishedTopics.set(channel.topic, []);
        }
        for (const name of update.removedTopics) publishedTopics.delete(name);
        for (const { name, publisherIds } of update.publishedTopics) {
          if (publisherIds.length) publishedTopics.set(name, publisherIds);
          else publishedTopics.delete(name);
        }
        const subscribers = this.#state.subscribedTopics;
        const subscribedTopics = new Map(snapshot ? [] : subscribers);
        for (const name of update.removedTopics) subscribedTopics.delete(name);
        for (const { name, subscriberIds } of update.subscribedTopics) {
          if (subscriberIds.length) subscribedTopics.set(name, subscriberIds);
          else subscribedTopics.delete(name);
        }
        const providers = this.#state.serviceProviders;
        const serviceProviders = new Map(snapshot ? [] : providers);
        for (const name of update.removedServices ?? []) serviceProviders.delete(name);
        for (const { name, providerIds } of update.advertisedServices) {
          if (providerIds.length) serviceProviders.set(name, providerIds);
          else serviceProviders.delete(name);
        }
        if (graphChanged(previous, publishedTopics) || graphChanged(providers, serviceProviders) ||
            graphChanged(subscribers, subscribedTopics)) {
          this.#update({ ...this.#state, publishedTopics, subscribedTopics, serviceProviders });
        }
        // Bridge 3.6.3 can leave an advertisement alive for its own subscriber
        // and emit an empty delta on last-publisher loss. Recheck the full graph
        // after bursts of changes, without polling a stationary ROS graph.
        if (!snapshot && session.graphRefresh === undefined) {
          session.graphRefresh = setTimeout(() => {
            session.graphRefresh = undefined;
            session.awaitingGraph = true;
            client.unsubscribeConnectionGraph();
            client.subscribeConnectionGraph();
          }, 500);
        }
      }));
      client.on("advertise", active<Channel[]>((channels) => {
        const byId = new Map(this.#state.channels.map((channel) => [channel.id, channel]));
        for (const channel of channels) {
          // A repeated advertisement is not a restart. Preserve the binding
          // so an in-progress mesh load and its subscription stay intact.
          const old = byId.get(channel.id);
          if (old && old.topic === channel.topic && old.schemaName === channel.schemaName &&
              old.encoding === channel.encoding && old.schemaEncoding === channel.schemaEncoding &&
              old.schema === channel.schema) continue;
          byId.set(channel.id, channel);
        }
        this.#update({ ...this.#state, channels: [...byId.values()] });
      }));
      client.on("unadvertise", active<number[]>((ids) => {
        this.#update({ ...this.#state, channels: this.#state.channels.filter(({ id }) => !ids.includes(id)) });
      }));
      client.on("advertiseServices", active<Service[]>((services) => {
        const byId = new Map(this.#state.services.map((service) => [service.id, service]));
        for (const service of services) {
          byId.set(service.id, service);
        }
        this.#update({ ...this.#state, services: [...byId.values()] });
        this.#checkHidden(session);
      }));
      client.on("unadvertiseServices", active<number[]>((ids) => {
        const removed = new Set(ids);
        const probeRemoved = session.hiddenProbe !== undefined && removed.has(session.hiddenProbe);
        if (probeRemoved) {
          session.hiddenProbe = undefined;
        }
        this.#update({
          ...this.#state,
          services: this.#state.services.filter(({ id }) => !removed.has(id)),
          includeHidden: probeRemoved ? undefined : this.#state.includeHidden,
        });
        for (const pending of this.#pending.values()) {
          if (pending.serviceId !== undefined && removed.has(pending.serviceId)) {
            pending.complete(new Error("Service was withdrawn by the bridge"));
          }
        }
        this.#checkHidden(session);
      }));
      client.on("parameterValues", active<ParameterValues>((reply) => this.#receive(Number(reply.id), reply)));
      client.on("fetchAssetResponse", active<FetchAssetResponse>((reply) => this.#receive(reply.requestId, reply)));
      client.on("serviceCallResponse", active<ServiceCallResponse>((reply) => this.#receive(reply.callId, reply)));
      client.on("serviceCallFailure", ({ callId, serviceId, message }) => {
        const pending = this.#pending.get(callId);
        if (this.#session === session && pending?.serviceId === serviceId) {
          pending.complete(new Error(message));
        }
      });
      client.on("close", (event) => this.#disconnect(session, event.reason || "Bridge connection closed"));
      client.on("error", (error) => {
        // An SDK may send operations that the protocol library does not use. Keep the
        // connection until the socket closes, or until the server info deadline passes.
        if (this.#session === session && !session.info) {
          this.#update({ ...this.#state, detail: error.message });
        }
      });
    } catch (error) {
      this.#scheduleRetry(errorMessage(error));
    }
  }

  stop(): void {
    clearTimeout(this.#retry);
    this.#retry = undefined;
    this.#failures = 0;
    this.#release(new Error("Bridge connection stopped"));
    this.#update(EMPTY_STATE);
  }

  // Subscriptions belong to one advertisement in one connection. The scene
  // reconciles them by topic when the bridge replaces a channel or reconnects.
  listen(channel: Channel, receive: (message: unknown) => void, failed: (error: string) => void) {
    const session = this.#session;
    if (!session?.info || !this.#state.channels.includes(channel)) {
      throw new Error("Topic is no longer advertised");
    }
    if (channel.encoding !== "cdr" || (channel.schemaEncoding && channel.schemaEncoding !== "ros2msg")) {
      throw new Error("Expected a ROS 2 CDR topic with a ros2msg schema");
    }
    // The viewport and MoveIt may need the same transient-local description.
    // Subscribe once and replay the latest XML to late local consumers.
    const listener = { receive, failed };
    let stream = this.#streams.get(channel);
    if (!stream) {
      stream = this.#openStream(session, channel);
      this.#streams.set(channel, stream);
    }
    stream.listeners.add(listener);
    if (stream.last !== undefined) receive(stream.last);
    return () => {
      if (stream.listeners.delete(listener) && !stream.listeners.size) {
        this.#streams.delete(channel);
        stream.stop();
      }
    };
  }

  #openStream(session: Session, channel: Channel): Stream {
    const reader = new MessageReader(parse(channel.schema, { ros2: true }));
    const id = session.client.subscribe(channel.id);
    const stream: Stream = {
      listeners: new Set(),
      stop: () => {
        session.client.off("message", handler);
        if (this.#session === session) session.client.unsubscribe(id);
      },
    };
    const handler = (message: MessageData) => {
      if (message.subscriptionId !== id || this.#session !== session) {
        return;
      }
      let decoded: unknown;
      try {
        decoded = reader.readMessage(message.data);
      } catch (error) {
        for (const listener of stream.listeners) listener.failed(errorMessage(error));
        return;
      }
      if (channel.schemaName === "std_msgs/msg/String") stream.last = decoded;
      for (const listener of stream.listeners) {
        try {
          listener.receive(decoded);
        } catch (error) {
          listener.failed(errorMessage(error));
        }
      }
    };
    session.client.on("message", handler);
    return stream;
  }

  async getParameters(names: string[], signal?: AbortSignal): Promise<Parameter[]> {
    const { client } = this.#ready("parameters");
    return await this.#request("parameterValues", "Parameter read",
      (id) => client.getParameters(names, String(id)),
      (reply) => {
        if (reply.op !== "parameterValues") {
          throw new Error("Unexpected parameter response");
        }
        return reply.parameters;
      }, undefined, signal);
  }

  async fetchAsset(uri: string): Promise<Uint8Array> {
    const { client } = this.#ready("assets");
    return await this.#request(BinaryOpcode.FETCH_ASSET_RESPONSE, "Asset fetch",
      (id) => client.fetchAsset(uri, id),
      (reply) => {
        if (reply.op !== BinaryOpcode.FETCH_ASSET_RESPONSE) {
          throw new Error("Unexpected asset response");
        }
        if (reply.status !== FetchAssetStatus.SUCCESS) {
          throw new Error(reply.error || "Asset fetch failed");
        }
        const { buffer, byteOffset, byteLength } = reply.data;
        return new Uint8Array(buffer, byteOffset, byteLength);
      });
  }

  async callService(serviceId: number, request: unknown, signal?: AbortSignal): Promise<unknown> {
    const { client, info } = this.#ready("services");
    const service = this.#state.services.find(({ id }) => id === serviceId);
    if (service == undefined) {
      throw new Error("Service is no longer advertised");
    }
    if (!info?.supportedEncodings?.includes("cdr") || !canCallCdr(service)) {
      throw new Error("ROS 2 CDR request and response schemas are required");
    }
    const schemas = serviceSchemas(service);
    const writer = new MessageWriter(parse(schemas.request ?? "", { ros2: true }));
    const reader = new MessageReader(parse(schemas.response ?? "", { ros2: true }));
    const data = writer.writeMessage(request);
    return await this.#request(BinaryOpcode.SERVICE_CALL_RESPONSE, service.name,
      (callId) => client.sendServiceCallRequest({ serviceId, callId, encoding: "cdr", data }),
      (reply) => {
        if (reply.op !== BinaryOpcode.SERVICE_CALL_RESPONSE || reply.encoding !== "cdr") {
          throw new Error("Unexpected service response encoding");
        }
        return reader.readMessage(reply.data);
      }, serviceId, signal);
  }

  advertiseCdr(topic: string, schemaName: string, schema: string) {
    const session = this.#ready("clientPublish");
    if (!session.info?.supportedEncodings?.includes("cdr")) throw new Error("Bridge does not support CDR publishing");
    const { client } = session;
    const writer = new MessageWriter(parse(schema, { ros2: true }));
    const id = client.advertise({ topic, schemaName, encoding: "cdr", schemaEncoding: "ros2msg", schema });
    let disposed = false;
    return {
      send: (message: unknown) => {
        if (disposed || this.#session !== session) throw new Error("Publisher is disconnected");
        client.sendMessage(id, writer.writeMessage(message));
      },
      dispose: () => {
        if (!disposed && this.#session === session) client.unadvertise(id);
        disposed = true;
      },
    };
  }

  #ready(capability: string): Session {
    const session = this.#session;
    if (!session?.info) {
      throw new Error("Bridge is disconnected");
    }
    if (!session.info.capabilities.includes(capability)) {
      throw new Error(`Bridge does not advertise ${capability}`);
    }
    return session;
  }

  #request<T>(
    op: Reply["op"],
    label: string,
    send: (id: number) => void,
    decode: (reply: Reply) => T,
    serviceId?: number,
    signal?: AbortSignal,
  ): Promise<T> {
    const id = ++this.#requestId;
    return new Promise((resolve, reject) => {
      signal?.throwIfAborted();
      const abort = () => complete(new Error(label + " cancelled"));
      const complete = (result: Reply | Error) => {
        clearTimeout(timeout);
        signal?.removeEventListener("abort", abort);
        this.#pending.delete(id);
        try {
          if (result instanceof Error) {
            throw result;
          }
          resolve(decode(result));
        } catch (error) {
          reject(error);
        }
      };
      const timeout = setTimeout(() => complete(new BridgeTimeout(`${label} timed out`)), 8_000);
      signal?.addEventListener("abort", abort, { once: true });
      this.#pending.set(id, { op, serviceId, complete });
      try {
        send(id);
      } catch (error) {
        complete(new Error(errorMessage(error)));
      }
    });
  }

  #receive(id: number, reply: Reply): void {
    const pending = this.#pending.get(id);
    if (pending?.op === reply.op &&
      (reply.op !== BinaryOpcode.SERVICE_CALL_RESPONSE || pending.serviceId === reply.serviceId)) {
      pending.complete(reply);
    }
  }

  #checkHidden(session: Session): void {
    if (session.hiddenProbe !== undefined || !session.info?.capabilities.includes("services")) {
      return;
    }
    // The ROS bridge excludes its own node from getParameters, but advertises
    // the node's standard read-only ROS service unless filtered by configuration.
    const candidates = this.#state.services.filter((service) =>
      service.type === GET_PARAMETERS &&
      service.name.endsWith("/foxglove_bridge/get_parameters") &&
      canCallCdr(service));
    const service = candidates.find(({ name }) => name === "/foxglove_bridge/get_parameters")
      ?? (candidates.length === 1 ? candidates[0] : undefined);
    if (!service) {
      return;
    }
    session.hiddenProbe = service.id;
    void this.callService(service.id, { names: ["include_hidden"] }).then((reply) => {
      const includeHidden = readIncludeHidden(reply);
      if (this.#session === session && session.hiddenProbe === service.id && includeHidden !== undefined) {
        this.#update({ ...this.#state, includeHidden });
      }
    }).catch(() => {
      // Action advertisements remain a usable check even if the node is renamed
      // or the bridge's own parameter services are filtered.
    });
  }

  #update(state: BridgeState): void {
    this.#state = state;
    for (const listener of this.#listen) {
      listener();
    }
  }

  #release(reason: Error): void {
    const session = this.#session;
    this.#session = undefined;
    this.#streams.clear();
    if (session) {
      clearTimeout(session.handshake);
      clearTimeout(session.graphRefresh);
      session.socket.onerror = null;
      session.socket.onopen = null;
      session.socket.onmessage = null;
      session.socket.onclose = null;
      session.client.close();
    }
    for (const pending of this.#pending.values()) {
      pending.complete(reason);
    }
  }

  #disconnect(session: Session, detail: string): void {
    if (this.#session === session) {
      this.#release(new Error(detail));
      this.#scheduleRetry(detail);
    }
  }

  #scheduleRetry(detail: string): void {
    const delay = Math.min(500 * 2 ** this.#failures++, 10_000);
    this.#retry = setTimeout(() => {
      this.#retry = undefined;
      this.start();
    }, delay);
    this.#update({ ...EMPTY_STATE, status: "retrying", detail });
  }
}
