import { BinaryOpcode, type IWebSocket } from "@foxglove/ws-protocol";
import { afterEach, describe, expect, it, vi } from "vitest";
import { Bridge, CAPABILITIES, PROTOCOLS, canCallCdr, diagnoseBridge } from "../src/bridge";

class FakeSocket implements IWebSocket {
  binaryType = "";
  protocol = PROTOCOLS[0] ?? "";
  onerror: IWebSocket["onerror"];
  onopen: IWebSocket["onopen"];
  onclose: IWebSocket["onclose"];
  onmessage: IWebSocket["onmessage"];
  sent: (string | ArrayBuffer | ArrayBufferView)[] = [];
  closed = false;

  send(data: string | ArrayBuffer | ArrayBufferView) { this.sent.push(data); }
  close() { this.closed = true; }
  receive(data: object | ArrayBuffer) {
    this.onmessage?.({ data: data instanceof ArrayBuffer ? data : JSON.stringify(data) });
  }
  lastCommand() {
    const message = this.sent.at(-1);
    if (typeof message !== "string") {
      throw new Error("No JSON command sent");
    }
    return JSON.parse(message);
  }
}

function fixture() {
  const sockets: FakeSocket[] = [];
  const bridge = new Bridge("ws://localhost:8765", (_url, protocols) => {
    expect(protocols).toEqual(["foxglove.sdk.v1", "foxglove.websocket.v1"]);
    const socket = new FakeSocket();
    sockets.push(socket);
    return socket;
  });
  bridge.start();
  return { bridge, sockets, socket: sockets[0]! };
}

function connect(socket: FakeSocket, capabilities: readonly string[] = CAPABILITIES) {
  socket.receive({ op: "serverInfo", name: "test", capabilities, supportedEncodings: ["cdr"] });
}

function assetReply(id: number, status: number, payload: Uint8Array) {
  const bytes = new Uint8Array(10 + payload.length);
  bytes[0] = BinaryOpcode.FETCH_ASSET_RESPONSE;
  const view = new DataView(bytes.buffer);
  view.setUint32(1, id, true);
  view.setUint8(5, status);
  view.setUint32(6, status ? payload.length : 0, true);
  bytes.set(payload, 10);
  return bytes.buffer;
}

afterEach(() => vi.useRealTimers());

describe("bridge", () => {
  it("advertises, updates and withdraws schemas and checks action endpoint exposure", () => {
    const { bridge, socket } = fixture();
    try {
      connect(socket, ["parameters", "services"]);
      const channel = { id: 12, topic: "/fibonacci/_action/feedback", schema: "int32[] sequence" };
      const service = { id: 7, name: "/fibonacci/_action/get_result", type: "example_interfaces/action/Fibonacci_GetResult" };
      socket.receive({ op: "advertise", channels: [channel] });
      socket.receive({ op: "advertiseServices", services: [service] });
      expect(bridge.getSnapshot().channels).toEqual([channel]);
      expect(bridge.getSnapshot().services).toEqual([service]);
      expect(diagnoseBridge(bridge.getSnapshot())).toEqual({
        missing: ["assets", "connectionGraph"], cdr: true, actionEndpointCount: 2,
      });
      socket.receive({ op: "unadvertise", channelIds: [12] });
      socket.receive({ op: "unadvertiseServices", serviceIds: [7] });
      expect(diagnoseBridge(bridge.getSnapshot()).actionEndpointCount).toBe(0);
    } finally {
      bridge.stop();
    }
  });

  it("correlates concurrent parameter reads and asset responses", async () => {
    const { bridge, socket } = fixture();
    try {
      connect(socket);
      const first = bridge.getParameters(["/a.x"]);
      const one = socket.lastCommand().id;
      const second = bridge.getParameters(["/b.y"]);
      const two = socket.lastCommand().id;
      const asset = bridge.fetchAsset("package://example/cube.stl");
      const requestId = socket.lastCommand().requestId;
      socket.receive({ op: "parameterValues", id: two, parameters: [{ name: "/b.y", value: true }] });
      socket.receive(assetReply(requestId, 0, Uint8Array.of(1, 2, 3)));
      socket.receive({ op: "parameterValues", id: one, parameters: [{ name: "/a.x", value: 5 }] });
      await expect(first).resolves.toEqual([{ name: "/a.x", value: 5 }]);
      await expect(second).resolves.toEqual([{ name: "/b.y", value: true }]);
      await expect(asset).resolves.toEqual(Uint8Array.of(1, 2, 3));

      const denied = bridge.fetchAsset("package://example/denied.stl");
      socket.receive(assetReply(socket.lastCommand().requestId, 1, new TextEncoder().encode("Denied by bridge")));
      await expect(denied).rejects.toThrow("Denied by bridge");
    } finally {
      bridge.stop();
    }
  });

  it("clears discovery and pending requests on close, and ignores old replies after reconnect", async () => {
    vi.useFakeTimers();
    const { bridge, socket, sockets } = fixture();
    connect(socket);
    socket.receive({ op: "advertise", channels: [{ id: 3, topic: "/old" }] });
    const oldCallback = socket.onmessage;
    const pending = bridge.getParameters(["/node.test"]);
    socket.onclose?.({ reason: "Test disconnect" });
    await expect(pending).rejects.toThrow("Test disconnect");
    expect(bridge.getSnapshot()).toMatchObject({ status: "retrying", channels: [], services: [] });
    await vi.advanceTimersByTimeAsync(500);
    expect(sockets).toHaveLength(2);
    connect(sockets[1]!);
    oldCallback?.({ data: JSON.stringify({ op: "advertise", channels: [{ id: 3, topic: "/old" }] }) });
    expect(bridge.getSnapshot()).toMatchObject({ status: "connected", channels: [] });
    bridge.stop();
    expect(sockets[1]?.closed).toBe(true);
    await vi.advanceTimersByTimeAsync(15_000);
    expect(sockets).toHaveLength(2);
  });

  it("times out a missing handshake and unanswered requests", async () => {
    vi.useFakeTimers();
    const { bridge, sockets } = fixture();
    try {
      await vi.advanceTimersByTimeAsync(5_000);
      expect(bridge.getSnapshot()).toMatchObject({ status: "retrying", detail: "No server information received" });
      await vi.advanceTimersByTimeAsync(500);
      connect(sockets[1]!);
      const pending = bridge.getParameters([]);
      const assertion = expect(pending).rejects.toThrow("Parameter read timed out");
      await vi.advanceTimersByTimeAsync(8_000);
      await assertion;
    } finally {
      bridge.stop();
    }
  });

  it("rejects a pending service call when its advertisement goes away", async () => {
    const { bridge, socket } = fixture();
    try {
      connect(socket);
      const service = { id: 9, name: "/list_parameters", type: "rcl_interfaces/srv/ListParameters", requestSchema: "", responseSchema: "bool success" };
      expect(canCallCdr(service)).toBe(true);
      socket.receive({ op: "advertiseServices", services: [service] });
      const pending = bridge.callService(service.id, {});
      socket.receive({ op: "unadvertiseServices", serviceIds: [service.id] });
      await expect(pending).rejects.toThrow("Service was withdrawn");
    } finally {
      bridge.stop();
    }
  });
});
