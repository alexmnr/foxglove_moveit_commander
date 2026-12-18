import type { IWebSocket } from "@foxglove/ws-protocol";
import { expect } from "vitest";
import { Bridge, CAPABILITIES, PROTOCOLS } from "../src/bridge";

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

export function fixture() {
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

export function connect(socket: FakeSocket, capabilities: readonly string[] = CAPABILITIES) {
  socket.receive({ op: "serverInfo", name: "test", capabilities, supportedEncodings: ["cdr"] });
}
