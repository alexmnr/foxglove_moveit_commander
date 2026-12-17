export const DEFAULT_BRIDGE_NODE = "/foxglove_bridge";

export function isBridgeNode(value: string): boolean {
  return /^(\/[A-Za-z_][A-Za-z0-9_]*)+$/.test(value);
}

export function readBridgeNode(state: unknown): string {
  if (state != null && typeof state === "object" && "bridgeNode" in state &&
      typeof state.bridgeNode === "string" && isBridgeNode(state.bridgeNode)) {
    return state.bridgeNode;
  }
  return DEFAULT_BRIDGE_NODE;
}
