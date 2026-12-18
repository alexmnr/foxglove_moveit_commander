import { JSDOM } from "jsdom";
import { afterAll, beforeAll, vi } from "vitest";

// Retain Node's matching WebSocket, fetch, Event and AbortSignal classes.
// Only the XML parser and Three's loader progress events need browser APIs.
const { window } = new JSDOM();
beforeAll(() => {
  for (const name of ["Document", "Element", "DOMParser", "ProgressEvent"] as const) {
    vi.stubGlobal(name, window[name]);
  }
});
afterAll(() => {
  vi.unstubAllGlobals();
  window.close();
});
