// SPDX-License-Identifier: AGPL-3.0-or-later

// The local server only answers `/api/*` to the page it served, so every request from the UI
// must carry that page's token. The guard that no file reaches the network behind `apiFetch`'s
// back is in the Rust tests, where the interface sources are already read.

import { describe, expect, test } from "bun:test";

import { API_TOKEN_HEADER, apiFetch, apiToken } from "./api";

const TOKEN = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

type Captured = { url: string; init: RequestInit };

function serveToken(token: string | null): Captured[] {
  const calls: Captured[] = [];
  (globalThis as unknown as { document: unknown }).document = {
    querySelector: (selector: string) =>
      token !== null && selector === 'meta[name="terracorsa-token"]' ? { content: token } : null,
  };
  (globalThis as unknown as { fetch: unknown }).fetch = (url: string, init: RequestInit = {}) => {
    calls.push({ url, init });
    return Promise.resolve(new Response("{}", { status: 200 }));
  };
  return calls;
}

describe("apiFetch", () => {
  test("sends the token from the page's meta tag", async () => {
    const calls = serveToken(TOKEN);
    await apiFetch("/api/info");
    expect(calls.length).toBe(1);
    expect(calls[0].url).toBe("/api/info");
    const headers = new Headers(calls[0].init.headers);
    expect(headers.get(API_TOKEN_HEADER)).toBe(TOKEN);
  });

  test("the token is read from the page, not from a constant", () => {
    serveToken("otro-token");
    expect(apiToken()).toBe("otro-token");
  });

  test("a POST keeps its own headers and body", async () => {
    const calls = serveToken(TOKEN);
    await apiFetch("/api/build", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: '{"slug":"x"}',
    });
    const headers = new Headers(calls[0].init.headers);
    expect(calls[0].init.method).toBe("POST");
    expect(calls[0].init.body).toBe('{"slug":"x"}');
    expect(headers.get("Content-Type")).toBe("application/json");
    expect(headers.get(API_TOKEN_HEADER)).toBe(TOKEN);
  });

  test("a page without the meta tag sends an empty token instead of throwing", () => {
    serveToken(null);
    expect(apiToken()).toBe("");
  });
});
