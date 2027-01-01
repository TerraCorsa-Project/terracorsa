// SPDX-License-Identifier: AGPL-3.0-or-later

/// Every request to the local server goes through here: the server only answers `/api/*` to
/// the page it served itself, and recognises it by the token in this `<meta>`.
export const API_TOKEN_HEADER = "X-TerraCorsa-Token";
export const API_TOKEN_META = 'meta[name="terracorsa-token"]';

export function apiToken(): string {
  if (typeof document === "undefined") return "";
  const meta = document.querySelector<HTMLMetaElement>(API_TOKEN_META);
  return meta?.content ?? meta?.getAttribute("content") ?? "";
}

/// `fetch` for the app's own server, with the session token attached.
export function apiFetch(input: string, init: RequestInit = {}): Promise<Response> {
  const headers = new Headers(init.headers);
  headers.set(API_TOKEN_HEADER, apiToken());
  return fetch(input, { ...init, headers });
}
