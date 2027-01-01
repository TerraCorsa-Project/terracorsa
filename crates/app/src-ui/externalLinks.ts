// SPDX-License-Identifier: AGPL-3.0-or-later

import { apiFetch } from "./api";

/**
 * Links that point outside the app (Leaflet and OSM attributions, licences...) must open in the
 * system browser. Left alone, the webview would navigate to them and the app would be lost.
 */

/** The absolute URL to hand to the system browser, or null when the link stays in the app. */
export function externalLinkUrl(href: string | null | undefined, appOrigin: string): string | null {
  if (!href) return null;
  let url: URL;
  try {
    url = new URL(href, appOrigin);
  } catch {
    return null;
  }
  if (url.protocol !== "http:" && url.protocol !== "https:") return null;
  if (url.origin === appOrigin) return null;
  return url.href;
}

function openInSystemBrowser(url: string): void {
  apiFetch("/api/open-url", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ url }),
  }).catch(() => {});
}

/** Sends every click on an external link to the system browser instead of the webview. */
export function wireExternalLinks(doc: Document = document): void {
  const handler = (event: MouseEvent): void => {
    if (event.type === "auxclick" && event.button !== 1) return;
    const target = event.target;
    if (!(target instanceof Element)) return;
    const anchor = target.closest("a[href]");
    if (!anchor) return;
    const url = externalLinkUrl(anchor.getAttribute("href"), doc.location.origin);
    if (!url) return;
    event.preventDefault();
    event.stopPropagation();
    openInSystemBrowser(url);
  };
  doc.addEventListener("click", handler, true);
  doc.addEventListener("auxclick", handler, true);
}
