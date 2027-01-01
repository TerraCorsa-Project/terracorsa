// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";
import { externalLinkUrl } from "./externalLinks";

const APP = "http://127.0.0.1:8765";

describe("externalLinkUrl", () => {
  test("http and https links to other sites go to the system browser", () => {
    expect(externalLinkUrl("https://leafletjs.com", APP)).toBe("https://leafletjs.com/");
    expect(externalLinkUrl("http://www.openstreetmap.org/copyright", APP)).toBe(
      "http://www.openstreetmap.org/copyright",
    );
  });

  test("links inside the app stay in the webview", () => {
    expect(externalLinkUrl("/api/info", APP)).toBeNull();
    expect(externalLinkUrl("#ajustes", APP)).toBeNull();
    expect(externalLinkUrl(`${APP}/index.html`, APP)).toBeNull();
  });

  test("other schemes and empty hrefs are ignored", () => {
    expect(externalLinkUrl("javascript:void(0)", APP)).toBeNull();
    expect(externalLinkUrl("mailto:a@b.c", APP)).toBeNull();
    expect(externalLinkUrl("", APP)).toBeNull();
    expect(externalLinkUrl(null, APP)).toBeNull();
  });
});
