// SPDX-License-Identifier: AGPL-3.0-or-later

// Bun inlines stylesheets imported with `with { type: "text" }` as a string, so the app can
// ship Leaflet's CSS inside app.js and work without a network.

declare module "*.css" {
  const css: string;
  export default css;
}
