[Español](problemas.md) · **English**

# Troubleshooting

Practical fixes for the most common issues when downloading map data, building tracks, or loading them in Assetto Corsa.

---

## 1. Upstream services down or slow

External providers degrade gracefully whenever cached data or fallbacks exist, though each behaves slightly differently:

### Overpass API is unreachable or rate-limited (`429` / `504`)
- TerraCorsa tries multiple public Overpass mirrors in order and reuses cached responses on disk.
- When the stage's box is too big for one mirror to answer at once (the query runs out of time or memory server-side), TerraCorsa cuts it into tiles, asks for each one and merges the answers: the same track, a little slower. Every tile is kept in the disk cache, so a retry resumes where it stopped.
- If no mirror returns data at all, the error lists what each one answered and which region covers the area.
- **Fix:** download your region once under **Settings → Offline regions**, or from the CLI:
  ```bash
  terracorsa regions list --parent spain
  terracorsa regions download <region-id>
  ```
  Once a region is downloaded locally, builds no longer need Overpass.

### Elevation service is down or returns no data
- If a national provider (e.g., IGN Spain) fails, TerraCorsa automatically falls back to global terrain tiles (AWS Terrain Tiles, ~30 m spacing) and logs a warning.
- If **no** elevation source can be reached (offline with an empty cache), `build` stops rather than silently producing a flat track.
- **Fix:**
  - Check your internet connection and retry with `--online` (or click *Retry* in the app prompt).
  - If you intentionally want flat terrain for geometry testing, choose flat generation in the app prompt or pass `--allow-flat` in the CLI (recorded in `README_TRACK.txt`).

### Aerial imagery (PNOA) is missing or incomplete
- If orthophoto tiles fail, the track still builds using generic terrain colouring where tiles are missing, and shows a warning with the failed tile count.
- **Fix:** in the app's 3D preview banner, click **Retry** to re-fetch only the missing tiles without rebuilding the entire scene.

### Spanish Catastro is slow or unresponsive
- Spain's Catastro WFS service can be slow during peak hours. If a tile fails, TerraCorsa continues using OpenStreetMap buildings.
- **Fix:** to skip Catastro requests during quick tests, turn off **Complete buildings with Catastro** in **Settings → Quality** or pass `--no-catastro-buildings` to `terracorsa build`.

### CC0 photographic texture download fails (ambientCG / Poly Haven)
- Failed textures do not block track builds: TerraCorsa falls back to its built-in procedural textures for those surfaces.
- **Fix:** run `terracorsa textures download` again (or click **Retry** under **Settings → Cache & data**); already-cached textures are skipped.

---

## 2. Working offline

- **What works offline:**
  - `terracorsa demo` (synthetic test track).
  - Any area covered by a previously downloaded Geofabrik region (`regions download`) whose elevation, ortho, and Catastro tiles are already in your local cache from an earlier run.
- **What requires internet at least once:**
  - Querying a new area on Overpass or downloading a Geofabrik region.
  - Fetching elevation/orthophoto tiles for an unvisited bounding box.
  - Downloading CC0 photographic textures (`terracorsa textures download`) and the CCRIGE road-sign typeface (fetched once into cache on your first track export; if offline on that first run, the error message prints the exact cache path where you can place `CCRIGE.otf` and its `LICENSE` manually).
  - Opening the `terracorsa-app` window (Leaflet and Three.js are loaded from a CDN).
- **Custom cache location:** change it in **Settings → Cache & data → Cache folder**, or set the `TERRACORSA_CACHE_DIR` environment variable.

---

## 3. Low RAM, crashes, or slow builds

1. **Switch to Quiet mode:** the track is the same; it uses 1 or 2 threads and less memory and leaves the PC usable, though it takes longer. On the command line, `--profile quiet`. With less than 1 GB of memory or disk free, TerraCorsa does not start and says so.
2. **Lower the horizon radius:** in **Settings → Quality**, pick `3 km` or `1 km` under **Horizon radius** (the default is 12 km), and keep **Tree density** at `Normal` or `Low`.
3. **Avoid running two builds at once:** each active build uses significant RAM and CPU.
4. **Keep the bounding box reasonable:** in Spain, boxes exceeding 24 IGN MDT05 tiles (~25 × 22 km) are rejected with an error before exhausting system memory. Tighten the box around your actual stage.

---

## 4. Track does not appear in Assetto Corsa or Content Manager

1. **Check the folder layout:** `...\assettocorsa\content\tracks\<track_slug>\` must contain `models.ini`, `.kn5` files, `data\`, and `ui\` directly inside it. Avoid accidental nested folders like `my_stage\my_stage\models.ini`.
2. **Use a clean folder slug:** lowercase ASCII letters, digits, and underscores (`my_stage`), with no spaces or special characters (`--name` normalizes this automatically).
3. **Assetto Corsa not found:** if the game is not in a usual Steam folder, type your `assettocorsa/content/tracks` path in the bottom bar before pressing **Install in AC**.
4. **Did you pass another `--sim` target?** The only one that writes a track is `ac`, the default.
5. **Track loads, but rain or night lighting is missing:** make sure **Custom Shaders Patch (CSP)** is enabled in Content Manager so `extension/ext_config.ini` is loaded.

---

## 5. Other common errors

- **`curl` not found:** `crates/core-geo` invokes the system `curl` binary for downloads. Install `curl` and ensure it is on your `PATH` (included by default on Windows 10/11 and most Linux distributions).
- **Share code (`terracorsa:v1/…`) rejected:** verify the full string starts with `terracorsa:v1/`, with at least 2 points for a stage (`tramo`) or 3 for a circuit (`circuito`), and in the CLI do not combine `--code` with `--waypoints` or `--gpx`.
- **GPX import error (`--gpx`):** the file must include at least two `<trkpt>` or `<rtept>` points.

---

*Back to [README](../README.en.md) · See [How TerraCorsa works](how-it-works.md)*
