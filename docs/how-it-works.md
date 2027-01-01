[Español](como-funciona.md) · **English**

# How TerraCorsa works

This guide explains what happens from the moment you pick two points on the map until you drive the stage in Assetto Corsa, without assuming technical background.

---

## 1. What data it uses

TerraCorsa combines four kinds of open public data downloaded straight from the source to your computer:

1. **Road network and surroundings (OpenStreetMap):** street and highway geometry, widths, surface type (asphalt, dirt, gravel), junctions, bridges, tunnels, buildings, forests, waterways, signs, and street lights. Data comes either from bounding-box queries to the **Overpass API** (a web query service for OpenStreetMap) or from pre-downloaded regional extracts via **Geofabrik** for offline use.
2. **Terrain elevation (Digital Elevation Model / DEM):** a height grid above sea level that shapes climbs, descents, and hillsides. In Spain it uses **MDT05** from the National Geographic Institute (IGN) at 5 m spacing; in other configured countries it uses national services (France, Switzerland, Netherlands), and elsewhere it falls back to global terrain tiles (~30 m grid spacing).
3. **Aerial imagery (orthophoto):** an aerial photograph geometrically corrected to match map coordinates. In Spain it comes from **PNOA** (IGN) and is draped onto the ground around the route so real fields, verges, rock faces, and roofs match what you see while driving.
4. **Official cadastral buildings (Spain):** on rural roads, OpenStreetMap often misses individual houses or building heights. TerraCorsa queries Spain's **Catastro** public service to add missing footprints, extrude accurate heights from storey counts, and place stone/parcel walls along fields next to the stage.

On top of that, if you download the optional **CC0 photographic textures** (from **ambientCG** and **Poly Haven**), asphalt, gravel, facades, roofs, and trees use real-world photographs instead of built-in procedural textures.

Outside the regions an orthophoto covers, the ground is **painted** tile by tile from the land cover OpenStreetMap brings (wood, meadow, crop, rock, built-up ground) and from the slope of the relief grid, at the resolution the photograph would have had beside the route (about 15 cm per texel in the 60 m nearest the road). It is not a photograph, so nothing that has to be measured off one — the tone of the tarmac, the markings, the tree crowns — is read from that ground, but it no longer repeats a single grass texture over a whole tile.

---

## 2. How data becomes a playable track

### Step 1: Route selection and snapping
When you click points on the map (or use the *Stage finder*, a shared track code, or a GPX file in the CLI), TerraCorsa snaps each point to the nearest drivable road and builds a **road graph** (a mathematical map of nodes and road links) to compute the route for your chosen mode (**Rally A→B**, **Circuit**, or **Free Roam**).

### Step 2: Vertical profile and road heights
Elevation grids have finite spacing (e.g., 5 m) and raw samples can jump awkwardly where roads cross gullies or pass under bridges. TerraCorsa solves a global vertical system over the road graph to smooth longitudinal grades, pin junctions firmly to the ground, and preserve bridge clearance and tunnel profiles. Rural curves also receive **banking** (super-elevation) into the turn.

### Step 3: The unified ground surface (*surface core*)
Instead of laying separate road ribbons floating over a separate terrain grid — which tends to cause cracks, flickering, or bumps at the tarmac edge — TerraCorsa builds a **single unified surface**:

1. It builds a non-overlapping 2D plan separating **carriageway**, **shoulder**, **sidewalk**, **verge/embankment**, and **terrain**.
2. It **triangulates** each tile as one continuous mesh with those road and junction edges locked in place.
3. Every vertex receives its exact height from the surface it belongs to.

The result is a seamless transition between asphalt, shoulder, and roadside terrain.

<!-- CAPTURA: Top-down or 3D view illustrating the continuous unified mesh across carriageway, shoulder, junction, and terrain -->

### Step 4: Buildings, trees, markings, and signs
Once the ground is built, TerraCorsa populates the world around it:
- **Buildings and walls:** merges OpenStreetMap footprints with Spanish Catastro buildings (avoiding duplicates) and extrudes facades and roofs matching each building's use (residential, agricultural/industrial, public).
- **Trees and vegetation:** combines mapped woodland areas with aerial photo masks to place trees along roadsides and hills while keeping the carriageway and traffic islands clear.
- **Road markings, furniture, and signs:** draws solid/dashed lines, crosswalks, and hatched zones; places guardrails, retaining walls, and street lamps; and generates roadside signs (in Spain using the official *Carretera Convencional* / CCRIGE typeface, downloaded once into your local cache).

### Step 5: Packaging for Assetto Corsa
Finally, TerraCorsa writes a complete, ready-to-drive Assetto Corsa track folder:
- **3D scenes (`.kn5`):** Assetto Corsa's native binary scene format. The track is the same in all three load modes, but it is split into files differently: a single one (**Full power**), three layers (**Balanced**: terrain, roads, buildings), or per-tile chunks (**Quiet**: `tile_rX_cY.kn5` referenced by `models.ini`).
- **Surface physics (`data/surfaces.ini`):** sets grip, damping, and vibration for every surface type (`ROAD`, `DIRT`, `GRAVEL`, `GRASS`, `PAVEMENT`, `KERB`, etc.) matched by mesh name prefix.
- **AI line (`ai/fast_lane.ai`), cameras, and metadata:** computes the AI racing line, places TV cameras, renders track maps, generates pacenotes (`data/pacenotes.json`), `ui/ui_track.json`, and `extension/ext_config.ini` for Custom Shaders Patch (RainFX, night street lamps and lit windows, and wind).

---

## 3. Why there are no accounts or cloud servers

TerraCorsa is built to run locally on your machine with no central backend in the middle:

- **Privacy and independence:** your routes, searches, and generated tracks never pass through a third-party cloud service or require sign-up.
- **Persistent local cache:** every downloaded elevation tile, aerial photo tile, Catastro tile, or OpenStreetMap region stays on your disk. Rebuilding or tweaking a nearby stage reuses cached data without hitting external services again.
- **Plain-text track codes:** sharing a track (`terracorsa:v1/tramo/…`) puts the mode, coordinates, and route options into one short line of text. Anyone who pastes that code rebuilds the exact same stage locally on their PC.

---

*Looking for crate-level technical details? See [ARCHITECTURE.md](ARCHITECTURE.md). Running into issues? Check the [Troubleshooting guide](troubleshooting.md).*
