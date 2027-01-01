# Contribuir a TerraCorsa / Contributing to TerraCorsa

[Español](#español) · [English](#english)

---

<a id="español"></a>
## Español

Gracias por querer mejorar TerraCorsa. Antes de abrir un Pull Request, revisa cómo compilar, las reglas del repositorio y la guía para añadir fuentes geográficas de tu país. Para entender la estructura interna por crates, consulta [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

### Cómo compilar y probar

**Requisitos de desarrollo:**
- Rust (edición 2021, `cargo`)
- `curl` en el sistema
- En Linux, librerías de desarrollo de GTK y WebKitGTK para compilar `terracorsa-app` (`gtk`, `webkit2gtk`)
- [`bun`](https://bun.sh/) únicamente si modificas la interfaz TypeScript en `crates/app/src-ui/`

**Órdenes principales:**

```bash
# Compilar todo el workspace
cargo build --workspace

# Ejecutar todas las pruebas (todas son sin conexión)
cargo test --workspace

# Comprobar lints sin avisos
cargo clippy --workspace --all-targets -- -D warnings
```

**Si editas la interfaz web (`crates/app/src-ui/`):**

```bash
cd crates/app
bun install          # solo la primera vez si falta node_modules
bun run typecheck    # tsc --noEmit
bun test src-ui
bun build src-ui/main.ts --outfile ui/app.js --target browser --format iife
```

El fichero generado `crates/app/ui/app.js` queda incrustado en el binario de `terracorsa-app` y debe incluirse en el commit junto a los cambios de `.ts`.

### Reglas del repositorio

1. **Cabecera SPDX obligatoria:** todo fichero fuente nuevo (`.rs`, `.ts`) empieza por:
   ```text
   // SPDX-License-Identifier: AGPL-3.0-or-later
   ```
2. **Interfaz bilingüe (ES / EN):** todo texto nuevo visible en la interfaz de usuario debe registrarse en español e inglés en [`crates/app/src-ui/i18n.ts`](crates/app/src-ui/i18n.ts).
3. **Cero emojis en los activos de la UI:** `crates/app/ui/index.html`, `ui/style.css` y `ui/app.js` no pueden contener emojis (hay un test automático que bloquea los rangos `U+2600–U+27BF` y `U+1F300–U+1FAFF`).
4. **Cero `<select>` nativos en la UI:** usa siempre los desplegables personalizados (`fd-dropdown`), comprobado también por test automático.
5. **Pruebas siempre sin conexión:** los tests automáticos (`cargo test`, `bun test`) nunca hacen peticiones reales a internet; usa respuestas simuladas o datos sintéticos.
6. **Cero datos de terceros en el repo:** nunca subas texturas, tipografías, modelos 3D ni descargas de proveedores al repositorio; todo se descarga desde su fuente oficial a la caché local del usuario en tiempo de ejecución.
7. **Texto público limpio:** no añadas datos personales ni nombres de ubicaciones privadas de prueba, ni compares ni menciones otros proyectos o generadores de pistas en la documentación pública.

### Añadir las fuentes de tu país

Cada país tiene sus propias fuentes oficiales de altitud, foto aérea, edificios o carreteras. TerraCorsa separa los **manifiestos declarativos** (para servicios estándar de elevación y ortofoto) de los **conectores específicos** (cuando hace falta interpretar esquemas propios, como un catastro nacional).

**Regla de diseño:** lo físico y legal (huellas y alturas de edificios, velocidades, carriles o firme oficial) debe venir siempre de fuentes fiables como OpenStreetMap o registros oficiales; la ortofoto sirve para el aspecto visual.

#### 1. Añadir elevación y ortofoto por TOML (sin escribir Rust)

TerraCorsa carga sus proveedores regionales desde ficheros TOML en [`providers/`](providers/), de modo que en el caso estándar puedes añadir tu país sin tocar Rust:

1. Copia [`providers/_template.toml`](providers/_template.toml) a `providers/<iso>/<proveedor>.toml` (por ejemplo `providers/pt/dgt.toml`).
2. Elige un `id` único en minúsculas (inmutable: forma parte de las claves de caché y del `ATTRIBUTION.txt` de cada pista).
3. Define `[coverage]` (`country`, `bbox`, `polygon` o `global`) y añade un bloque `[[capability]]` por cada tipo de dato:
   - `kind`: `ortho` | `elevation` | `lidar` | `landcover` | `roads` | `rail` | `pois` | `signs`
   - `protocol`: `wms` | `wmts` | `wcs` | `wfs` | `xyz` | `stac` | `download` | `ogcapi`
   - Límites del servicio: `max_size`, `requests_per_second`, `concurrency`, `max_attempts`
   - Metadatos obligatorios: `attribution`, `[capability.licence]`, `checked` (`YYYY-MM-DD`) y `notes` si hay restricciones o particularidades.
4. **Los `GetCapabilities` mandan sobre las páginas web:** verifica el nombre exacto de capa/cobertura, CRS, formatos, `MaxWidth`/`MaxHeight` y condiciones de acceso en el XML/JSON real del servicio. No añadas fuentes sin licencia explícita de reutilización (ni servicios comerciales cerrados ni teselas de `tile.openstreetmap.org`).
5. Valida todos los ficheros sin conexión:
   ```bash
   cargo test -p terracorsa-core-geo --test providers_tests
   ```
6. Opcionalmente prueba una caja pequeña con la CLI (`terracorsa build --online`) y anota la fecha en `checked`.

#### 2. Ejemplo avanzado: enriquecer edificios y carreteras como en España (Catastro e IGN)

Cuando un país publica además un servicio oficial de **catastro de edificios** o una **red oficial de carreteras**, puedes combinar el manifiesto TOML (como [`providers/es/ign.toml`](providers/es/ign.toml)) con un cliente específico en `crates/core-geo/src/providers/`:

- **Catastro (edificios que faltan en OSM y altura por plantas):** en [`crates/core-geo/src/providers/spain.rs`](crates/core-geo/src/providers/spain.rs), `CatastroWfsClient` consulta los endpoints WFS INSPIRE de la Dirección General del Catastro (`bu-ext2d:Building`, `bu-ext2d:BuildingPart` y `cp:CadastralParcel`). Después, la tubería en `crates/pipeline/src/engine.rs` cruza esas huellas con OpenStreetMap: completa las plantas donde OSM las dejó vacías, añade las casas que no estaban mapeadas en OSM y levanta tapias de parcelas agrícolas en el pasillo de la ruta, guardando cada tesela en la caché local.
- **Red oficial de carreteras:** [`crates/core-geo/src/providers/ign_roadlink.rs`](crates/core-geo/src/providers/ign_roadlink.rs) lee la capa INSPIRE `tn-ro:RoadLink` para completar carriles, anchuras y firme cuando OpenStreetMap no los especifica (activable con `--official-roads`).

Si tu país ofrece servicios INSPIRE WFS o APIs abiertas equivalentes con licencia compatible, puedes seguir exactamente ese mismo patrón, respetando siempre los límites de tasa (`HostScheduler`), caché local y atribución automática en `ATTRIBUTION.txt`.

#### Lista de comprobación de licencia

- [ ] ¿La licencia permite **usar** los datos para generar un modelo 3D?
- [ ] ¿Permite **redistribuir** la pista generada (textura + malla)? Si no, marca `redistributable = false`.
- [ ] ¿Permite **uso comercial**? Si no, marca `commercial = false`.
- [ ] ¿Exige **atribución**? ¿Están completos `attribution`, `licence.id` y `licence.url`?
- [ ] ¿Es **share-alike** (ODbL, CC BY-SA)? Si es así, marca `share_alike = true`.
- [ ] ¿Hay **derechos de terceros** dentro del producto (imágenes puntuales, *samples* no empaquetables)? Documéntalo en `notes`.
- [ ] ¿Hay **límites de tamaño o tasa** (`max_size`, `requests_per_second`, `concurrency`)? ¿Coinciden con las capacidades del servicio?
- [ ] ¿La ficha tiene fecha de comprobación (`checked = "YYYY-MM-DD"`) y la URL responde hoy?

---

<a id="english"></a>
## English

Thank you for contributing to TerraCorsa. Before opening a Pull Request, please review how to build and test, the repository rules, and how to add geospatial data sources for your country. For crate-by-crate technical details, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

### Build and test

**Development requirements:**
- Rust (2021 edition, `cargo`)
- `curl` on `PATH`
- On Linux, GTK and WebKitGTK development libraries for `terracorsa-app` (`gtk`, `webkit2gtk`)
- [`bun`](https://bun.sh/) only if you modify the TypeScript UI in `crates/app/src-ui/`

**Core commands:**

```bash
# Build the whole workspace
cargo build --workspace

# Run all tests (every automated test runs offline)
cargo test --workspace

# Run clippy with warnings treated as errors
cargo clippy --workspace --all-targets -- -D warnings
```

**If you modify the web UI (`crates/app/src-ui/`):**

```bash
cd crates/app
bun install          # first time only if node_modules is missing
bun run typecheck    # tsc --noEmit
bun test src-ui
bun build src-ui/main.ts --outfile ui/app.js --target browser --format iife
```

The generated `crates/app/ui/app.js` bundle is embedded into the `terracorsa-app` binary and must be committed alongside your `.ts` changes.

### Repository rules

1. **Mandatory SPDX header:** every new source file (`.rs`, `.ts`) must start with:
   ```text
   // SPDX-License-Identifier: AGPL-3.0-or-later
   ```
2. **Bilingual UI (ES / EN):** every new user-facing UI string must be added in both Spanish and English in [`crates/app/src-ui/i18n.ts`](crates/app/src-ui/i18n.ts).
3. **No emojis in UI assets:** `crates/app/ui/index.html`, `ui/style.css`, and `ui/app.js` must not contain emojis (an automated test checks `U+2600–U+27BF` and `U+1F300–U+1FAFF`).
4. **No native `<select>` elements in the UI:** always use the custom `fd-dropdown` widgets (also enforced by automated tests).
5. **Offline automated tests:** `cargo test` and `bun test` must never access the internet; use mocks or synthetic fixtures.
6. **No third-party data in the repo:** never commit third-party textures, fonts, 3D models, or downloaded geospatial datasets; everything is fetched from its official source into the user's local cache at runtime.
7. **Clean public text:** never include private test locations or personal details, and never name or compare against other track generators in public documentation.

### Adding data sources for your country

Each country publishes its own official elevation, aerial imagery, cadastral, and road datasets. TerraCorsa separates **declarative manifests** (for standard elevation/ortho services) from **custom connectors** (when a national dataset uses specialized schemas, such as a cadastre).

**Design rule:** physical and legal attributes (building footprints and heights, speed limits, lanes, official surface types) should always come from reliable sources like OpenStreetMap or official national registries; aerial imagery is for visual appearance.

#### 1. Add elevation and orthophotos via TOML (no Rust required)

TerraCorsa loads geospatial providers from declarative TOML files under [`providers/`](providers/), so in the standard case you can add your country without writing Rust:

1. Copy [`providers/_template.toml`](providers/_template.toml) to `providers/<iso>/<provider>.toml` (for example `providers/pt/dgt.toml`).
2. Pick a unique, immutable lowercase `id` (it becomes part of disk-cache keys and each exported track's `ATTRIBUTION.txt`).
3. Fill in `[coverage]` (`country`, `bbox`, `polygon`, or `global`) and one `[[capability]]` block per data type:
   - `kind`: `ortho` | `elevation` | `lidar` | `landcover` | `roads` | `rail` | `pois` | `signs`
   - `protocol`: `wms` | `wmts` | `wcs` | `wfs` | `xyz` | `stac` | `download` | `ogcapi`
   - Rate and size limits: `max_size`, `requests_per_second`, `concurrency`, `max_attempts`
   - Required metadata: `attribution`, `[capability.licence]`, `checked` (`YYYY-MM-DD`), and `notes` for caveats.
4. **`GetCapabilities` is the source of truth:** verify exact layer/coverage identifiers, supported CRS, formats, `MaxWidth`/`MaxHeight`, and access constraints directly from the live service metadata. Clear, verified open licences only — never add restricted commercial services or `tile.openstreetmap.org` raster tiles.
5. Run offline schema and coverage validation:
   ```bash
   cargo test -p terracorsa-core-geo --test providers_tests
   ```
6. Optionally test a small bounding box manually with the CLI (`terracorsa build --online`) and record today's date in `checked`.

#### 2. Advanced example: enriching buildings and roads like Spain (Catastro & IGN)

When a country also publishes an official **building cadastre** or **road network**, you can pair a declarative TOML manifest (such as [`providers/es/ign.toml`](providers/es/ign.toml)) with a dedicated client in `crates/core-geo/src/providers/`:

- **Catastro (missing OSM buildings and storey heights):** in [`crates/core-geo/src/providers/spain.rs`](crates/core-geo/src/providers/spain.rs), `CatastroWfsClient` queries Spain's INSPIRE WFS endpoints (`bu-ext2d:Building`, `bu-ext2d:BuildingPart`, and `cp:CadastralParcel`). The pipeline in `crates/pipeline/src/engine.rs` merges those records with OpenStreetMap: filling in missing storey counts, adding unmapped rural houses, and generating agricultural parcel walls along the stage corridor, while caching tiles locally.
- **Official road network:** [`crates/core-geo/src/providers/ign_roadlink.rs`](crates/core-geo/src/providers/ign_roadlink.rs) reads the INSPIRE `tn-ro:RoadLink` layer to fill in lane counts, widths, and surface types missing from OpenStreetMap (enabled via `--official-roads`).

If your country offers equivalent INSPIRE WFS services or open APIs with a compatible licence, you can follow the same pattern using `HostScheduler` rate limits, disk caching, and automatic `ATTRIBUTION.txt` notices.

#### Licence checklist

- [ ] Does the licence allow **using** the data to derive a 3D terrain/track model?
- [ ] Does it allow **redistributing** the generated track (texture + mesh)? If not, set `redistributable = false`.
- [ ] Does it allow **commercial use**? If not, set `commercial = false`.
- [ ] Does it require **attribution**? Are `attribution`, `licence.id`, and `licence.url` accurate?
- [ ] Is it **share-alike** (ODbL, CC BY-SA)? If so, set `share_alike = true`.
- [ ] Are there **third-party exclusions** inside the dataset (e.g. embedded commercial imagery or non-redistributable samples)? Document them in `notes`.
- [ ] Are **size and rate limits** (`max_size`, `requests_per_second`, `concurrency`) set from the service capabilities?
- [ ] Does `checked` carry today's `YYYY-MM-DD` date after verifying the live endpoint?
