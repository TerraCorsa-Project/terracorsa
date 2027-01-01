// SPDX-License-Identifier: AGPL-3.0-or-later

// Texts of the main window: title bar, toolbar, map tools, inspector, action dock, activity log
// and context menus. Every entry is `[Spanish, English]`, so a key cannot exist in one language
// only. `i18n.ts` merges them with the rest of the dictionary.

export const APP_TEXTS = {
  "app.title": [
    "TerraCorsa — Generador de Circuitos y Tramos",
    "TerraCorsa — Circuit and Stage Generator",
  ],
  "app.tagline": ["GENERADOR DE CIRCUITOS Y TRAMOS", "CIRCUIT AND STAGE GENERATOR"],
  "common.close": ["Cerrar", "Close"],
  "common.cancel": ["Cancelar", "Cancel"],
  "common.retry": ["Reintentar", "Retry"],
  "common.download": ["Descargar", "Download"],

  "win.group.cupertino": [
    "Controles de ventana estilo Cupertino",
    "Cupertino-style window controls",
  ],
  "win.group.flow": ["Controles de ventana estilo Flow", "Flow-style window controls"],
  "win.minimize": ["Minimizar", "Minimize"],
  "win.maximize": ["Maximizar", "Maximize"],
  "win.restore": ["Restaurar", "Restore"],
  "win.controls": ["Controles de ventana", "Window controls"],

  "bar.label": ["Barra de herramientas", "Toolbar"],
  "bar.undoPoint": ["Deshacer último punto", "Undo last point"],
  "bar.search.placeholder": [
    "Buscar pueblo, puerto, carretera o coordenadas (ej. Navacerrada o 40.768,-4.022,40.798,-3.992)...",
    "Search a town, mountain pass, road or coordinates (e.g. Navacerrada or 40.768,-4.022,40.798,-3.992)...",
  ],
  "bar.search.clear": ["Limpiar búsqueda", "Clear search"],
  "bar.search.submit": ["Buscar", "Search"],
  "bar.map": ["Mapa 2D (OSM / PNOA)", "2D map (OSM / PNOA)"],
  "bar.map.aria": ["Mapa 2D", "2D map"],
  "bar.3d": ["Vista 3D ('Así se verá en el juego')", "3D view ('How it will look in the game')"],
  "bar.3d.aria": ["Vista 3D", "3D view"],
  "bar.settings": [
    "Ajustes (regiones sin conexión, actualizaciones y caché)",
    "Settings (offline regions, updates and cache)",
  ],
  "bar.settings.aria": ["Ajustes", "Settings"],

  "preset.morcuera.sub": [
    "Puerto de montaña en la sierra de Madrid",
    "Mountain pass in the Madrid sierra",
  ],
  "preset.navacerrada.sub": ["Rally Sierra de Madrid (A-B)", "Madrid sierra rally (A-B)"],
  "preset.teruel": ["Teruel (Centro histórico)", "Teruel (Old town)"],
  "preset.teruel.sub": [
    "Casco histórico, torres mudéjares y ribera",
    "Old town, Mudéjar towers and riverside",
  ],
  "preset.cotos.sub": ["Tramo técnico de montaña", "Technical mountain stage"],
  "preset.atazar": ["Presa de El Atazar (Tramo Montaña)", "El Atazar dam (Mountain stage)"],
  "preset.atazar.sub": ["Puerto revirado junto al embalse", "Twisty pass by the reservoir"],
  "preset.cobena.sub": ["Carretera rural de campiña", "Rural road through farmland"],
  "preset.castellana.sub": ["Circuito urbano cerrado", "Closed street circuit"],
  "preset.guadarrama.sub": ["Free Roam área abierta", "Free Roam open area"],
  "preset.custom": ["Área personalizada", "Custom area"],
  "preset.custom.sub": ["Trazado libre en el mapa", "Free layout on the map"],
  "layer.osm.sub": ["Calles, puertos y trazado vectorial", "Streets, passes and vector layout"],
  "layer.pnoa.sub": ["Ortofoto aérea de alta resolución", "High-resolution aerial photo"],

  "tool.viewport": ["Usar zona visible", "Use visible area"],
  "tool.viewport.title": [
    "Ajustar caja de generación a la vista actual del mapa",
    "Fit the generation box to the current map view",
  ],
  "tool.center": ["Clic centra zona", "Click centres area"],
  "tool.center.title": [
    "Arrastra y haz zoom libremente; un clic simple centra la caja de 2.5 x 2.5 km donde pulses",
    "Drag and zoom freely; a single click centres the 2.5 x 2.5 km box where you press",
  ],
  "tool.box": ["Dibujar caja", "Draw box"],
  "tool.box.title": [
    "Pulsa y arrastra sobre el mapa para dibujar la caja (o mantén Shift + arrastrar)",
    "Press and drag on the map to draw the box (or hold Shift + drag)",
  ],
  "tool.route": ["Trazar ruta (A - B)", "Draw route (A - B)"],
  "tool.route.title": [
    "Haz clic en el mapa para fijar Salida A, puntos intermedios y Meta B (arrastrar mueve el mapa)",
    "Click on the map to set Start A, waypoints and Finish B (dragging moves the map)",
  ],
  "tool.street.title": [
    "Haz clic en cualquier calle para abrir Street View 3D a 1.6m",
    "Click on any street to open the 3D Street View at 1.6 m",
  ],
  "tool.undo": ["Deshacer (Ctrl+Z)", "Undo (Ctrl+Z)"],
  "tool.undo.title": [
    "Deshacer el último cambio en la caja o ruta (Ctrl+Z)",
    "Undo the last change to the box or the route (Ctrl+Z)",
  ],
  "tool.clear": ["Limpiar", "Clear"],
  "tool.clear.title": ["Limpiar puntos del trazado", "Clear the route points"],
  "tool.hint.center": [
    "Arrastra para mover el mapa · Haz clic simple para centrar la caja de 2.5x2.5 km (Ctrl+Z para deshacer)",
    "Drag to move the map · Single click to centre the 2.5x2.5 km box (Ctrl+Z to undo)",
  ],
  "tool.hint.box": [
    "Arrastra sobre el mapa para dibujar a medida el rectángulo a generar",
    "Drag on the map to draw the rectangle to generate",
  ],
  "tool.hint.route": [
    "Haz clic en Salida (A) y luego en Meta (B) — la caja de generación se ajustará sola a tu ruta",
    "Click the Start (A) and then the Finish (B) — the generation box will fit itself to your route",
  ],
  "tool.hint.street": [
    "Haz clic en cualquier calle del mapa 2D para bajar a ella a pie, a 1,7 m del suelo",
    "Click on any street of the 2D map to go down to it on foot, 1.7 m above the ground",
  ],
  "tool.log.center": [
    "Modo Clic centra zona: mueve/haz zoom libremente y haz un clic simple para centrar la caja 2.5x2.5 km.",
    "Click centres area mode: move and zoom freely, and single click to centre the 2.5x2.5 km box.",
  ],
  "tool.log.route": [
    "Modo Trazar ruta (A - B): haz clic en el mapa para fijar salida, pasos y meta.",
    "Draw route mode (A - B): click on the map to set the start, the waypoints and the finish.",
  ],
  "tool.log.box": [
    "Dibuja la caja de zona arrastrando sobre el mapa.",
    "Draw the area box by dragging on the map.",
  ],
  "tool.log.street": [
    "Modo Caer aquí activo: haz clic en cualquier calle del mapa 2D para bajar a ella a pie en 3D.",
    "Drop here mode on: click on any street of the 2D map to go down to it on foot in 3D.",
  ],
  "coverage.checking": ["Comprobando datos sin conexión…", "Checking offline data…"],

  "view.hud.empty": ["VISTA AÉREA · Sin malla cargada", "AERIAL VIEW · No mesh loaded"],
  "view.stats.empty": [
    "Genera una vista previa 3D para explorar las calles, edificios y desnivel de tu pueblo.",
    "Generate a 3D preview to explore the streets, buildings and relief of your town.",
  ],
  "view.stats": [
    "Mallas .kn5: {meshes} · {tris}k triángulos · Materiales: {materials} · Árboles: {trees} · Altitud: {altitude}",
    ".kn5 meshes: {meshes} · {tris}k triangles · Materials: {materials} · Trees: {trees} · Altitude: {altitude}",
  ],
  "view.log.needsPreview.spawn": [
    "Genera primero una Vista Previa 3D para poder fijar Salida / Boxes.",
    "Generate a 3D preview first to set the Start / Pits.",
  ],
  "view.log.needsPreview.gsv": [
    "Genera una vista previa 3D primero para abrir Google Street View Real 360.",
    "Generate a 3D preview first to open the real Google Street View 360.",
  ],
  "view.log.needsPreview.map": [
    "Genera primero la Vista Previa 3D antes de usar Street View en el mapa.",
    "Generate the 3D preview before using Street View on the map.",
  ],
  "view.log.gsv": [
    "Abriendo Google Street View Real 360: {url}",
    "Opening the real Google Street View 360: {url}",
  ],
  "view.log.expired": [
    "La escena de la vista previa caducó ({status}); vuelve a generarla.",
    "The preview scene has expired ({status}); generate it again.",
  ],
  "view.log.sceneFailed": [
    "No se pudo descargar la escena de la vista previa: {message}",
    "The preview scene could not be downloaded: {message}",
  ],
  "view.log.textures": [
    "Texturas de la vista previa: {count} · {mb} MB en GPU con mipmaps · la mayor {name} de {width}x{height}",
    "Preview textures: {count} · {mb} MB on the GPU with mipmaps · largest {name} at {width}x{height}",
  ],
  "view.log.buffer": [
    "Búfer de la escena: {mb} MB en {ms} ms.",
    "Scene buffer: {mb} MB in {ms} ms.",
  ],
  "view.log.scene": [
    "Escena del .kn5: {meshes} mallas en {calls} llamadas de dibujo (por material, .kn5 y sector de {sector} m), {tris}k triángulos, {materials} materiales, {mb} MB servidos.",
    ".kn5 scene: {meshes} meshes in {calls} draw calls (by material, .kn5 and {sector} m sector), {tris}k triangles, {materials} materials, {mb} MB served.",
  ],
  "view.log.mount": [
    "Montaje en el visor: {ms} ms desde que llegó el búfer.",
    "Viewer set-up: {ms} ms since the buffer arrived.",
  ],
  "view.log.onFoot": [
    "A pie en ({lat}, {lon}) -> local ({x}m, {z}m)",
    "On foot at ({lat}, {lon}) -> local ({x}m, {z}m)",
  ],
  "view.spawn.status": [
    "Salida y Boxes fijados en ({x}m, {z}m)",
    "Start and Pits set at ({x}m, {z}m)",
  ],
  "view.spawn.log": [
    "Salida y Boxes (AC_START_0 / AC_PIT_0) fijados en ({x}m, {z}m) para exportar a Assetto Corsa",
    "Start and Pits (AC_START_0 / AC_PIT_0) set at ({x}m, {z}m) for the export to Assetto Corsa",
  ],
  "view.spawn.road": ['Salida en "{road}".', 'Start on "{road}".'],

  "pop.telemetry": ["Telemetría", "Telemetry"],
  "pop.controls": ["Controles", "Controls"],
  "pop.collapse": ["Minimizar tarjeta", "Collapse card"],
  "pop.expand": ["Desplegar tarjeta", "Expand card"],
  "pop.area": ["Área", "Area"],
  "pop.ram": ["RAM pico", "Peak RAM"],
  "pop.size": ["Tamaño .kn5", ".kn5 size"],
  "pop.time": ["Tiempo est.", "Est. time"],
  "pop.counts": [
    "Calles est.: {streets} · Edificios est.: {buildings}",
    "Est. streets: {streets} · Est. buildings: {buildings}",
  ],
  "pop.counts.empty": [
    "Calles est.: — · Edificios est.: —",
    "Est. streets: — · Est. buildings: —",
  ],
  "pop.waypoints.empty": [
    "Haz clic en el mapa para añadir puntos o usa Auto-trazar.",
    "Click on the map to add points or use Auto-trace.",
  ],
  "pop.road": ["Trazado", "Route"],
  "pop.scene": ["Escena 3D", "3D scene"],
  "pop.relief": ["Desnivel", "Elevation"],
  "pop.load": ["Carga real", "Actual time"],
  "pop.live.ready": [
    "Vista aérea lista · Mallas optimizadas por corredor",
    "Aerial view ready · Meshes optimised by corridor",
  ],
  "pop.live.empty": [
    "Pulsa Vista previa 3D para generar la escena del corredor.",
    "Press 3D preview to generate the scene of the corridor.",
  ],
  "pop.meshes": ["{meshes} mallas · {tris}k tri", "{meshes} meshes · {tris}k tri"],
  "pop.meshes.none": ["Sin malla", "No mesh"],
  "pop.time.ready": ["Preview listo", "Preview ready"],
  "pop.autoroute": ["Auto-trazar ruta", "Auto-trace route"],
  "pop.preview": ["Previsualizar 3D", "Preview in 3D"],
  "pop.cheat2d": [
    "Clic izq: punto A/B · Arrastrar der: mover · Ctrl+Z: deshacer",
    "Left click: A/B point · Right drag: move · Ctrl+Z: undo",
  ],
  "pop.recalc": ["Recalcular", "Recalculate"],
  "pop.backToMap": ["Volver al Mapa", "Back to the map"],

  "toast.engine.ready": ["Motor Rust listo", "Rust engine ready"],
  "toast.engine.error": ["Error conexión IPC", "IPC connection error"],
  "toast.noExport": ["Sin exportación aún", "Nothing exported yet"],
  "toast.exported": ["Exportado: {path}", "Exported: {path}"],
  "toast.hide": ["Ocultar aviso", "Hide notice"],
  "toast.show": ["Mostrar estado", "Show status"],

  "side.track": ["Configuración de pista", "Track settings"],
  "side.name.placeholder": ["ej. tramo_de_montana", "e.g. mountain_stage"],
  "side.spawn": ["Fijar Salida / Boxes aquí", "Set Start / Pits here"],
  "side.spawn.title": [
    "Fijar AC_START_0, AC_PIT_0 y HOTLAP_START en la posición y rumbo actuales de la cámara 3D",
    "Set AC_START_0, AC_PIT_0 and HOTLAP_START at the current position and heading of the 3D camera",
  ],
  "side.aids.on": ["Ayudas: Visibles", "Aids: Visible"],
  "side.aids.off": ["Ayudas: Ocultas", "Aids: Hidden"],
  "side.aids.title": [
    "Mostrar u ocultar la capa de ayuda (trazado de la IA, calles conducibles y balizas); no forma parte del .kn5 y arranca apagada para no tapar las calles",
    "Show or hide the aid layer (AI line, drivable streets and beacons); it is not part of the .kn5 and starts off so it does not cover the streets",
  ],
  "side.roads.on": ["Calles Conducibles: Visibles", "Drivable streets: Visible"],
  "side.roads.off": ["Calles Conducibles: Ocultas", "Drivable streets: Hidden"],
  "side.roads.title": [
    "Mostrar u ocultar el resaltado azul de calles conducibles en Vista Aérea",
    "Show or hide the blue highlight of drivable streets in the aerial view",
  ],
  "side.tod": ["Hora del día / Iluminación AC", "Time of day / AC lighting"],
  "side.tod.day": ["Día", "Day"],
  "side.tod.sunset": ["Atardecer", "Sunset"],
  "side.tod.night": ["Noche", "Night"],
  "side.gsv.title": [
    "Abrir esta ubicación y rumbo en Google Street View Real 360",
    "Open this place and heading in the real Google Street View 360",
  ],
  "side.mode": ["Modo de trazado", "Route mode"],
  "side.mode.kind": ["Tipo de circuito", "Track type"],
  "side.mode.rally.sub": [
    "Tramo punto a punto con crono y pancartas",
    "Point-to-point stage with timing and banners",
  ],
  "side.mode.circuit": ["Circuito cerrado", "Closed circuit"],
  "side.mode.circuit.sub": [
    "Parrilla configurable, boxes y bucle",
    "Configurable grid, pits and a loop",
  ],
  "side.mode.free.sub": ["Mundo abierto con todas las calles", "Open world with every street"],
  "side.style": ["Estilo automático", "Automatic style"],
  "side.style.auto": ["Auto", "Auto"],
  "side.style.road": ["Carretera", "Road"],
  "side.style.urban": ["Urbano", "Urban"],
  "side.style.mixed": ["Mixto", "Mixed"],
  "side.style.trace": ["Auto-trazar", "Auto-trace"],
  "side.style.trace.title": [
    "Generar ruta automática editable dentro de la zona",
    "Generate an automatic, editable route inside the area",
  ],
  "side.style.auto.hint": [
    "Equilibrado para carreteras del área actual.",
    "Balanced for the roads of the current area.",
  ],
  "side.style.road.hint": [
    "Prioriza carretera asfaltada más larga dentro de la caja.",
    "Prefers the longest paved road inside the box.",
  ],
  "side.style.urban.hint": [
    "Busca calles interconectadas para circuito cerrado editable.",
    "Looks for connected streets for an editable closed circuit.",
  ],
  "side.style.mixed.hint": [
    "Combina asfalto, pistas rurales, grava y tierra.",
    "Combines asphalt, rural tracks, gravel and dirt.",
  ],
  "side.grid": ["Parrilla / Boxes (coches)", "Grid / Pits (cars)"],
  "side.grid.hint": [
    "Salidas AC_START y boxes AC_PIT (1-64)",
    "AC_START grid slots and AC_PIT boxes (1-64)",
  ],
  "side.grid.hint.count": [
    "{n} salidas AC_START y {n} boxes AC_PIT",
    "{n} AC_START grid slots and {n} AC_PIT boxes",
  ],
  "side.grid.group": ["Coches en parrilla y boxes", "Cars on the grid and in the pits"],
  "side.grid.count": [
    "Número de coches en parrilla y boxes",
    "Number of cars on the grid and in the pits",
  ],
  "side.grid.dec": ["Reducir parrilla", "Fewer grid slots"],
  "side.grid.inc": ["Aumentar parrilla", "More grid slots"],
  "side.profile": ["Perfil de recursos", "Resource profile"],
  "side.sim": ["Simulador y datos", "Simulator and data"],
  "side.sim.sub": ["Fuentes, motor y ventana", "Sources, engine and window"],
  "side.sim.ac.sub": [
    "Exportador nativo .kn5 v5 + fast_lane.ai",
    "Native .kn5 v5 + fast_lane.ai exporter",
  ],
  "side.sim.rally.sub": [
    "Formato experimental (Próximamente)",
    "Experimental format (Coming soon)",
  ],
  "side.online": ["Datos reales Online (OSM + IGN)", "Real data online (OSM + IGN)"],
  "side.online.sub": ["Calles Overpass + LiDAR MDT05 España", "Overpass streets + LiDAR MDT05 Spain"],
  "side.online.aria": ["Activar datos reales online", "Turn on real online data"],
  "side.live.sub": [
    "Carga dinámica de celdas con script.lua",
    "Dynamic loading of cells with script.lua",
  ],
  "side.live.aria": ["Activar Live Streaming CSP Lua", "Turn on Live Streaming CSP Lua"],

  "live.group": ["Acciones de generación y daemon", "Generation and daemon actions"],
  "live.status.ready": [
    "Daemon HTTP listo (500m x 500m · 3x3 + 12s)",
    "HTTP daemon ready (500m x 500m · 3x3 + 12s)",
  ],
  "live.status.active": [
    "Daemon activo (500m x 500m · 3x3 + 12s)",
    "Daemon active (500m x 500m · 3x3 + 12s)",
  ],
  "live.meta": ["{cells} celdas transmitidas · {url}", "{cells} cells streamed · {url}"],
  "live.meta.last": [
    "{cells} celdas transmitidas · {url} · Última: {last}",
    "{cells} cells streamed · {url} · Last: {last}",
  ],
  "live.tray": [
    "Activar Daemon en Bandeja / 2º Plano",
    "Run the daemon in the tray / background",
  ],
  "live.restore.title": ["Restaurar ventana y vista 3D", "Restore the window and the 3D view"],
  "live.log.start": [
    "Activando Daemon HTTP CSP Lua ({slug}) y minimizando a bandeja...",
    "Starting the CSP Lua HTTP daemon ({slug}) and minimising to the tray...",
  ],
  "live.log.active": ["Daemon activo en {url} -> {path}", "Daemon active at {url} -> {path}"],
  "live.log.error": ["ERROR Daemon: {message}", "Daemon ERROR: {message}"],
  "live.log.failed": [
    "Fallo activando Daemon: {message}",
    "The daemon could not be started: {message}",
  ],

  "dock.preview": ["Vista previa 3D", "3D preview"],
  "dock.preview.sub": ["Malla + Street View", "Mesh + Street View"],
  "dock.preview.title": [
    "Genera malla 3D, spline AI y Street View",
    "Generates the 3D mesh, the AI spline and Street View",
  ],
  "dock.export": ["Exportar .KN5", "Export .KN5"],
  "dock.export.sub": ["Paquete temporal", "Temporary package"],
  "dock.export.title": [
    "Construye archivos .kn5 del tramo actual",
    "Builds the .kn5 files of the current stage",
  ],
  "dock.install": ["Instalar en AC", "Install in AC"],
  "dock.install.sub": [
    "Generar circuito en content/tracks/",
    "Generate the track in content/tracks/",
  ],
  "dock.install.title": [
    "Instala directamente en content/tracks/",
    "Installs straight into content/tracks/",
  ],
  "dock.dir.placeholder": [
    "Carpeta assettocorsa/content/tracks/...",
    "assettocorsa/content/tracks/... folder",
  ],
  "dock.dir.aria": [
    "Carpeta content/tracks de Assetto Corsa",
    "Assetto Corsa content/tracks folder",
  ],

  "log.title": ["Registro de actividad", "Activity log"],
  "log.copy": ["Copiar", "Copy"],
  "log.copy.done": ["Copiado", "Copied"],
  "log.copy.title": ["Copiar todo el registro", "Copy the whole log"],
  "log.welcome": [
    "Listo. Busca un pueblo arriba, elige la zona en el mapa y pulsa Vista previa 3D.",
    "Ready. Search a town above, choose the area on the map and press 3D preview.",
  ],
  "log.preset": ["Preset seleccionado: {name}", "Preset selected: {name}"],
  "log.clipboard": ["portapapeles no disponible", "clipboard not available"],
  "log.noEngine": ["sin conexión con el motor", "no connection with the engine"],
  "log.stageWarning": ["Tramos: {message}", "Stages: {message}"],

  "run.ready": ["Listo para exportar a Assetto Corsa", "Ready to export to Assetto Corsa"],
  "run.action.preview": ["Vista Previa 3D", "3D Preview"],
  "run.action.install": ["Instalación 1-Click AC", "1-Click AC install"],
  "run.action.build": ["Exportación .KN5", ".KN5 export"],
  "run.log.start": [
    "Iniciando {action} ({slug}) modo={mode} perfil={profile} online={online}...",
    "Starting {action} ({slug}) mode={mode} profile={profile} online={online}...",
  ],
  "run.running": ["Ejecutando {action}...", "Running {action}..."],
  "run.phase": ["[Fase {index}/{total}] {message}", "[Phase {index}/{total}] {message}"],
  "run.log.request": [
    "Tiempos de la petición -> servidor y generación {server} s | lectura del manifiesto {manifest} s",
    "Request times -> server and generation {server} s | reading the manifest {manifest} s",
  ],
  "run.log.noElevation": [
    "Sin datos de relieve para esta zona: {message}",
    "No elevation data for this area: {message}",
  ],
  "run.log.error": ["ERROR: {message}", "ERROR: {message}"],
  "run.log.failed": ["Fallo en petición: {message}", "Request failed: {message}"],
  "run.log.exported": [
    "Exportado -> {path} ({files} archivos .kn5)",
    "Exported -> {path} ({files} .kn5 files)",
  ],
  "run.log.preview": [
    "Preview 3D listo: {road} m trazado, {buildings} edificios, {layers} capas de malla.",
    "3D preview ready: {road} m of road, {buildings} buildings, {layers} mesh layers.",
  ],
  "run.log.cached": [" (caché)", " (cache)"],
  "run.log.timings": [
    "Tiempos -> OSM {osm}ms{osmTag} | Elevación {dem}ms{demTag} | Solver PCG {road}ms | Mallas 3D {mesh}ms{kn5} | Total {total}ms",
    "Times -> OSM {osm}ms{osmTag} | Elevation {dem}ms{demTag} | PCG solver {road}ms | 3D meshes {mesh}ms{kn5} | Total {total}ms",
  ],
  "run.log.warning": ["[aviso] {message}", "[warning] {message}"],
  "estimate.failed": [
    "Error calculando estimación: {message}",
    "The estimate could not be calculated: {message}",
  ],

  "map.log.snapped": [
    "Ruta ajustada a carretera{road}: {metres} m.",
    "Route snapped to the road{road}: {metres} m.",
  ],
  "map.log.snappedPoint": [
    "Punto ajustado a carretera: {road}.",
    "Point snapped to the road: {road}.",
  ],
  "map.log.autoroute": [
    "Auto-trazando ruta ({style}) en la zona actual...",
    "Auto-tracing a route ({style}) in the current area...",
  ],
  "map.log.autoroute.done": [
    "Ruta automática generada{road}: {km} km ({points} puntos editables).",
    "Automatic route generated{road}: {km} km ({points} editable points).",
  ],
  "map.log.autoroute.none": [
    "No se pudo auto-trazar un recorrido completo en esta caja; amplía el área o añade puntos manualmente.",
    "No complete route could be traced in this box; enlarge the area or add points by hand.",
  ],
  "map.log.autoroute.failed": [
    "Error conectando con el servidor para auto-trazar.",
    "The server could not be reached to auto-trace the route.",
  ],
  "map.log.presetLeft": [
    "La caja ya no es la del preajuste: se descartan sus puntos de paso.",
    "The box is no longer the preset's: its waypoints are dropped.",
  ],
  "map.log.viewport": [
    "Zona visible del mapa fijada como BBox de generación.",
    "Visible map area set as the generation box.",
  ],
  "map.log.boxDrawn": [
    "Caja de zona dibujada y aplicada al mapa.",
    "Area box drawn and applied to the map.",
  ],
  "map.log.place": ["Ubicación seleccionada: {name}", "Place selected: {name}"],
  "map.search.running": [
    'Buscando "{query}" en OpenStreetMap...',
    'Searching "{query}" in OpenStreetMap...',
  ],
  "map.search.none": ['Sin resultados para "{query}".', 'No results for "{query}".'],
  "map.search.failed": ["Error geocoding: {message}", "Geocoding error: {message}"],
  "map.offline.title": [
    "Mapa 2D offline (Leaflet CDN no disponible)",
    "2D map offline (Leaflet CDN not available)",
  ],
  "map.offline.text": [
    "El motor local TerraCorsa funciona sin internet. Puedes usar el buscador, presets o coordenadas BBox.",
    "The local TerraCorsa engine works without internet. You can use the search box, the presets or box coordinates.",
  ],

  "menu.map": ["Mapa · {lat}, {lon}", "Map · {lat}, {lon}"],
  "menu.start": ["Fijar Salida (Punto A) aquí", "Set the Start (Point A) here"],
  "menu.waypoint": ["Añadir punto intermedio aquí", "Add a waypoint here"],
  "menu.finish": ["Fijar Meta (Punto B) aquí", "Set the Finish (Point B) here"],
  "menu.center": [
    "Centrar caja de zona (2.5x2.5 km) aquí",
    "Centre the area box (2.5x2.5 km) here",
  ],
  "menu.fitAll": ["Ajustar caja a toda la vista actual", "Fit the box to the whole current view"],
  "menu.dropStreet": ["Caer aquí en esta calle", "Drop here on this street"],
  "menu.3d": ["Vista 3D · {camera}", "3D view · {camera}"],
  "menu.3d.street": ["A pie", "On foot"],
  "menu.3d.aerial": ["Aérea", "Aerial"],
  "menu.spawn": ["Fijar salida aquí", "Set the start here"],
  "menu.backAerial": ["Volver a la vista aérea (Esc)", "Back to the aerial view (Esc)"],
  "menu.turn": ["Girar la mirada 180 grados (R)", "Turn the view 180 degrees (R)"],
  "menu.roads.hide": ["Ocultar calles conducibles en azul", "Hide the drivable streets in blue"],
  "menu.roads.show": ["Mostrar calles conducibles en azul", "Show the drivable streets in blue"],
  "menu.backMap": ["Volver al Mapa 2D", "Back to the 2D map"],
  "menu.export": [
    "Exportar circuito a Assetto Corsa (.kn5)",
    "Export the track to Assetto Corsa (.kn5)",
  ],
  "menu.win.cupertino": [
    "Controles de ventana: Cambiar a Cupertino",
    "Window controls: Switch to Cupertino",
  ],
  "menu.win.flow": ["Controles de ventana: Cambiar a Flow", "Window controls: Switch to Flow"],
  "menu.open3d": [
    "Abrir Vista 3D ('Así se verá en el juego')",
    "Open the 3D view ('How it will look in the game')",
  ],
  "menu.fitView": [
    "Ajustar zona a la vista actual del mapa",
    "Fit the area to the current map view",
  ],

  "settings.sections": ["Secciones de ajustes", "Settings sections"],
  "settings.log.loadFailed": [
    "No se pudieron leer los ajustes: {message}",
    "The settings could not be read: {message}",
  ],
  "settings.log.saveFailed": [
    "No se pudieron guardar los ajustes: {message}",
    "The settings could not be saved: {message}",
  ],
  "cache.log.cleared": [
    "Caché vaciada: {part} ({size} liberados).",
    "Cache cleared: {part} ({size} freed).",
  ],
  "cache.log.failed": [
    "No se pudo vaciar la caché de {part}: {message}",
    "The {part} cache could not be cleared: {message}",
  ],

  "regions.index.failed": [
    "No se pudo leer el índice de Geofabrik: {message}",
    "The Geofabrik index could not be read: {message}",
  ],
  "regions.index.count": [
    "{count} regiones en el índice de Geofabrik",
    "{count} regions in the Geofabrik index",
  ],
  "regions.index.offline": [
    "índice no disponible sin conexión",
    "index not available offline",
  ],
  "regions.index.none": [
    "No hay índice de Geofabrik en caché. Con conexión se descarga solo al abrir este panel.",
    "There is no Geofabrik index in the cache. With a connection it downloads itself when this panel opens.",
  ],
  "regions.status.ready": ["lista", "ready"],
  "regions.status.updating": ["actualizando", "updating"],
  "regions.status.downloading": ["descargando", "downloading"],
  "regions.status.error": ["error", "error"],
  "regions.expand": ["Desplegar {name}", "Expand {name}"],
  "regions.check.done": ["Ya está descargada", "Already downloaded"],
  "regions.check.busy": ["Descarga en curso", "Download in progress"],
  "regions.check.download": ["Descargar {name}", "Download {name}"],
  "regions.remove": ["Quitar", "Remove"],
  "regions.remove.title": [
    "Borrar la región {name} de la caché",
    "Delete the region {name} from the cache",
  ],
  "regions.card.date": ["datos del {date}", "data from {date}"],
  "regions.card.extract": ["extracto {size}", "extract {size}"],
  "regions.card.cells": ["{count} celdas · {size}", "{count} cells · {size}"],
  "regions.card.none": ["sin datos", "no data"],
  "regions.rechunk.title": [
    "Trocear de nuevo {name} sin volver a descargarla",
    "Split {name} again without downloading it again",
  ],
  "regions.card.failed": ["La descarga falló", "The download failed"],
  "regions.queue.downloading": ["Descargando {name}", "Downloading {name}"],
  "regions.queue.waiting": ["En cola {name}", "Queued {name}"],
  "regions.queue.list": ["En cola: {names}", "Queued: {names}"],
  "regions.queue.idle": ["Descargando…", "Downloading…"],
  "regions.summary.none": ["ninguna descargada", "none downloaded"],
  "regions.summary": ["{ready}/{installed} lista(s) · {size}", "{ready}/{installed} ready · {size}"],
  "regions.log.downloadFailed": [
    "No se pudo descargar {name}: {message}",
    "{name} could not be downloaded: {message}",
  ],
  "regions.log.removed": [
    "Región {name} eliminada ({size} liberados).",
    "Region {name} removed ({size} freed).",
  ],
  "regions.log.removeFailed": [
    "No se pudo quitar {name}: {message}",
    "{name} could not be removed: {message}",
  ],
  "regions.log.downloading": [
    "Descargando {name}{size} para poder generar sin conexión…",
    "Downloading {name}{size} to be able to generate offline…",
  ],
  "regions.log.wait.one": [
    "Esperando a que termine la descarga de la región…",
    "Waiting for the region download to finish…",
  ],
  "regions.log.wait.many": [
    "Esperando a que terminen las descargas de las regiones…",
    "Waiting for the region downloads to finish…",
  ],
  "regions.log.retryFromSettings": [
    "La descarga de {name} falló; reinténtalo desde Ajustes.",
    "The download of {name} failed; retry it from Settings.",
  ],
  "regions.log.stillRunning": [
    "La descarga de {name} sigue en curso; vuelve a generar cuando termine.",
    "The download of {name} is still running; generate again when it finishes.",
  ],
  "regions.log.ready.one": [
    "{name} lista: generando con datos reales sin conexión.",
    "{name} ready: generating with real data offline.",
  ],
  "regions.log.ready.many": [
    "Regiones listas: generando con datos reales sin conexión.",
    "Regions ready: generating with real data offline.",
  ],
  "regions.log.tryOnline": [
    "Sin región descargada: probando datos en línea (Overpass) para {names}…",
    "No region downloaded: trying online data (Overpass) for {names}…",
  ],
  "regions.log.online": [
    "Probando datos en línea (Overpass)…",
    "Trying online data (Overpass)…",
  ],
  "elevation.log.online": [
    "Probando datos en línea (relieve)…",
    "Trying online data (elevation)…",
  ],
  "regions.dialog.aria": ["Zona sin datos de OSM", "Area without OSM data"],
  "elevation.dialog.aria": ["Zona sin datos de relieve", "Area without elevation data"],
  "textures.queue.label": ["Descargando…", "Downloading…"],
} as const satisfies Record<string, readonly [string, string]>;

export type AppTextKey = keyof typeof APP_TEXTS;

function column(index: 0 | 1): Record<AppTextKey, string> {
  return Object.fromEntries(
    Object.entries(APP_TEXTS).map(([key, texts]) => [key, texts[index]])
  ) as Record<AppTextKey, string>;
}

export const APP_ES = column(0);
export const APP_EN = column(1);
