// SPDX-License-Identifier: AGPL-3.0-or-later

// English for the texts the engine writes in Spanish: the phase of the progress bar, warnings,
// errors and the lines of the activity journal. The journal on disk is not touched: this only
// changes what the app shows. A sentence without a rule is shown as it came.
//
// Every rule is `[Spanish, English]`. `{n}` stands for a number, `{}` for any text without the
// journal's `·` separator and `{*}` for any text at all; they are carried over in order.

type Rule = readonly [string, string];

const RULES: readonly Rule[] = [
  // Phases of the progress bar.
  ["Vista previa 3D generada", "3D preview generated"],
  ["Pista exportada correctamente", "Track exported"],
  ["Compilando vista previa 3D...", "Building the 3D preview..."],
  ["Empaquetando y escribiendo los archivos .kn5...", "Packing and writing the .kn5 files..."],
  ["Empaquetando chunks y geometría .kn5...", "Packing .kn5 chunks and geometry..."],
  ["Resolviendo grafo vial y perfil vertical PCG...", "Solving the road graph and the PCG vertical profile..."],
  ["Generando mallas 3D, edificios y vegetación...", "Generating 3D meshes, buildings and vegetation..."],
  ["Foto aérea por loseta de terreno...", "Aerial photo for each terrain tile..."],
  ["Árboles, señales y farolas sobre la foto aérea...", "Trees, signs and street lamps over the aerial photo..."],

  // Examination of an exported track.
  ["Tramo listo: sin nada que corte la carretera, sin avisos", "Stage ready: nothing blocks the road, no warnings"],
  ["Tramo listo: sin nada que corte la carretera, {n} avisos", "Stage ready: nothing blocks the road, {n} warnings"],
  ["Tramo listo: sin nada que corte la carretera, {n} aviso", "Stage ready: nothing blocks the road, {n} warning"],
  ["Ojo: hay 1 sitio que corta la carretera, y {}", "Careful: 1 place blocks the road, and {}"],
  ["Ojo: hay {n} sitios que cortan la carretera, y {}", "Careful: {n} places block the road, and {}"],
  ["sin avisos", "no warnings"],
  ["{n} avisos", "{n} warnings"],
  ["{n} aviso", "{n} warning"],

  // Errors.
  [
    "Sin datos de relieve para esta zona: el proveedor «{*}» no ha podido servir el DEM ({*}). Sin relieve la pista saldría plana, así que no se genera. Comprueba la conexión y reinténtalo, o acéptalo a propósito con `--allow-flat`.",
    "No elevation data for this area: the “{*}” provider could not serve the DEM ({*}). Without relief the track would come out flat, so it is not generated. Check the connection and try again, or accept it on purpose with `--allow-flat`.",
  ],
  [
    "No hay datos de OSM para esta zona y ninguna región descargada la cubre. Descarga una región con `terracorsa regions download <id>`; `terracorsa regions which <lat1,lon1,lat2,lon2>` te dice cuál.",
    "There is no OSM data for this area and no downloaded region covers it. Download a region from Settings › Offline regions.",
  ],
  [
    "Reinténtalo más tarde, o pásala a disco una vez y construye sin conexión: esta zona está en {*} — `{*}`.",
    "Try again later, or download it once and build offline: this area is in {*} — `{*}`.",
  ],
  [
    "Reinténtalo más tarde, o pasa la zona a disco una vez: `terracorsa regions which <lat1,lon1,lat2,lon2>` dice qué región la cubre y `terracorsa regions download <id>` la guarda, tras lo cual la construcción ya no necesita Overpass.",
    "Try again later, or download the region of this area once from Settings › Offline regions: after that the build no longer needs Overpass.",
  ],
  ["ninguno (la zona no tiene proveedor de relieve)", "none (the area has no elevation provider)"],
  ["la zona no tiene ningún proveedor de relieve disponible", "the area has no elevation provider available"],
  ["caché de relieve desactivada", "elevation cache turned off"],
  ["el guardado de relieve en caché está desactivado y la generación va sin conexión", "saving elevation in the cache is off and the build runs offline"],
  ["el relieve de esta caja no está en la caché y la generación va sin conexión", "the relief of this box is not in the cache and the build runs offline"],
  [
    "la zona tiene relieve de detalle y no se cambia al mundial, de unos 100 m por celda, que deja la carretera en rampas y lomos; reintenta más tarde o usa una caja más pequeña",
    "the area has detailed relief and is not switched to the global one, with cells of about 100 m, which turns the road into ramps and humps; try again later or use a smaller box",
  ],
  ["las teselas del MDT no coinciden en el borde: {n} m de diferencia", "the MDT tiles do not match at the border: {n} m apart"],
  ["ninguna tesela del MDT cubre el nodo {}", "no MDT tile covers the node {}"],
  ["la tesela no llegó a pedirse", "the tile was never requested"],
  ["La caja no tiene ninguna vía conducible", "The box has no drivable road"],
  ["Longitud no válida: {n} km", "Invalid length: {n} km"],
  ["tiempo agotado", "timed out"],
  ["error de red", "network error"],
  ["respuesta que no es una imagen", "the answer is not an image"],
  ["tras {n} intentos", "after {n} attempts"],
  ["tras {n} intento", "after {n} attempt"],
  ["el servicio respondió {n} en {}", "the service answered {n} for {}"],
  ["el servicio devolvió una excepción en {}", "the service returned an exception for {}"],
  ["respuesta no UTF-8 en {}", "answer that is not UTF-8 for {}"],
  ["el servicio no devolvió tramos", "the service returned no sections"],
  ["no devolvió ningún tramo", "it returned no section"],
  ["JSON inválido: {*}", "Invalid JSON: {*}"],

  // Regions, cache and settings.
  ["el índice de Geofabrik no está disponible", "the Geofabrik index is not available"],
  ["la región no está en el índice de Geofabrik", "the region is not in the Geofabrik index"],
  ["la región '{}' no existe en el índice de Geofabrik", "the region '{}' does not exist in the Geofabrik index"],
  ["no se pudo consultar el tamaño de '{}'", "the size of '{}' could not be checked"],
  ["la región '{}' no está descargada", "the region '{}' is not downloaded"],
  ["falta el extracto de '{}'; vuelve a descargar la región con `{}`", "the extract of '{}' is missing; download the region again"],
  ["la actualización falló: {*}", "the update failed: {*}"],
  ["parte de caché desconocida: '{}'", "unknown cache part: '{}'"],
  ["hay una descarga de región en curso; espera a que termine antes de vaciar", "a region download is running; wait for it to finish before clearing"],
  ["hay una descarga de texturas en curso; espera a que termine antes de vaciar", "a texture download is running; wait for it to finish before clearing"],
  ["hay una descarga de texturas en curso; espera a que termine de descargar", "a texture download is running; wait for it to finish"],
  ["la ruta de la caché debe ser absoluta", "the cache path must be absolute"],
  ["la carpeta '{*}' no existe o no es un directorio", "the folder '{*}' does not exist or is not a directory"],
  ["la carpeta '{*}' no tiene permisos de escritura: {*}", "the folder '{*}' cannot be written to: {*}"],
  ["no se pudo vaciar {*}: {*}", "{*} could not be cleared: {*}"],
  ["no se pudo leer {*}: {*}", "{*} could not be read: {*}"],
  ["no se pudieron guardar los ajustes: {*}", "the settings could not be saved: {*}"],
  ["falta el identificador de la región", "the region id is missing"],
  ["ya en marcha", "already running"],
  ["la carpeta de AC no tiene nombre", "the AC folder has no name"],

  // Warnings.
  ["Instalar: no se pudo copiar la exportación ({*}); se ha generado de nuevo", "Install: the export could not be copied ({*}); it has been generated again"],
  [
    "El recorrido de la IA de esta zona no se puede cerrar sin dar media vuelta: lo da en {n} callejones",
    "The AI route of this area cannot be closed without turning round: it does so in {n} dead ends",
  ],
  ["callejones siguen siendo conducibles para el jugador", "dead ends are still drivable for the player"],
  [
    "Foto aérea del terreno rebajada en {n} losetas para no pasar de {n} MB de texturas: las más lejanas a la ruta pierden detalle primero ({n} MB por km).",
    "Terrain photo reduced in {n} tiles to stay under {n} MB of textures: the ones farthest from the route lose detail first ({n} MB per km).",
  ],
  [
    "Foto aérea no disponible: el suelo va pintado con el mapa y el relieve, no fotografiado ({n} losetas{}).",
    "Aerial photo not available: the ground is painted from the map and the relief, not photographed ({n} tiles{}).",
  ],
  [
    "El mapa no trae cobertura del suelo en esta caja: el suelo pintado es la pradera genérica del pasillo, con el relieve como única variación.",
    "The map has no land cover in this box: the painted ground is the generic meadow of the corridor, with the relief as its only variation.",
  ],
  [
    "No se pudo saber en qué país cae el arranque de la ruta ({*}); la tarjeta dejará el país vacío.",
    "The country of the start of the route could not be found ({*}); the card will leave the country empty.",
  ],
  [
    "Sin relieve completo en la caché para esta caja ({n} de {n} teselas): el desnivel y la pendiente salen a cero. Repite con --online para traerlo.",
    "The cache does not have the whole relief of this box ({n} of {n} tiles): climb and slope come out as zero. Turn on online data to fetch it.",
  ],
  ["No se pudo cargar el relieve de la caja: el desnivel y la pendiente salen a cero.", "The relief of the box could not be loaded: climb and slope come out as zero."],
  [
    "Foto aérea a {n} m/px: la caja pide más detalle del que cabe en una textura de 4096 px por lado.",
    "Aerial photo at {n} m/px: the box asks for more detail than a texture of 4096 px a side can hold.",
  ],
  ["Foto aérea incompleta: {n} de {n} teselas no llegaron{*}; esos huecos quedan en gris.", "Incomplete aerial photo: {n} of {n} tiles did not arrive{*}; those gaps stay grey."],
  [
    "Foto aérea en baja calidad: {n} de {n} teselas solo llegaron a {n} px de lado; «Reintentar» las vuelve a pedir sin rehacer la escena.",
    "Low-quality aerial photo: {n} of {n} tiles only arrived at {n} px a side; “Retry” asks for them again without rebuilding the scene.",
  ],
  ["Foto aérea en baja calidad: {n} de {n} losetas solo llegaron a {n} px de lado.", "Low-quality aerial photo: {n} of {n} tiles only arrived at {n} px a side."],
  [
    "Foto aérea no disponible (la PNOA del IGN solo cubre España). Terreno con color genérico.",
    "Aerial photo not available (the IGN PNOA only covers Spain). Terrain with a generic colour.",
  ],
  ["Foto aérea no disponible ({*}). Terreno con color genérico.", "Aerial photo not available ({*}). Terrain with a generic colour."],
  [
    "Foto aérea no disponible por loseta ({*}). El suelo se pinta con el mapa y el relieve, no es una ortofoto.",
    "Aerial photo not available by tile ({*}). The ground is painted from the map and the relief, it is not an orthophoto.",
  ],
  [
    "Foto aérea por loseta incompleta: {n} de {n} losetas tienen trozos sin foto ({n} teselas globales no llegaron); esos trozos quedan en gris.",
    "Incomplete aerial photo: {n} of {n} tiles have parts without photo ({n} global tiles did not arrive); those parts stay grey.",
  ],
  [
    "Foto aérea: {n} teselas siguen en su copia de baja calidad ({n} px) de la caché de disco; un build sin red no las vuelve a pedir, repite con --online para recuperarlas a resolución completa.",
    "Aerial photo: {n} tiles are still the low-quality copy ({n} px) of the disk cache; an offline build does not ask for them again, turn on online data to get them at full resolution.",
  ],
  ["Foto aérea del paisaje incompleta: {n} de {n} losetas sin foto; esos trozos {}.", "Incomplete landscape photo: {n} of {n} tiles without photo; those parts {}."],
  ["van pintados con el mapa y el relieve", "are painted from the map and the relief"],
  ["quedan con hierba procedural", "keep procedural grass"],
  [
    "La región '{}' se troceó con un filtro antiguo; vuelve a trocearla (`{}`) para que no le falten datos.",
    "The region '{}' was split with an old filter; split it again from Settings › Offline regions so no data is missing.",
  ],
  [
    "No se pudieron leer las regiones descargadas '{}' ({*}); se prueba la caché de Overpass.",
    "The downloaded regions '{}' could not be read ({*}); trying the Overpass cache.",
  ],
  ["Relieve de respaldo: {*} no respondió ({*}); se usa {*} con celdas de unos {n} m.", "Fallback relief: {*} did not answer ({*}); using {*} with cells of about {n} m."],
  ["Relieve exterior no disponible: el anillo de horizonte no se genera.", "Outer relief not available: the horizon ring is not generated."],
  ["Relieve exterior no válido: {*}.", "Invalid outer relief: {*}."],
  [
    "La red oficial de carreteras del IGN no se pudo usar ({*}); la pista sale solo con los datos de OpenStreetMap.",
    "The official IGN road network could not be used ({*}); the track only has the OpenStreetMap data.",
  ],
  ["La red oficial de carreteras del IGN llegó incompleta ({*}); el resto de la {*}.", "The official IGN road network arrived incomplete ({*}); the rest only has the OpenStreetMap data."],
  [
    "Catastro: {n} tesela(s) sin respuesta ({*}); los edificios que falten se quedan con su altura por defecto.",
    "Catastro: {n} tile(s) without answer ({*}); the missing buildings keep their default height.",
  ],
  ["Atlas de árboles procedural (no se pudo componer el fotográfico: {*}).", "Procedural tree atlas (the photographic one could not be composed: {*})."],
  [
    "No se pudieron descargar {n} señales oficiales de Wikimedia Commons; esas casillas usan el atlas procedural.",
    "{n} official signs could not be downloaded from Wikimedia Commons; those slots use the procedural atlas.",
  ],
  [
    "Atlas de señales procedural (las señales oficiales no están en la caché; se usa el respaldo procedural).",
    "Procedural sign atlas (the official signs are not in the cache; the procedural fallback is used).",
  ],
  ["Atlas de señales procedural (no se pudo componer el oficial: {*}).", "Procedural sign atlas (the official one could not be composed: {*})."],
  ["Texturas fotográficas incompletas", "Incomplete photographic textures"],

  // Journal: where the data came from.
  ["caché de disco + red (datos del mapa)", "disk cache + network (map data)"],
  ["caché de disco (sin conexión)", "disk cache (offline)"],
  ["región descargada / caché de disco", "downloaded region / disk cache"],
  ["red y caché de disco", "network and disk cache"],
  ["región descargada", "downloaded region"],
  ["caché de disco", "disk cache"],
  ["red (Overpass, por teselas)", "network (Overpass, by tiles)"],
  ["red (Overpass)", "network (Overpass)"],
  ["red (GitHub)", "network (GitHub)"],
  ["red (datos del mapa)", "network (map data)"],
  ["red (IGN)", "network (IGN)"],
  ["sin cobertura", "no coverage"],

  // Journal: messages.
  ["{n} fases más lentas · slowest phases:", "{n} slowest phases:"],
  ["suma de las fases · phases sum:", "phases sum:"],
  ["sin fases medidas · no timed phases", "no timed phases"],
  ["vista previa 3D lista", "3D preview ready"],
  ["pista exportada", "track exported"],
  ["RAM pico", "peak RAM"],
  ["· pico {n} MB", "· peak {n} MB"],
  ["sin red no se vuelven a pedir", "offline they are not asked for again"],
  ["cerca {n} m/texel, {n} losetas", "near {n} m/texel, {n} tiles"],
  ["Vista previa 3D", "3D preview"],
  ["Exportación .kn5", ".kn5 export"],
  ["Escenas de prueba", "Test scenes"],
  ["perfil {} · caja {}", "profile {} · box {}"],
  ["· puntos {}", "· points {}"],
  ["{n} trozos de .kn5", "{n} .kn5 chunks"],
  ["{n} escenas con sus texturas", "{n} scenes with their textures"],
  ["{n} mallas · {n} MB de búfer · {n} MB de texturas", "{n} meshes · {n} MB of buffer · {n} MB of textures"],
  ["{n} archivos .kn5 en {*} · {}", "{n} .kn5 files in {*} · {}"],
  ["manifiesto de {n} MB · búfer y texturas de la escena por HTTP: {n} MB", "manifest of {n} MB · scene buffer and textures over HTTP: {n} MB"],
  ["copiada la exportación de las {} (misma zona, ruta y perfil)", "copied the export made at {} (same area, route and profile)"],
  ["tipografía CCRIGE descargada la primera vez", "CCRIGE typeface downloaded for the first time"],
  ["tipografía CCRIGE leída de la caché", "CCRIGE typeface read from the cache"],
  ["{n} calles, {n} edificios", "{n} streets, {n} buildings"],
  ["región {}", "region {}"],
  ["{} en disco", "{} on disk"],
  ["sin datos: {*}", "no data: {*}"],
  ["sin datos", "no data"],
  ["{n} intentos, {} de red", "{n} attempts, {} from the network"],
  ["1 intento, {} de red", "1 attempt, {} from the network"],
  ["sin red y sin teselas en caché", "no network and no tiles in the cache"],
  ["sin red", "no network"],
  ["{n} teselas ({n} de red, {n} de caché, {n} reintentos) · {} celdas · costuras {n} m", "{n} tiles ({n} from the network, {n} from the cache, {n} retries) · {} cells · seams {n} m"],
  ["1 cobertura {} celdas", "1 coverage, {} cells"],
  ["respaldo: {} no respondió ({*})", "fallback: {} did not answer ({*})"],
  ["terreno llano a petición", "flat ground on request"],
  ["{n} castillos, {n} torres defensivas, {n} m de muralla", "{n} castles, {n} defence towers, {n} m of wall"],
  ["{n} castillos señalados en el mapa sin huella", "{n} castles marked on the map without a footprint"],
  ["sin medida propia en {n} tramos con foto: manda el ancho de cada clase de vía", "no measurement in {n} stretches with photo: the width of each road class applies"],
  ["asfalto medido en {n} tramos", "asphalt measured in {n} stretches"],
  ["({n} estaciones, ±{n}", "({n} stations, ±{n}"],
  ["tope de clase desde {n}", "class maximum, from {n}"],
  ["mínimo de clase desde {n}", "class minimum, from {n}"],
  ["calidad completa {n} km (hasta {n} m) · rebajada {n} km (hasta {n} m) · fuera de alcance {n} km, solo decorado", "full quality {n} km (up to {n} m) · reduced {n} km (up to {n} m) · out of range {n} km, scenery only"],
  ["preajuste {}", "preset {}"],
  ["{n} m de trazado · tipologías:", "{n} m of route · road classes:"],
  ["sin clasificar {n} km", "unclassified {n} km"],
  ["autovía {n} km", "motorway {n} km"],
  ["primaria {n} km", "primary {n} km"],
  ["secundaria {n} km", "secondary {n} km"],
  ["terciaria {n} km", "tertiary {n} km"],
  ["calle {n} km", "street {n} km"],
  ["pista {n} km", "track {n} km"],
  ["circuito {n} km", "raceway {n} km"],
  ["peatonal {n} km", "footway {n} km"],
  ["(autovía, {})", "(motorway, {})"],
  ["(primaria, {})", "(primary, {})"],
  ["(secundaria, {})", "(secondary, {})"],
  ["(terciaria, {})", "(tertiary, {})"],
  ["(calle, {})", "(street, {})"],
  ["(sin clasificar, {})", "(unclassified, {})"],
  ["(pista, {})", "(track, {})"],
  ["(circuito, {})", "(raceway, {})"],
  ["(peatonal, {})", "(footway, {})"],
  [", asfalto) {n} m", ", asphalt) {n} m"],
  [", tierra) {n} m", ", dirt) {n} m"],
  [", grava) {n} m", ", gravel) {n} m"],
  [", arena) {n} m", ", sand) {n} m"],
  [", adoquín) {n} m", ", cobbles) {n} m"],
  ["vía {n}", "way {n}"],
  ["sin vías", "no roads"],
  ["áreas construidas {n} ({n} del mapa, {n} de las casas) · {n} km de la ruta en travesía", "built-up areas {n} ({n} from the map, {n} from the houses) · {n} km of the route through towns"],
  ["{n} calles estrechadas a sus fachadas, {n} casas recortadas · pisan calzada (>0,3 m):", "{n} streets narrowed to their facades, {n} houses trimmed · over the carriageway (>0.3 m):"],
  ["sin línea central en {} m ({} · {n} m)", "no centre line at {} m ({} · {n} m)"],
  ["no se pinta la línea que pedía OSM", "the line OSM asked for is not painted"],
  ["línea central de OSM sin cambios", "OSM centre line unchanged"],
  ["pinta {} en {} m ({n} m · {})", "paints {} at {} m ({n} m · {})"],
  ["sin pintar en {} m ({n} m · {})", "not painted at {} m ({n} m · {})"],
  ["adelantamiento unilateral", "one-sided overtaking line"],
  ["eje continuo", "solid centre line"],
  ["eje discontinuo", "broken centre line"],
  ["sin eje", "no centre line"],
  ["y bordes en", "and edges at"],
  ["y bordes", "and edges"],
  ["confianza {n} · foto {n} %", "confidence {n} · photo {n} %"],
  ["· foto {n} %", "· photo {n} %"],
  ["tramo demasiado corto", "stretch too short"],
  ["foto incompleta", "incomplete photo"],
  ["sin pintura en la foto", "no paint in the photo"],
  ["ningún tramo de doble sentido que consultar: las líneas quedan como las piden los tags", "no two-way stretch to check: the lines stay as the tags ask"],
  ["{n} tramos pintados según el vuelo", "{n} stretches painted from the flight"],
  ["pista de demostración: sin vuelo que consultar", "demo track: no flight to check"],
  ["{n} losetas pintadas con la cobertura del suelo del mapa y el relieve", "{n} tiles painted from the land cover of the map and the relief"],
  ["{n} losetas pintadas con la cobertura del suelo y el relieve", "{n} tiles painted from the land cover and the relief"],
  ["sin foto aérea · asfalto en gris estándar", "no aerial photo · standard grey asphalt"],
  ["{n} tramos ({n} segmentos) · nuevo: {n}, oscuro: {n}, medio: {n}, claro: {n}, muy gastado: {n}", "{n} stretches ({n} segments) · new: {n}, dark: {n}, medium: {n}, light: {n}, very worn: {n}"],
  ["encendido · {n} losetas de suelo y carretera en una sola malla, {n} triángulos", "on · {n} tiles of ground and road in a single mesh, {n} triangles"],
  ["apagado (superficie clásica)", "off (classic surface)"],
  ["malla retocada:", "mesh touched up:"],
  ["loseta ({}):", "tile ({}):"],
  ["{n} bordes partidos", "{n} split borders"],
  ["{n} piezas solapadas descartadas", "{n} overlapping pieces dropped"],
  ["{n} caras de desmonte en {n} trozos ({n} triángulos) y {n} de relieve visual ({n} triángulos)", "{n} cutting faces in {n} chunks ({n} triangles) and {n} of visual relief ({n} triangles)"],
  ["{n} trozos de terreno, {n} edificios, {n} hilos", "{n} terrain chunks, {n} buildings, {n} threads"],
  ["{n} mallas sobre la calzada de la ruta:", "{n} meshes over the carriageway of the route:"],
  ["superficies de {n} trozos para apoyar árboles, señales y farolas", "surfaces of {n} chunks to rest trees, signs and street lamps on"],
  ["la foto en el pasillo: {n} % copas, {n} % matorral, {n} % abierto · árboles a menos de {n} m: {n}", "the photo in the corridor: {n} % canopy, {n} % scrub, {n} % open · trees within {n} m: {n}"],
  ["matas bajas a menos de {n} m: {n} · altura mediana {n} m", "low bushes within {n} m: {n} · median height {n} m"],
  ["· a menos de {n} m: {n}", "· within {n} m: {n}"],
  ["bosque en la foto: {n} % de las losetas con foto", "forest in the photo: {n} % of the tiles with photo"],
  ["{n} árboles en total", "{n} trees in all"],
  ["{n} fuera de las isletas de cruce", "{n} off the junction islands"],
  ["{n} matas y piedras en la cuneta ({n} triángulos)", "{n} bushes and stones on the verge ({n} triangles)"],
  ["{n} props y {n} objetos del pasillo asentados sobre la malla nueva, {n} quitados por caer sobre la calzada", "{n} props and {n} corridor objects seated on the new mesh, {n} removed for falling on the carriageway"],
  ["{n} triángulos de muro recortados o rebajados fuera de la calzada", "{n} wall triangles trimmed or lowered off the carriageway"],
  ["{n} farolas ({n} de fachada) y {n} vallas · a menos de {n} m del firme: {n} farolas y {n} vallas", "{n} street lamps ({n} on facades) and {n} fences · within {n} m of the pavement: {n} street lamps and {n} fences"],
  ["{n} hitos de arista ({n} sin poner: {n} por barrera, {n} en poblado, {n} en cruce, {n} sobre otra vía)", "{n} edge markers ({n} left out: {n} for a barrier, {n} in town, {n} at a junction, {n} over another road)"],
  ["{n} m de bionda en {n} tramos ({n} m de pretil en {n} tramos) · {n} paneles de curva · {} de hilo, ya dentro de Mallas", "{n} m of guardrail in {n} stretches ({n} m of parapet in {n} stretches) · {n} curve panels · {} of thread time, already inside Meshes"],
  ["{n} props, {n} árboles, {n} señales", "{n} props, {n} trees, {n} signs"],
  ["{n} mallas de carreteras de decorado ({n} triángulos) · {n} ramales laterales cortados con valla", "{n} scenery road meshes ({n} triangles) · {n} side branches closed with a fence"],
  ["{n} de {n} juntas con la calzada soldadas (fin del asfalto a {n} m como mucho de lo planeado)", "{n} of {n} joints with the carriageway welded (end of the asphalt {n} m at most from the plan)"],
  ["{n} cintas asentadas a ras de lo que continúan (hasta {n} m de corrección)", "{n} ribbons levelled with what they continue (up to {n} m of correction)"],
  ["{n} superficies fotográficas", "{n} photographic surfaces"],
  ["árboles con atlas fotográfico", "trees with photographic atlas"],
  ["árboles con atlas procedural", "trees with procedural atlas"],
  ["señales con dibujo oficial", "signs with official drawings"],
  ["señales con atlas procedural", "signs with procedural atlas"],
  ["terreno con foto aérea por loseta", "terrain with aerial photo by tile"],
  ["{n} teselas del pasillo (ruta automática)", "{n} corridor tiles (automatic route)"],
  ["{n} teselas del pasillo (Free Roam)", "{n} corridor tiles (Free Roam)"],
  ["{n} edificios con plantas del catastro", "{n} buildings with storeys from the cadastre"],
  ["{n} edificios añadidos del catastro (residencial {n}, agrario/industrial {n}, público/religioso {n}, otros {n}) · {n} tapias de parcela", "{n} buildings added from the cadastre (residential {n}, farm/industrial {n}, public/religious {n}, other {n}) · {n} plot walls"],
  ["{} px a {n} m/px · {n} teselas, {n} de caché, {n} fallidas", "{} px at {n} m/px · {n} tiles, {n} from the cache, {n} failed"],
  ["sin foto: {*} · terreno con sombreado procedural", "no photo: {*} · terrain with procedural shading"],
  ["la PNOA del IGN solo cubre España · terreno con sombreado procedural", "the IGN PNOA only covers Spain · terrain with procedural shading"],
  ["{n} losetas pedidas, ninguna con foto", "{n} tiles requested, none with photo"],
  ["{n} losetas pedidas, {n} con foto", "{n} tiles requested, {n} with photo"],
  ["{n} teselas globales, {n} de caché y {n} de la red", "{n} global tiles, {n} from the cache and {n} from the network"],
  ["{n} teselas globales, {n} de caché", "{n} global tiles, {n} from the cache"],
  ["el suelo se pinta con el mapa y el relieve", "the ground is painted from the map and the relief"],
  ["cerca {n} · media {n} · lejos {n} m/px", "near {n} · middle {n} · far {n} m/px"],
  ["{n} MB en DDS", "{n} MB in DDS"],
  ["{n} fallidas", "{n} failed"],
  ["{n} en baja calidad", "{n} in low quality"],
  ["{n} mejoradas desde la red, {n} siguen en baja calidad", "{n} improved from the network, {n} still in low quality"],
  ["{n} reintentos", "{n} retries"],
  ["{n} de caché", "{n} from the cache"],
  ["resto de la caja {n} m/px · horizonte {n} m/px", "rest of the box {n} m/px · horizon {n} m/px"],
  ["bruma cocida en {n}", "haze baked in {n}"],
  ["{n} franjas alrededor de la caja, {n} de caché, {n} fallidas", "{n} strips around the box, {n} from the cache, {n} failed"],
  ["{n} losetas del resto de la caja (malla de {n} m, {n} triángulos)", "{n} tiles for the rest of the box ({n} m mesh, {n} triangles)"],
  ["{n} losetas de horizonte hasta {n} km (malla de {n} m, {n} triángulos)", "{n} horizon tiles out to {n} km ({n} m mesh, {n} triangles)"],
  ["{n} tramos, {n} emparejados, {n} con atributos · carriles en {n}, ancho en {n}, firme en {n}, velocidad en {n} · {n} teselas, {n} peticiones, {n} de caché", "{n} sections, {n} matched, {n} with attributes · lanes in {n}, width in {n}, surface in {n}, speed in {n} · {n} tiles, {n} requests, {n} from the cache"],
  ["aviso: {*}", "warning: {*}"],
  ["conduce {n} de {n} km de la banda completa ({n} %)", "drives {n} of {n} km of the full-quality band ({n} %)"],
  ["{n} km de recorrido cerrado por la parte cíclica de la banda ({n} km):", "{n} km of closed route along the looped part of the band ({n} km):"],
  ["sin dar media vuelta · {n} km de la banda quedan fuera del recorrido", "without turning round · {n} km of the band stay out of the route"],
  ["{n} km de recorrido cerrado:", "{n} km of closed route:"],
  ["la parte cíclica de la banda ({n} km) no se puede recorrer de una vez, así que", "the looped part of the band ({n} km) cannot be driven in one go, so"],
  ["la banda no tiene ninguna vuelta, así que", "the band has no loop, so"],
  ["el recorrido da media vuelta en {n} callejones y la IA no puede seguirlo", "the route turns round in {n} dead ends and the AI cannot follow it"],
  ["{n} km son la vuelta por el mismo sitio", "{n} km are the way back over the same road"],
  ["tope de {n} km aplicado", "limit of {n} km applied"],
  ["la parrilla arranca sobre la parte cíclica y no en la vía del aparcamiento", "the grid starts on the looped part and not on the way of the car park"],
];

const STAGES: Record<string, string> = {
  Inicio: "Start",
  Fin: "End",
  Error: "Error",
  Resumen: "Summary",
  Respuesta: "Response",
  Relieve: "Elevation",
  Empaquetado: "Packing",
  "Escenas .kn5": ".kn5 scenes",
  "Vista previa": "Preview",
  Escritura: "Writing",
  Señales: "Signs",
  Castillos: "Castles",
  Ancho: "Width",
  Bandas: "Bands",
  "Línea de IA": "AI line",
  Poblado: "Town",
  Calles: "Streets",
  Ruta: "Route",
  Mallas: "Meshes",
  Marcas: "Markings",
  Suelo: "Ground",
  Asfalto: "Asphalt",
  Núcleo: "Core",
  Roca: "Rock",
  Superficies: "Surfaces",
  Terreno: "Terrain",
  Paisaje: "Landscape",
  "Paisaje suelo": "Landscape ground",
  "Paisaje relieve": "Landscape relief",
  "Paisaje foto": "Landscape photo",
  Muros: "Walls",
  Mobiliario: "Furniture",
  Biondas: "Guardrails",
  Texturas: "Textures",
  "Foto aérea": "Aerial photo",
  "Red oficial": "Official network",
  Región: "Region",
  Célula: "Cell",
  Memoria: "Memory",
};

const SOURCES: Record<string, string> = {
  "motor local": "local engine",
  "foto aérea": "aerial photo",
  "sin foto": "no photo",
  "por defecto": "default",
  "sin datos": "no data",
  "mundo abierto": "open world",
  generación: "generation",
  disco: "disk",
  alcance: "range",
  mapa: "map",
  fachadas: "facades",
  carretera: "road",
  puntos: "points",
  "vuelta atrás": "doubling back",
  rodeo: "detour",
  ajuste: "setting",
  catastro: "cadastre",
  red: "network",
};

/** Plants and stones of the landscape line, always as `name count`. */
const PLANTS: Record<string, string> = {
  "hierba seca": "dry grass",
  "hierba verde": "green grass",
  matorral: "scrub",
  mata: "bush",
  aliaga: "gorse",
  piedras: "stones",
  rocas: "rocks",
  chopo: "poplar",
  encina: "holm oak",
  olmo: "elm",
  "pino laricio": "black pine",
  pino: "pine",
  quejigo: "gall oak",
  roble: "oak",
  sabina: "savin juniper",
  enebro: "juniper",
  sauce: "willow",
};

/** Names of the photographic surfaces in the settings panel. */
const LABELS: Record<string, string> = {
  asfalto: "asphalt",
  "asfalto gastado": "worn asphalt",
  tierra: "dirt",
  grava: "gravel",
  fachada: "facade",
  tejado: "roof",
  hormigón: "concrete",
  "hierba seca": "dry grass",
  roca: "rock",
  "suelo de tierra": "dirt ground",
  "suelo de piedra": "stony ground",
};

interface CompiledRule {
  pattern: RegExp;
  english: string;
}

const HOLES: Record<string, string> = {
  "{n}": "(-?\\d[\\d.,]*|-)",
  "{}": "([^·]*?)",
  "{*}": "([\\s\\S]*?)",
};

function compile([spanish, english]: Rule): CompiledRule {
  const parts = spanish.split(/(\{n\}|\{\*\}|\{\})/).filter((part) => part !== "");
  const source = parts
    .map((part, index) => {
      if (!(part in HOLES)) return part.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
      // A text hole at the end of a rule runs to the end of its clause, not to nothing.
      return index === parts.length - 1 && part !== "{n}"
        ? part === "{}"
          ? "([^·]*[^·\\s])"
          : "([\\s\\S]*)"
        : HOLES[part];
    })
    .join("");
  // Only whole words: a rule never bites into a longer word or into a place name's half.
  const head = /^[\p{L}\p{N}]/u.test(spanish) || spanish.startsWith("{") ? "(?<![\\p{L}\\p{N}])" : "";
  const tail = /[\p{L}\p{N}]$/u.test(spanish) ? "(?![\\p{L}\\p{N}])" : "";
  return { pattern: new RegExp(head + source + tail, "gu"), english };
}

function nameBeforeNumber(names: Record<string, string>): RegExp {
  const longestFirst = Object.keys(names).sort((a, b) => b.length - a.length);
  return new RegExp(`(?<=(?:^|· |, |: ))(${longestFirst.join("|").replace(/\./g, "\\.")})(?= \\d)`, "gu");
}

let compiled: CompiledRule[] | null = null;
const plantPattern = nameBeforeNumber(PLANTS);
const stagePattern = nameBeforeNumber(STAGES);

/** Some route lines already say everything twice, `Spanish · English`: keeps the English half. */
function englishHalf(text: string): string | null {
  const half = text.match(
    /^(?:el punto|la ruta vuelve|el tramo de los puntos) .*? · ((?:point \d|the route comes|the \d)[\s\S]*)$/u
  );
  return half ? half[1].replace(/\(vía (\d+)\)/gu, "(way $1)") : null;
}

/** English of a text written by the engine; the text itself when there is no rule for it. */
export function serverTextInEnglish(text: string): string {
  const label = LABELS[text.toLowerCase()];
  if (label) return label;
  // A failed texture download: `surface: reason`.
  const [head, ...rest] = text.split(": ");
  if (rest.length > 0 && head in LABELS) {
    return `${LABELS[head]}: ${serverTextInEnglish(rest.join(": "))}`;
  }
  const half = englishHalf(text);
  if (half !== null) return half;
  // The longest sentence first, so a short clause never breaks the one that contains it.
  compiled ??= [...RULES].sort((a, b) => b[0].length - a[0].length).map(compile);
  let out = text;
  for (const { pattern, english } of compiled) {
    out = out.replace(pattern, (...found) => {
      const values = found.slice(1) as string[];
      let next = 0;
      return english.replace(/\{n\}|\{\*\}|\{\}/g, () => String(values[next++] ?? ""));
    });
  }
  return out.replace(plantPattern, (name) => PLANTS[name] ?? name);
}

/** The three columns of a journal line in English. */
export function journalInEnglish(entry: { stage: string; source: string; message: string }): {
  stage: string;
  source: string;
  message: string;
} {
  let message = serverTextInEnglish(entry.message);
  if (entry.stage === "Resumen") {
    message = message.replace(stagePattern, (name) => STAGES[name] ?? name);
  }
  return {
    stage: STAGES[entry.stage] ?? entry.stage,
    source: SOURCES[entry.source] ?? serverTextInEnglish(entry.source),
    message,
  };
}
