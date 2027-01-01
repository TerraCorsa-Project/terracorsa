// SPDX-License-Identifier: AGPL-3.0-or-later

// Translation layer of the whole interface: a Spanish/English dictionary and the system
// language. The texts of the main window live in `i18nApp.ts`; the ones the engine writes in
// Spanish are translated in `serverText.ts`.

import { APP_EN, APP_ES } from "./i18nApp";
import { serverTextInEnglish } from "./serverText";

export type Lang = "es" | "en";

const es = {
  ...APP_ES,
  "textures.title": "Texturas fotográficas",
  "textures.hint":
    "Fotografías CC0 de asfalto, grava, acera, tejado, hormigón, hierba y fachada. Se descargan una sola vez, de una en una, y se quedan en la caché: al generar se usan sin conexión.",
  "textures.state.downloaded": "{ready} de {total} descargadas",
  "textures.state.missing": "Faltan {missing}",
  "textures.state.downloading": "Descargando {done} de {total}",
  "textures.state.error": "Error al descargar",
  "textures.block.download": "Descarga",
  "textures.size": "{size} en total",
  "textures.size.partial": "{size} de {total}",
  "textures.size.cached": "{size} descargados",
  "textures.size.none": "{size} al descargarlas",
  "textures.sources": "Fuentes: {sources} · {license}",
  "textures.download": "Descargar",
  "textures.remove": "Quitar",
  "textures.retry": "Reintentar",
  "textures.auto": "Descargarlas solas la primera vez",
  "textures.asset.ready": "descargada",
  "textures.asset.missing": "falta",
  "textures.error": "No se pudieron descargar: {message}",
  "textures.queue": "{current} · {done} de {total}",
  "textures.queue.idle": "Preparando la descarga…",
  "textures.notice.running": "Descargando texturas fotográficas en segundo plano",
  "textures.notice.done": "Texturas fotográficas listas",
  "textures.notice.missing":
    "Faltan texturas fotográficas: esas superficies se generan por código.",
  "textures.notice.open": "Abrir Ajustes",
  "textures.notice.close": "Cerrar",
  "textures.log.started": "Descargando texturas fotográficas…",
  "textures.log.none": "Las texturas fotográficas ya están descargadas.",
  "textures.log.removed": "Texturas fotográficas eliminadas ({size} liberados).",
  "textures.log.failed": "No se pudieron descargar las texturas: {message}",
  "elevation.title": "Sin datos de relieve para esta zona",
  "elevation.subtitle": "Sin relieve real la pista saldría plana",
  "elevation.message":
    "El proveedor «{provider}» no ha podido servir el modelo de elevación: {reason}",
  "elevation.flatHint":
    "Si generas en llano, el terreno no será el de verdad; el README_TRACK.txt de la pista lo dirá.",
  "elevation.retry": "Reintentar",
  "elevation.flat": "Generar en llano igualmente",
  "elevation.cancel": "Cancelar",
  "elevation.log.rejected": "Sin relieve: no se genera la pista hasta que lo decidas.",
  "elevation.log.flat": "Sin relieve: se genera en llano porque lo has pedido.",
  "ortho.unavailable": "Foto aérea no disponible ({detail}). Terreno con color genérico.",
  "ortho.partial":
    "Foto aérea incompleta: {failed} de {total} teselas no llegaron. Esos huecos quedan en gris.",
  "ortho.lowQuality":
    "Foto aérea en baja calidad: {low} de {total} teselas solo llegaron a 256 px de lado.",
  "ortho.detail.http": "{provider}: error {status}",
  "ortho.detail.http.none": "{provider}: error HTTP",
  "ortho.detail.timeout": "{provider}: tiempo agotado",
  "ortho.detail.network": "{provider}: error de red",
  "ortho.detail.not_image": "{provider}: respuesta que no es una imagen",
  "ortho.attempts.one": "tras 1 intento",
  "ortho.attempts.many": "tras {attempts} intentos",
  "ortho.retry": "Reintentar",
  "ortho.close": "Cerrar",
  "ortho.log.retry": "Reintentando la vista previa para recuperar la foto aérea…",
  "ortho.retry.asking": "Pidiendo otra vez solo las teselas que faltan…",
  "ortho.retry.recovered":
    "Foto aérea al día: {recovered} teselas recuperadas, sin rehacer la escena.",
  "ortho.retry.noMaterial":
    "Foto aérea al día: {recovered} teselas recuperadas; vuelve a abrir la vista previa para verlas en el material del terreno.",
  "ortho.retry.nothing": "No se pudo recuperar ninguna tesela: el proveedor sigue sin servirla.",
  "ortho.retry.failed": "No se pudo actualizar la foto aérea sin regenerar: {message}",
  "log.path.button": "Ruta",
  "log.path.button.copied": "Copiada",
  "log.path.title": "Copia la ruta del registro que se guarda en disco",
  "log.path.copied": "Registro guardado en {path} (ruta copiada).",
  "log.path.failed": "No se pudo copiar la ruta del registro: {message}. Ruta: {path}",
  "log.path.error": "No se pudo obtener la ruta del registro: {message}",
  "log.clear.button": "Vaciar",
  "log.clear.button.done": "Vaciado",
  "log.clear.title":
    "Vacía la lista que se ve aquí; el registro guardado en disco se conserva",
  "stage.title": "Buscar tramos",
  "stage.hint":
    "Marca una caja y pide el tramo que quieras: firme, longitud, curvas, desnivel y pueblos. Cuantos más filtros pongas, más se ajusta; sin ninguno propone variedad.",
  "stage.surface": "Firme",
  "stage.surface.any": "Cualquiera",
  "stage.surface.asphalt": "Asfalto",
  "stage.surface.dirt": "Tierra",
  "stage.surface.mixed": "Mixto",
  "stage.length": "Longitud",
  "stage.length.any": "Cualquiera",
  "stage.length.value": "{min}–{max} km",
  "stage.length.approx": "≈{km} km",
  "stage.length.hint": "Mueve los controles para pedir un rango; «Cualquiera» lo quita.",
  "stage.length.min": "Longitud mínima en kilómetros",
  "stage.length.max": "Longitud máxima en kilómetros",
  "stage.corners": "Curvas",
  "stage.corners.any": "Cualquiera",
  "stage.corners.fast": "Rápido",
  "stage.corners.medium": "Medio",
  "stage.corners.twisty": "Revirado",
  "stage.relief": "Desnivel",
  "stage.relief.any": "Cualquiera",
  "stage.relief.flat": "Llano",
  "stage.relief.medium": "Medio",
  "stage.relief.mountain": "Montaña",
  "stage.villages": "Pueblos",
  "stage.villages.any": "Cualquiera",
  "stage.villages.avoid": "Evitar",
  "stage.villages.allow": "Permitir",
  "stage.search": "Buscar tramos",
  "stage.searching": "Buscando tramos…",
  "stage.empty":
    "No hay tramos que cumplan esos filtros en esta caja. Amplía la zona o quita algún filtro.",
  "stage.failed": "No se pudo buscar tramos: {message}",
  "stage.result.title": "Tramo {n}",
  "stage.tooltip": "Tramo {id} · {km} km · {asphalt} % asfalto",
  "stage.result.use": "Usar este tramo",
  "stage.result.ficha":
    "{km} km · {asphalt} % asfalto / {dirt} % tierra · {curves} curvas/km · subida {ascent} m · pendiente máx. {slope} % · {villages} travesías · ancho {width} m",
  "stage.log.found": "Buscar tramos: {n} candidatos en {ms} ms.",
  "stage.log.none": "Buscar tramos: ninguno cumple los filtros en esta caja.",
  "stage.log.selected":
    "Tramo {n} elegido: {km} km y {asphalt} % de asfalto. Ya es la ruta A-B.",
  "stage.log.code": "Código del tramo: {code}",
  "stage.log.error": "No se pudo buscar tramos: {message}",
  "zone.custom": "Zona personalizada",
  "map.mode.rally": "Rally A-B",
  "map.mode.circuit": "Circuito",
  "map.mode.freeroam": "Free Roam",
  "map.wp.summary": "{count} puntos · {mode}{km} · Ctrl+Z deshace · Ctrl+Y rehace",
  "map.wp.km": " · ~{km} km",
  "map.wp.empty": "Sin puntos manuales · Usa Auto-trazar o clic en el mapa.",
  "map.log.point": "Punto #{n} fijado en ({lat}, {lon}); caja ajustada automáticamente.",
  "map.log.start": "Salida (A) fijada en ({lat}, {lon}). Haz clic en Meta (B).",
  "map.log.centered": "Zona centrada en ({lat}, {lon}) con caja de 2.5x2.5 km.",
  "map.log.moved": "Punto {n} movido a ({lat}, {lon}).",
  "map.log.deleted": "Punto {n} de {total} borrado; la ruta se ajusta otra vez.",
  "map.log.inserted": "Punto insertado entre {before} y {after}.",
  "map.log.undo": "Última acción del mapa deshecha (Ctrl+Z).",
  "map.log.undo.none": "No hay más cambios en el mapa para deshacer.",
  "map.log.redo": "Última acción del mapa rehecha (Ctrl+Y).",
  "map.log.redo.none": "No hay más cambios en el mapa que rehacer.",
  "map.menu.point": "Punto {n} · {lat}, {lon}",
  "map.menu.delete": "Borrar este punto",
  "map.menu.segment": "Tramo {from} → {to}",
  "map.menu.insert": "Insertar punto aquí",
  "map.menu.undo": "Deshacer último cambio (Ctrl+Z)",
  "map.menu.redo": "Rehacer último cambio (Ctrl+Y)",
  "map.redo": "Rehacer (Ctrl+Y)",
  "map.redo.title": "Rehacer el último cambio en la caja o la ruta (Ctrl+Y)",
  "estimate.breakdown": "~{calc} s de cálculo + ~{network} s de descarga ({sources})",
  "estimate.breakdown.local": "~{calc} s de cálculo · los datos ya están en la caché",
  "estimate.breakdown.download": "~{calc} s de cálculo + ~{network} s de descarga",
  "estimate.ortho.tiles": "{n} teselas",
  "estimate.elevation.tiles": "{n} teselas del MDT",
  "elevation.fallback.global":
    "Relieve de respaldo: el {provider} no respondió ({reason}). Se usa el relieve global, con celdas de unos {cell} m; las cumbres salen suavizadas.",
  "elevation.fallback.other":
    "Relieve de respaldo: {provider} no respondió ({reason}). Se usa {source}, con celdas de unos {cell} m.",
  "estimate.ram.tight": "Quedan {free} GB de memoria libres y hacen falta unos {need} GB: cierra otros programas o elige una zona más pequeña.",
  "estimate.region.missing": "Sin región descargada: la descarga irá por Overpass.",
  "estimate.region.download": "Descargar región",
  "estimate.region.downloadNamed": "Descargar {region}",
  "regions.rechunk.hint":
    "Se troceó con un filtro antiguo: puede faltarle datos que la consulta actual sí guarda.",
  "regions.rechunk.action": "Volver a trocear",
  "regions.rechunk.started": "Volviendo a trocear {name}…",
  "regions.rechunk.running":
    "Troceando {name} otra vez con el filtro actual; la lista se actualiza al terminar.",
  "regions.rechunk.failed": "No se pudo volver a trocear: {message}",
  "regions.coverage.downloaded": "Datos descargados: {names}{date}",
  "regions.coverage.date": ", datos del {date}",
  "regions.coverage.missing": "Esta zona no está descargada ({regions})",
  "regions.coverage.missingMany":
    "Esta zona cruza {count} regiones sin descargar: {regions}",
  "regions.coverage.none": "Esta zona no está en ninguna región de Geofabrik",
  "regions.dialog.title": "Esta zona no está descargada",
  "regions.dialog.subtitle": "Sin datos de OSM no se puede generar el tramo",
  "regions.dialog.body": "Esta zona está en {regions}. ¿Descargarla?",
  "regions.dialog.bodyMany":
    "Esta zona está entre {count} regiones: {regions}. ¿Descargarlas?",
  "regions.dialog.none.title": "Sin datos de OSM para esta zona",
  "regions.dialog.none.subtitle": "Ninguna región descargada cubre el área elegida",
  "regions.download.one": "Descargar",
  "regions.download.many": "Descargar regiones",
  "regions.download.settings": "Abrir ajustes",
  "regions.log.queued": "Región en cola: {name}",
  "route.snap.missing": "No hay datos de carreteras para ajustar la ruta A-B.",
  "route.snap.failed": "No se pudo ajustar la ruta A-B a carretera: {message}",
  "route.uturn.log":
    "Media vuelta deliberada en el punto {point} ({lat}, {lon}): el orden de los puntos obliga a volver y no se recorta.",
  "road.kind.motorway": "autovía",
  "road.kind.primary": "carretera principal",
  "road.kind.secondary": "carretera",
  "road.kind.tertiary": "carretera local",
  "road.kind.residential": "calle",
  "road.kind.unclassified": "camino",
  "road.kind.track": "pista",
  "road.kind.raceway": "circuito",
  "road.kind.footway": "senda",
  "osm.missing.log": "Sin datos de OSM para esta zona.",
  "viewer.input.keyboard": "Teclado y ratón",
  "viewer.input.gamepad": "Mando: {name}",
  "viewer.input.wheel": "Volante: {name}",
  "viewer.input.wheelUncalibrated": "Volante sin calibrar: {name}",
  "viewer.input.none": "Sin mando conectado",
  "viewer.input.calibrate": "Calibrar volante",
  "viewer.street.hud":
    "A PIE ({height} m){road} · Alt: {alt} m{route} · WASD: andar · E/Q: altura",
  "viewer.street.live": "A PIE · {road} · {height} m sobre el suelo · Alt: {alt} m{route}",
  "viewer.street.progress": "Progreso del tramo",
  "viewer.street.back": "Vista aérea (Esc)",
  "viewer.street.backTitle":
    "Vuelve a la órbita aérea desde la misma posición y mirando al mismo sitio",
  "viewer.street.landed":
    "A pie en ({x} m, {z} m) · WASD para andar · Esc vuelve a la vista aérea",
  "viewer.street.landedLog":
    "Caer aquí: a pie en ({x} m, {z} m), a {alt} m de altitud, a la altura de los ojos.",
  "viewer.street.backAerial": "Vista aérea a {alt} m de altitud · Arrastra izq: orbitar",
  "viewer.street.backAerialLog": "Vuelta a la órbita aérea a {alt} m sin mover la cámara.",
  "viewer.street.turned": "Mirada girada 180 grados.",
  "viewer.road.main": "Tramo principal",
  "viewer.aerial.telemetry": "Aérea · Edificios {buildings} · Árboles {trees}",
  "viewer.input.deadzone": "Zona muerta",
  "viewer.input.sensitivity": "Sensibilidad",
  "viewer.input.moveSpeed": "Velocidad de cámara (WASD)",
  "viewer.input.mouseSensitivity": "Sensibilidad del ratón",
  "viewer.controls.title": "Controles 3D y Cámara",
  "viewer.input.calibrated": "Calibración guardada",
  "viewer.input.uncalibrated": "Calibra el volante para conducir con él",
  "viewer.orbital.hud":
    "VISTA AÉREA · Arrastra izq: orbitar · Arrastra der: desplazar · Rueda: zoom · Doble clic: acercar · Clic der: Caer aquí",
  "viewer.drop.here": "Caer aquí",
  "viewer.drop.title":
    "Baja la cámara a la altura de los ojos en el centro de la vista; con el botón derecho, en el punto que elijas",
  "viewer.drop.needsPreview": "Genera primero la Vista Previa 3D para usar Caer aquí.",
  "viewer.drop.noTerrain": "Ahí no hay terreno: elige un punto de la escena.",
  "viewer.controls.cheat3d":
    "Ratón: izq orbita · der desplaza · rueda zoom · doble clic acerca · clic der: Caer aquí · WASD: mover · Mayús: rápido · E/Q o espacio/ctrl: altura · Esc: vista aérea",
  "viewer.calib.title": "Calibración del volante",
  "viewer.calib.intro":
    "Conecta el volante, suelta los mandos y pulsa Empezar. Si el navegador aún no lo ve, pulsa un botón del volante.",
  "viewer.calib.start": "Empezar",
  "viewer.calib.steerLeft": "Gira el volante a la izquierda del todo.",
  "viewer.calib.steerRight": "Gira el volante a la derecha del todo.",
  "viewer.calib.throttle": "Pisa el acelerador a fondo.",
  "viewer.calib.brake": "Pisa el freno a fondo.",
  "viewer.calib.hold": "Mantén la posición y pulsa Siguiente.",
  "viewer.calib.next": "Siguiente",
  "viewer.calib.cancel": "Cancelar",
  "viewer.calib.close": "Cerrar",
  "viewer.calib.retry": "Repetir",
  "viewer.calib.waiting": "Esperando al volante…",
  "viewer.calib.step": "Paso {current} de {total}",
  "viewer.calib.done": "Calibrado: volante eje {steer}, acelerador eje {throttle}, freno eje {brake}.",
  "viewer.calib.failed": "No se pudo calibrar: {reason}",
  "viewer.calib.reason.noMovement": "no se movió ningún eje",
  "viewer.calib.reason.sameAxis": "el acelerador o el freno comparten eje con el volante",
  "viewer.fps": "{fps} fps · {calls} dibujos · {triangles} tri · {ms} ms de CPU",
  "viewer.perf.street":
    "A pie: {calls} dibujos y {triangles} triángulos por fotograma, {ms} ms de CPU; sombras fuera, búfer a {pixelRatio}x y niebla a {far} m.",
  "viewer.street.help":
    "WASD o flechas para andar · Mayús para ir rápido · arrastrar o stick derecho para mirar · rueda: zoom (campo de visión) · E/Q o espacio/ctrl para subir y bajar · R: girar 180° · Esc: volver a la vista aérea.",
  "search.coords.box": "Coordenadas {s}, {w} → {n}, {e}",
  "search.coords.point": "Coordenadas {lat}, {lon}",

  "settings.title": "Ajustes",
  "settings.subtitle": "Preferencias, calidad del terreno, caché, regiones y diagnóstico",
  "settings.close": "Cerrar ajustes",
  "settings.nav.general": "General",
  "settings.nav.quality": "Calidad",
  "settings.nav.cache": "Caché y datos",
  "settings.nav.regions": "Regiones sin conexión",
  "settings.nav.advanced": "Avanzado",

  "settings.general.title": "General",
  "settings.general.subtitle": "Idioma de la interfaz, estilo de ventana y actualizaciones en segundo plano.",
  "settings.general.language": "Idioma de la interfaz",
  "settings.general.language.hint": "Cambia el idioma de los menús, ajustes y avisos al instante.",
  "settings.general.language.es": "Español",
  "settings.general.language.en": "English",
  "settings.general.windowControls": "Controles de ventana",
  "settings.general.windowControls.hint": "Elige en qué lado de la barra aparecen los botones de minimizar, maximizar y cerrar.",
  "settings.general.windowControls.flow": "Flow (Derecha)",
  "settings.general.windowControls.cupertino": "Cupertino (Izquierda)",
  "settings.general.updatePeriod": "Actualización de regiones",
  "settings.general.updatePeriod.never": "Nunca",
  "settings.general.updatePeriod.weekly": "Semanal",
  "settings.general.updatePeriod.monthly": "Mensual",
  "settings.general.updatePeriod.hint": "Se comprueba en segundo plano, como mucho una vez al día.",

  "settings.quality.title": "Calidad",
  "settings.quality.subtitle": "Ajustes de detalle para vista previa y exportación. Los valores por defecto mantienen el comportamiento habitual.",
  "settings.quality.photo": "Resolución de foto junto a la ruta",
  "settings.quality.photo.normal": "Normal (nivel 16 · ~0,45 m/px)",
  "settings.quality.photo.high": "Alta (nivel 17 · ~0,22 m/px)",
  "settings.quality.photo.soon": "Próximamente",
  "settings.quality.photo.hint": "El modo Alto aplicará fotos a ~0,22 m/px en una franja de 30 m junto al asfalto. Coste extra estimado si se activa: {extra}.",
  "settings.quality.trees": "Densidad de árboles",
  "settings.quality.trees.low": "Baja (0,5×)",
  "settings.quality.trees.normal": "Normal (1,0×)",
  "settings.quality.trees.high": "Alta (2,0×)",
  "settings.quality.trees.hint": "Escala el presupuesto y el paso de colocación de árboles en bosques y bordes.",
  "settings.quality.horizon": "Radio del horizonte",
  "settings.quality.horizon.1": "1 km",
  "settings.quality.horizon.3": "3 km",
  "settings.quality.horizon.5": "5 km",
  "settings.quality.horizon.8": "8 km",
  "settings.quality.horizon.12": "12 km",
  "settings.quality.horizon.hint": "Distancia del anillo exterior de relieve y foto alrededor del corredor.",
  "settings.quality.official": "Completar con la red oficial de carreteras (IGN, España)",
  "settings.quality.official.hint": "Añade carriles y firme donde OpenStreetMap no los trae. La primera vez en cada zona tarda más.",
  "settings.quality.catastro": "Completar edificios con el Catastro",
  "settings.quality.catastro.hint": "Añade las casas que OpenStreetMap no tiene, con su huella y sus plantas. La primera vez en cada zona tarda más; después sale de la caché.",
  "settings.quality.surfaceCore": "Superficie nueva (experimental): suelo y carretera en una sola malla",
  "settings.quality.surfaceCore.hint": "Sustituye el suelo y la carretera separados por una única malla continua por loseta. Viene activada; desactívala para comparar con la superficie clásica.",

  "settings.cache.title": "Caché y datos",
  "settings.cache.subtitle": "Espacio ocupado por datos descargados, límite automático, ubicación y texturas.",
  "settings.cache.usage": "Uso actual",
  "settings.cache.part.regions": "Regiones",
  "settings.cache.part.elevation": "Relieve",
  "settings.cache.part.ortho": "Fotos aéreas",
  "settings.cache.part.overpass": "Overpass",
  "settings.cache.part.textures": "Texturas",
  "settings.cache.clear": "Vaciar",
  "settings.cache.clearConfirm": "¿Confirmar?",
  "settings.cache.clearCancel": "Cancelar",
  "settings.cache.limit": "Límite automático de caché",
  "settings.cache.limit.none": "Sin límite",
  "settings.cache.limit.2gb": "2 GB",
  "settings.cache.limit.5gb": "5 GB",
  "settings.cache.limit.10gb": "10 GB",
  "settings.cache.limit.25gb": "25 GB",
  "settings.cache.limit.hint": "Cuando se supera, se podan primero las fotos aéreas y relieves más antiguos. Las regiones descargadas no se borran automáticamente.",
  "settings.cache.path": "Carpeta de caché",
  "settings.cache.path.placeholder": "/ruta/a/terracorsa-cache",
  "settings.cache.path.open": "Abrir carpeta",
  "settings.cache.path.apply": "Guardar ruta",
  "settings.cache.path.reset": "Restablecer",
  "settings.cache.path.warning": "Cambiar esta ruta no mueve ni borra los datos anteriores: siguen donde estaban. Se aplicará en el próximo arranque.",
  "settings.cache.path.saved": "Ruta guardada. Se aplicará al reiniciar; los datos anteriores permanecen en su carpeta original.",
  "settings.cache.saveToggles": "Qué guardar en caché",
  "settings.cache.saveOrtho": "Guardar fotos aéreas en caché",
  "settings.cache.saveElevation": "Guardar datos de relieve en caché",
  "settings.cache.saveToggles.hint": "Si desactivas una opción, esos datos se volverán a descargar en cada generación.",

  "settings.regions.title": "Regiones sin conexión",
  "settings.regions.subtitle": "Descarga una región de Geofabrik una vez y podrás generar cualquier zona suya sin conexión.",
  "settings.regions.downloaded": "Descargadas",
  "settings.regions.empty": "Todavía no hay ninguna región descargada.",
  "settings.regions.available": "Regiones a descargar",
  "settings.regions.loading": "Cargando el índice de Geofabrik…",
  "settings.regions.whenUncovered": "Cuando la zona no está descargada",
  "settings.regions.whenUncovered.ask": "Preguntar",
  "settings.regions.whenUncovered.askDesc": "Avisa con la región y su tamaño antes de bajar nada",
  "settings.regions.whenUncovered.auto": "Descargar automáticamente",
  "settings.regions.whenUncovered.autoDesc": "Baja la región que cubre la zona y genera",
  "settings.regions.whenUncovered.online": "Probar en línea",
  "settings.regions.whenUncovered.onlineDesc": "Intenta Overpass antes de ofrecer la descarga",

  "settings.advanced.title": "Avanzado",
  "settings.advanced.subtitle": "Ubicación de registros diarios, carpetas de trabajo e información del motor.",
  "settings.advanced.logs": "Registro de actividad",
  "settings.advanced.logs.hint": "Fichero del registro diario donde se anotan las fases de generación y red.",
  "settings.advanced.logs.open": "Abrir carpeta de registros",
  "settings.advanced.folders": "Carpetas de la aplicación",
  "settings.advanced.folder.config": "Configuración",
  "settings.advanced.folder.cache": "Caché actual",
  "settings.advanced.folder.ac": "Pistas de Assetto Corsa",
  "settings.advanced.folder.open": "Abrir",
  "settings.advanced.info": "Información del motor",
  "settings.advanced.version": "Versión",
  "settings.advanced.cores": "Núcleos lógicos",
  "settings.advanced.daemon": "Servidor local",
  "card.name.label": "Nombre del circuito / tramo",
  "card.name.use": "Usar sugerencia",
  "card.name.suggestion": "Sugerencia: {name}",
  "card.meta.title": "Ciudad, etiquetas y descripción",
  "card.meta.hint": "La ficha de Content Manager lleva la marca TerraCorsa igualmente",

  "share.copy": "Copiar código",
  "share.copy.title": "Copia el código de la pista actual para pasárselo a alguien",
  "share.copy.done": "Código copiado al portapapeles.",
  "share.copy.failed": "No se pudo copiar el código: {message}",
  "share.paste": "Pegar código",
  "share.paste.title": "Pega un código compartido y la app pone el modo y los puntos",
  "share.dialog.title": "Pegar código",
  "share.dialog.hint":
    "Pega el código que te han pasado: la app pone el modo, los puntos y el estilo que traiga.",
  "share.dialog.apply": "Aplicar",
  "share.dialog.cancel": "Cancelar",
  "share.applied":
    "Código aplicado: {mode} con {points} puntos. La ruta se ajusta ahora a la carretera.",
  "share.applied.free": "Código aplicado: Free Roam con la caja {bbox}.",
  "share.warning.circuitOpen":
    "El circuito del código no cerraba: el primer y el último punto estaban a {gap} m. Se ha cerrado con el primero.",
  "route.hook.track":
    "El punto {point} estaba en un camino; enganchado a la carretera más cercana, a {distance} m.",
  "route.hook.unpaved":
    "El punto {point} estaba en una vía sin asfaltar; enganchado a la carretera más cercana, a {distance} m.",
  "code.error.prefix": "El texto no es un código de TerraCorsa: debe empezar por «terracorsa:».",
  "code.error.version": "Versión del código no soportada: «{version}».",
  "code.error.mode": "Modo desconocido «{mode}»: se esperaba tramo, circuito o libre.",
  "code.error.payload": "Al modo del código le falta la barra y los puntos o la caja.",
  "code.error.points": "Faltan puntos para un {mode}: hay {found}.",
  "code.error.point": "Punto mal escrito «{point}»: se esperaba latitud,longitud.",
  "code.error.range": "Coordenada fuera de rango: {lat},{lon}.",
  "code.error.box": "Caja mal escrita «{box}»: se esperaba min_lat,min_lon,max_lat,max_lon.",
  "code.error.emptyBox": "La caja no tiene área: las esquinas están al revés.",
  "profile.title": "Carga del PC",
  "profile.low.name": "Tranquilo",
  "profile.low.hint": "Misma pista · El PC trabaja menos, tarda más",
  "profile.medium.name": "Equilibrado",
  "profile.medium.hint": "Misma pista · Carga y tiempo intermedios",
  "profile.fast.name": "A tope",
  "profile.fast.hint": "Misma pista · El PC a fondo, tarda menos",
  "code.error.profile": "Perfil desconocido «{profile}»: se esperaba tranquilo, equilibrado o a-tope.",
  "code.error.style": "Estilo desconocido «{style}»: se esperaba auto, carretera, mixto o urbano.",
} as const;

export type TextKey = keyof typeof es;

const en: Record<TextKey, string> = {
  ...APP_EN,
  "textures.title": "Photographic textures",
  "textures.hint":
    "CC0 photographs of asphalt, gravel, pavement, roof, concrete, grass and facades. They are downloaded once, one at a time, and kept in the cache: builds then use them offline.",
  "textures.state.downloaded": "{ready} of {total} downloaded",
  "textures.state.missing": "{missing} missing",
  "textures.state.downloading": "Downloading {done} of {total}",
  "textures.state.error": "Download failed",
  "textures.block.download": "Download",
  "textures.size": "{size} in total",
  "textures.size.partial": "{size} of {total}",
  "textures.size.cached": "{size} downloaded",
  "textures.size.none": "{size} to download",
  "textures.sources": "Sources: {sources} · {license}",
  "textures.download": "Download",
  "textures.remove": "Remove",
  "textures.retry": "Retry",
  "textures.auto": "Download them automatically on first run",
  "textures.asset.ready": "downloaded",
  "textures.asset.missing": "missing",
  "textures.error": "Could not download: {message}",
  "textures.queue": "{current} · {done} of {total}",
  "textures.queue.idle": "Preparing the download…",
  "textures.notice.running": "Downloading photographic textures in the background",
  "textures.notice.done": "Photographic textures ready",
  "textures.notice.missing":
    "Photographic textures are missing: those surfaces are generated in code.",
  "textures.notice.open": "Open Settings",
  "textures.notice.close": "Close",
  "textures.log.started": "Downloading photographic textures…",
  "textures.log.none": "The photographic textures are already downloaded.",
  "textures.log.removed": "Photographic textures removed ({size} freed).",
  "textures.log.failed": "Could not download the textures: {message}",
  "elevation.title": "No elevation data for this area",
  "elevation.subtitle": "Without real relief the track would come out flat",
  "elevation.message":
    "The “{provider}” provider could not serve the elevation model: {reason}",
  "elevation.flatHint":
    "If you generate flat, the ground will not be the real one; the track's README_TRACK.txt will say so.",
  "elevation.retry": "Retry",
  "elevation.flat": "Generate flat anyway",
  "elevation.cancel": "Cancel",
  "elevation.log.rejected": "No relief: the track is not generated until you decide.",
  "elevation.log.flat": "No relief: generating flat because you asked for it.",
  "ortho.unavailable": "Aerial photo unavailable ({detail}). Terrain with a generic colour.",
  "ortho.partial":
    "Aerial photo incomplete: {failed} of {total} tiles did not arrive. Those gaps stay grey.",
  "ortho.lowQuality":
    "Aerial photo in low quality: {low} of {total} tiles only arrived at 256 px per side.",
  "ortho.detail.http": "{provider}: error {status}",
  "ortho.detail.http.none": "{provider}: HTTP error",
  "ortho.detail.timeout": "{provider}: timed out",
  "ortho.detail.network": "{provider}: network error",
  "ortho.detail.not_image": "{provider}: the response was not an image",
  "ortho.attempts.one": "after 1 attempt",
  "ortho.attempts.many": "after {attempts} attempts",
  "ortho.retry": "Retry",
  "ortho.close": "Close",
  "ortho.log.retry": "Retrying the preview to recover the aerial photo…",
  "ortho.retry.asking": "Asking again only for the tiles that are missing…",
  "ortho.retry.recovered":
    "Aerial photo up to date: {recovered} tiles recovered, without rebuilding the scene.",
  "ortho.retry.noMaterial":
    "Aerial photo up to date: {recovered} tiles recovered; reopen the preview to see them on the terrain material.",
  "ortho.retry.nothing": "No tile could be recovered: the provider still will not serve it.",
  "ortho.retry.failed": "Could not refresh the aerial photo without rebuilding: {message}",
  "log.path.button": "Path",
  "log.path.button.copied": "Copied",
  "log.path.title": "Copies the path of the log kept on disk",
  "log.path.copied": "Log saved at {path} (path copied).",
  "log.path.failed": "Could not copy the log path: {message}. Path: {path}",
  "log.path.error": "Could not get the log path: {message}",
  "log.clear.button": "Clear",
  "log.clear.button.done": "Cleared",
  "log.clear.title":
    "Clears the list shown here; the journal kept on disk is preserved",
  "stage.title": "Find stages",
  "stage.hint":
    "Draw a box and ask for the stage you want: surface, length, corners, relief and villages. The more filters you set, the closer it fits; with none it proposes variety.",
  "stage.surface": "Surface",
  "stage.surface.any": "Any",
  "stage.surface.asphalt": "Asphalt",
  "stage.surface.dirt": "Dirt",
  "stage.surface.mixed": "Mixed",
  "stage.length": "Length",
  "stage.length.any": "Any",
  "stage.length.value": "{min}–{max} km",
  "stage.length.approx": "≈{km} km",
  "stage.length.hint": "Move the controls to ask for a range; «Any» removes it.",
  "stage.length.min": "Minimum length in kilometres",
  "stage.length.max": "Maximum length in kilometres",
  "stage.corners": "Corners",
  "stage.corners.any": "Any",
  "stage.corners.fast": "Fast",
  "stage.corners.medium": "Medium",
  "stage.corners.twisty": "Twisty",
  "stage.relief": "Relief",
  "stage.relief.any": "Any",
  "stage.relief.flat": "Flat",
  "stage.relief.medium": "Medium",
  "stage.relief.mountain": "Mountain",
  "stage.villages": "Villages",
  "stage.villages.any": "Any",
  "stage.villages.avoid": "Avoid",
  "stage.villages.allow": "Allow",
  "stage.search": "Find stages",
  "stage.searching": "Finding stages…",
  "stage.empty":
    "No stage fits those filters in this box. Widen the area or drop a filter.",
  "stage.failed": "The stage search failed: {message}",
  "stage.result.title": "Stage {n}",
  "stage.tooltip": "Stage {id} · {km} km · {asphalt} % asphalt",
  "stage.result.use": "Use this stage",
  "stage.result.ficha":
    "{km} km · {asphalt} % asphalt / {dirt} % dirt · {curves} corners/km · {ascent} m climb · max slope {slope}% · {villages} village crossings · {width} m wide",
  "stage.log.found": "Stage search: {n} candidates in {ms} ms.",
  "stage.log.none": "Stage search: none fits the filters in this box.",
  "stage.log.selected":
    "Stage {n} chosen: {km} km and {asphalt} % asphalt. It is the A-B route now.",
  "stage.log.code": "Stage code: {code}",
  "stage.log.error": "The stage search failed: {message}",
  "zone.custom": "Custom zone",
  "map.mode.rally": "Rally A-B",
  "map.mode.circuit": "Circuit",
  "map.mode.freeroam": "Free Roam",
  "map.wp.summary": "{count} points · {mode}{km} · Ctrl+Z undoes · Ctrl+Y redoes",
  "map.wp.km": " · ~{km} km",
  "map.wp.empty": "No manual points · Use Auto-trace or click on the map.",
  "map.log.point": "Point #{n} set at ({lat}, {lon}); the box was adjusted for it.",
  "map.log.start": "Start (A) set at ({lat}, {lon}). Now click the finish (B).",
  "map.log.centered": "Zone centred on ({lat}, {lon}) with a 2.5x2.5 km box.",
  "map.log.moved": "Point {n} moved to ({lat}, {lon}).",
  "map.log.deleted": "Point {n} of {total} deleted; the route is snapped again.",
  "map.log.inserted": "Point inserted between {before} and {after}.",
  "map.log.undo": "Last map action undone (Ctrl+Z).",
  "map.log.undo.none": "There is nothing left to undo on the map.",
  "map.log.redo": "Last map action redone (Ctrl+Y).",
  "map.log.redo.none": "There is nothing to redo on the map.",
  "map.menu.point": "Point {n} · {lat}, {lon}",
  "map.menu.delete": "Delete this point",
  "map.menu.segment": "Leg {from} → {to}",
  "map.menu.insert": "Insert point here",
  "map.menu.undo": "Undo last change (Ctrl+Z)",
  "map.menu.redo": "Redo last change (Ctrl+Y)",
  "map.redo": "Redo (Ctrl+Y)",
  "map.redo.title": "Redo the last change to the box or the route (Ctrl+Y)",
  "estimate.breakdown": "~{calc} s of work + ~{network} s of download ({sources})",
  "estimate.breakdown.local": "~{calc} s of work · the data is already in the cache",
  "estimate.breakdown.download": "~{calc} s of work + ~{network} s of download",
  "estimate.ortho.tiles": "{n} tiles",
  "estimate.elevation.tiles": "{n} DEM tiles",
  "elevation.fallback.global":
    "Backup relief: {provider} did not answer ({reason}). The global relief is used instead, with cells of about {cell} m; peaks come out smoothed.",
  "elevation.fallback.other":
    "Backup relief: {provider} did not answer ({reason}). {source} is used instead, with cells of about {cell} m.",
  "estimate.ram.tight": "{free} GB of memory are free and about {need} GB are needed: close other programs or pick a smaller area.",
  "estimate.region.missing": "No downloaded region: the download will use Overpass.",
  "estimate.region.download": "Download region",
  "estimate.region.downloadNamed": "Download {region}",
  "regions.rechunk.hint":
    "It was chunked with an older filter: it may be missing data the current query keeps.",
  "regions.rechunk.action": "Re-chunk",
  "regions.rechunk.started": "Re-chunking {name}…",
  "regions.rechunk.running":
    "Chunking {name} again with the current filter; the list refreshes when it finishes.",
  "regions.rechunk.failed": "Could not re-chunk: {message}",
  "regions.coverage.downloaded": "Downloaded data: {names}{date}",
  "regions.coverage.date": ", data from {date}",
  "regions.coverage.missing": "This area is not downloaded ({regions})",
  "regions.coverage.missingMany":
    "This area crosses {count} regions that are not downloaded: {regions}",
  "regions.coverage.none": "This area is not in any Geofabrik region",
  "regions.dialog.title": "This area is not downloaded",
  "regions.dialog.subtitle": "Without OSM data the track cannot be generated",
  "regions.dialog.body": "This area is in {regions}. Download it?",
  "regions.dialog.bodyMany":
    "This area spans {count} regions: {regions}. Download them?",
  "regions.dialog.none.title": "No OSM data for this area",
  "regions.dialog.none.subtitle": "No downloaded region covers the chosen area",
  "regions.download.one": "Download",
  "regions.download.many": "Download regions",
  "regions.download.settings": "Open settings",
  "regions.log.queued": "Region queued: {name}",
  "route.snap.missing": "There is no road data to snap the A-B route.",
  "route.snap.failed": "Could not snap the A-B route to a road: {message}",
  "route.uturn.log":
    "Deliberate U-turn at point {point} ({lat}, {lon}): the waypoint order requires turning back and it is not trimmed.",
  "road.kind.motorway": "motorway",
  "road.kind.primary": "primary road",
  "road.kind.secondary": "road",
  "road.kind.tertiary": "local road",
  "road.kind.residential": "street",
  "road.kind.unclassified": "unclassified road",
  "road.kind.track": "track",
  "road.kind.raceway": "raceway",
  "road.kind.footway": "footpath",
  "osm.missing.log": "No OSM data for this area.",
  "viewer.input.keyboard": "Keyboard and mouse",
  "viewer.input.gamepad": "Gamepad: {name}",
  "viewer.input.wheel": "Wheel: {name}",
  "viewer.input.wheelUncalibrated": "Wheel not calibrated: {name}",
  "viewer.input.none": "No gamepad connected",
  "viewer.input.calibrate": "Calibrate wheel",
  "viewer.street.hud":
    "ON FOOT ({height} m){road} · Alt: {alt} m{route} · WASD: walk · E/Q: height",
  "viewer.street.live": "ON FOOT · {road} · {height} m above the ground · Alt: {alt} m{route}",
  "viewer.street.progress": "Stage progress",
  "viewer.street.back": "Aerial view (Esc)",
  "viewer.street.backTitle":
    "Goes back to the aerial orbit from the same position, looking the same way",
  "viewer.street.landed":
    "On foot at ({x} m, {z} m) · WASD to walk · Esc goes back to the aerial view",
  "viewer.street.landedLog":
    "Drop here: on foot at ({x} m, {z} m), at {alt} m altitude, at eye height.",
  "viewer.street.backAerial": "Aerial view at {alt} m altitude · Drag left: orbit",
  "viewer.street.backAerialLog":
    "Back to the aerial orbit at {alt} m without moving the camera.",
  "viewer.street.turned": "View turned 180 degrees.",
  "viewer.road.main": "Main route",
  "viewer.aerial.telemetry": "Aerial · Buildings {buildings} · Trees {trees}",
  "viewer.input.deadzone": "Dead zone",
  "viewer.input.sensitivity": "Sensitivity",
  "viewer.input.moveSpeed": "Camera speed (WASD)",
  "viewer.input.mouseSensitivity": "Mouse sensitivity",
  "viewer.controls.title": "3D & Camera Controls",
  "viewer.input.calibrated": "Calibration saved",
  "viewer.input.uncalibrated": "Calibrate the wheel to drive with it",
  "viewer.orbital.hud":
    "AERIAL VIEW · Drag left: orbit · drag right: pan · wheel: zoom · double click: zoom in · right click: drop here",
  "viewer.drop.here": "Drop here",
  "viewer.drop.title":
    "Lowers the camera to eye height at the centre of the view; with the right button, at the point you choose",
  "viewer.drop.needsPreview": "Generate the 3D preview first to use Drop here.",
  "viewer.drop.noTerrain": "There is no terrain there: pick a point in the scene.",
  "viewer.controls.cheat3d":
    "Mouse: left orbits · right pans · wheel zooms · double click zooms in · right click: drop here · WASD: move · Shift: fast · E/Q or space/ctrl: height · Esc: aerial view",
  "viewer.calib.title": "Wheel calibration",
  "viewer.calib.intro":
    "Connect the wheel, release the controls and press Start. If the browser cannot see it yet, press a button on the wheel.",
  "viewer.calib.start": "Start",
  "viewer.calib.steerLeft": "Turn the wheel fully to the left.",
  "viewer.calib.steerRight": "Turn the wheel fully to the right.",
  "viewer.calib.throttle": "Press the throttle all the way down.",
  "viewer.calib.brake": "Press the brake all the way down.",
  "viewer.calib.hold": "Hold it there and press Next.",
  "viewer.calib.next": "Next",
  "viewer.calib.cancel": "Cancel",
  "viewer.calib.close": "Close",
  "viewer.calib.retry": "Repeat",
  "viewer.calib.waiting": "Waiting for the wheel…",
  "viewer.calib.step": "Step {current} of {total}",
  "viewer.calib.done": "Calibrated: wheel axis {steer}, throttle axis {throttle}, brake axis {brake}.",
  "viewer.calib.failed": "Could not calibrate: {reason}",
  "viewer.calib.reason.noMovement": "no axis moved",
  "viewer.calib.reason.sameAxis": "the throttle or the brake shares an axis with the wheel",
  "viewer.fps": "{fps} fps · {calls} draws · {triangles} tri · {ms} ms CPU",
  "viewer.perf.street":
    "On foot: {calls} draws and {triangles} triangles per frame, {ms} ms CPU; shadows off, buffer at {pixelRatio}x and fog at {far} m.",
  "viewer.street.help":
    "WASD or arrows to walk · Shift to go fast · drag or right stick to look · wheel: zoom (field of view) · E/Q or space/ctrl to go up and down · R: turn 180° · Esc: back to the aerial view.",
  "search.coords.box": "Coordinates {s}, {w} → {n}, {e}",
  "search.coords.point": "Coordinates {lat}, {lon}",

  "settings.title": "Settings",
  "settings.subtitle": "Preferences, terrain quality, cache, regions and diagnostics",
  "settings.close": "Close settings",
  "settings.nav.general": "General",
  "settings.nav.quality": "Quality",
  "settings.nav.cache": "Cache & Data",
  "settings.nav.regions": "Offline Regions",
  "settings.nav.advanced": "Advanced",

  "settings.general.title": "General",
  "settings.general.subtitle": "Interface language, window style and background region updates.",
  "settings.general.language": "Interface language",
  "settings.general.language.hint": "Switches menus, settings and prompts immediately.",
  "settings.general.language.es": "Español",
  "settings.general.language.en": "English",
  "settings.general.windowControls": "Window controls",
  "settings.general.windowControls.hint": "Choose which side of the titlebar shows minimize, maximize and close buttons.",
  "settings.general.windowControls.flow": "Flow (Right)",
  "settings.general.windowControls.cupertino": "Cupertino (Left)",
  "settings.general.updatePeriod": "Region updates",
  "settings.general.updatePeriod.never": "Never",
  "settings.general.updatePeriod.weekly": "Weekly",
  "settings.general.updatePeriod.monthly": "Monthly",
  "settings.general.updatePeriod.hint": "Checked in the background at most once a day.",

  "settings.quality.title": "Quality",
  "settings.quality.subtitle": "Detail level for previews and exports. Default values preserve existing behaviour.",
  "settings.quality.photo": "Near-route photo resolution",
  "settings.quality.photo.normal": "Normal (level 16 · ~0.45 m/px)",
  "settings.quality.photo.high": "High (level 17 · ~0.22 m/px)",
  "settings.quality.photo.soon": "Coming soon",
  "settings.quality.photo.hint": "High mode will fetch ~0.22 m/px aerial imagery in a 30 m corridor strip along the road. Estimated extra cost when enabled: {extra}.",
  "settings.quality.trees": "Tree density",
  "settings.quality.trees.low": "Low (0.5×)",
  "settings.quality.trees.normal": "Normal (1.0×)",
  "settings.quality.trees.high": "High (2.0×)",
  "settings.quality.trees.hint": "Scales forest and roadside tree placement budgets and spacing.",
  "settings.quality.horizon": "Horizon radius",
  "settings.quality.horizon.1": "1 km",
  "settings.quality.horizon.3": "3 km",
  "settings.quality.horizon.5": "5 km",
  "settings.quality.horizon.8": "8 km",
  "settings.quality.horizon.12": "12 km",
  "settings.quality.horizon.hint": "Distance of the outer terrain relief and aerial photo ring around the corridor.",
  "settings.quality.official": "Complete with the official road network (IGN, Spain)",
  "settings.quality.official.hint": "Adds lanes and surface where OpenStreetMap does not carry them. The first time in each area takes longer.",
  "settings.quality.catastro": "Fill buildings from the Catastro",
  "settings.quality.catastro.hint": "Adds the houses OpenStreetMap does not have, with their footprint and floors. The first time in each area takes longer; afterwards it comes from the cache.",
  "settings.quality.surfaceCore": "New surface (experimental): ground and road in a single mesh",
  "settings.quality.surfaceCore.hint": "Replaces separate ground and road meshes with a single continuous mesh per tile. On by default; turn off to compare against the classic surface.",

  "settings.cache.title": "Cache & Data",
  "settings.cache.subtitle": "Disk space used by downloaded data, size limit, folder location and textures.",
  "settings.cache.usage": "Current usage",
  "settings.cache.part.regions": "Regions",
  "settings.cache.part.elevation": "Elevation",
  "settings.cache.part.ortho": "Aerial photos",
  "settings.cache.part.overpass": "Overpass",
  "settings.cache.part.textures": "Textures",
  "settings.cache.clear": "Clear",
  "settings.cache.clearConfirm": "Confirm?",
  "settings.cache.clearCancel": "Cancel",
  "settings.cache.limit": "Automatic cache limit",
  "settings.cache.limit.none": "Unlimited",
  "settings.cache.limit.2gb": "2 GB",
  "settings.cache.limit.5gb": "5 GB",
  "settings.cache.limit.10gb": "10 GB",
  "settings.cache.limit.25gb": "25 GB",
  "settings.cache.limit.hint": "When exceeded, the oldest aerial photos and elevation tiles are pruned first. Downloaded regions are never removed automatically.",
  "settings.cache.path": "Cache folder",
  "settings.cache.path.placeholder": "/path/to/terracorsa-cache",
  "settings.cache.path.open": "Open folder",
  "settings.cache.path.apply": "Save path",
  "settings.cache.path.reset": "Reset",
  "settings.cache.path.warning": "Changing this path does not move or delete previous data: existing files stay where they were. Takes effect on next restart.",
  "settings.cache.path.saved": "Path saved. Applies on next restart; previous data stays in the original folder.",
  "settings.cache.saveToggles": "What to keep in cache",
  "settings.cache.saveOrtho": "Cache aerial photos on disk",
  "settings.cache.saveElevation": "Cache elevation tiles on disk",
  "settings.cache.saveToggles.hint": "When disabled, that data is fetched fresh on every generation.",

  "settings.regions.title": "Offline Regions",
  "settings.regions.subtitle": "Download a Geofabrik region once to generate any track inside it offline.",
  "settings.regions.downloaded": "Downloaded",
  "settings.regions.empty": "No regions downloaded yet.",
  "settings.regions.available": "Available regions",
  "settings.regions.loading": "Loading Geofabrik index…",
  "settings.regions.whenUncovered": "When area is not downloaded",
  "settings.regions.whenUncovered.ask": "Ask",
  "settings.regions.whenUncovered.askDesc": "Prompt with the covering region and size before downloading",
  "settings.regions.whenUncovered.auto": "Download automatically",
  "settings.regions.whenUncovered.autoDesc": "Fetch the covering region and generate",
  "settings.regions.whenUncovered.online": "Try online",
  "settings.regions.whenUncovered.onlineDesc": "Try Overpass before offering a region download",

  "settings.advanced.title": "Advanced",
  "settings.advanced.subtitle": "Daily activity log location, application folders and engine details.",
  "settings.advanced.logs": "Activity journal",
  "settings.advanced.logs.hint": "Daily log file where build stages and network transfers are recorded.",
  "settings.advanced.logs.open": "Open logs folder",
  "settings.advanced.folders": "Application folders",
  "settings.advanced.folder.config": "Settings",
  "settings.advanced.folder.cache": "Active cache",
  "settings.advanced.folder.ac": "Assetto Corsa tracks",
  "settings.advanced.folder.open": "Open",
  "settings.advanced.info": "Engine information",
  "settings.advanced.version": "Version",
  "settings.advanced.cores": "Logical cores",
  "settings.advanced.daemon": "Local server",
  "card.name.label": "Circuit / stage name",
  "card.name.use": "Use suggestion",
  "card.name.suggestion": "Suggestion: {name}",
  "card.meta.title": "City, tags and description",
  "card.meta.hint": "The Content Manager card carries the TerraCorsa credit either way",

  "share.copy": "Copy code",
  "share.copy.title": "Copy the code of the track on screen to send it to someone",
  "share.copy.done": "Code copied to the clipboard.",
  "share.copy.failed": "The code could not be copied: {message}",
  "share.paste": "Paste code",
  "share.paste.title": "Paste a shared code and the app sets the mode and the points",
  "share.dialog.title": "Paste code",
  "share.dialog.hint":
    "Paste the code you were sent: the app sets the mode, the points and the style it carries.",
  "share.dialog.apply": "Apply",
  "share.dialog.cancel": "Cancel",
  "share.applied":
    "Code applied: {mode} with {points} points. The route is being snapped to the road.",
  "share.applied.free": "Code applied: Free Roam with the box {bbox}.",
  "share.warning.circuitOpen":
    "The circuit in the code did not close: the first and last point were {gap} m apart. It has been closed with the first.",
  "route.hook.track":
    "Point {point} was on a track; attached to the nearest road, {distance} m away.",
  "route.hook.unpaved":
    "Point {point} was on an unpaved way; attached to the nearest road, {distance} m away.",
  "code.error.prefix": "This text is not a TerraCorsa code: it has to start with \"terracorsa:\".",
  "code.error.version": "Unsupported code version: \"{version}\".",
  "code.error.mode": "Unknown mode \"{mode}\": expected tramo, circuito or libre.",
  "code.error.payload": "The code mode is missing the slash and the points or the box.",
  "code.error.points": "Not enough points for a {mode}: {found} given.",
  "code.error.point": "Malformed point \"{point}\": expected latitude,longitude.",
  "code.error.range": "Coordinate out of range: {lat},{lon}.",
  "code.error.box": "Malformed box \"{box}\": expected min_lat,min_lon,max_lat,max_lon.",
  "code.error.emptyBox": "The box has no area: its corners are the wrong way round.",
  "profile.title": "Computer load",
  "profile.low.name": "Quiet",
  "profile.low.hint": "Same track · Lighter on the PC, takes longer",
  "profile.medium.name": "Balanced",
  "profile.medium.hint": "Same track · Medium load and time",
  "profile.fast.name": "Full power",
  "profile.fast.hint": "Same track · PC flat out, finishes sooner",
  "code.error.profile": "Unknown profile \"{profile}\": expected quiet, balanced or full (low, medium, fast).",
  "code.error.style": "Unknown style \"{style}\": expected auto, carretera, mixto or urbano.",
} as const;

const DICTIONARIES: Record<Lang, Record<TextKey, string>> = { es, en };

let lang: Lang = detectLang();

export function detectLang(): Lang {
  const raw = (navigator.language || "es").toLowerCase();
  return raw.startsWith("es") ? "es" : "en";
}

export function currentLang(): Lang {
  return lang;
}

/** Overrides the language (the tests and the settings panel use it). */
export function setLang(next: Lang): void {
  lang = next;
}

/** A text the engine wrote in Spanish, in the language of the interface. */
export function fromServer(text: string): string {
  return lang === "en" ? serverTextInEnglish(text) : text;
}

/** Placeholders that carry text written by the engine, not names nor numbers. */
const SERVER_PARAMS = new Set(["message", "reason", "provider", "current"]);

export function t(key: TextKey, params: Record<string, string | number> = {}): string {
  const template = DICTIONARIES[lang][key] ?? es[key] ?? key;
  return template.replace(/\{(\w+)\}/g, (whole, name: string) => {
    if (!(name in params)) return whole;
    const value = String(params[name]);
    return SERVER_PARAMS.has(name) ? fromServer(value) : value;
  });
}

/** Both dictionaries, for the test that keeps them complete. */
export function dictionary(of: Lang): Record<string, string> {
  return DICTIONARIES[of];
}

const langListeners: (() => void)[] = [];

/** Registers what has to be drawn again when the user changes the language. */
export function onLangChange(listener: () => void): void {
  langListeners.push(listener);
}

/** Changes the language of the page on screen, the fixed markup and the drawn parts. */
export function switchLang(next: Lang): void {
  setLang(next);
  applyTranslations(document);
  for (const listener of langListeners) listener();
}

/**
 * Writes a dictionary text in a node and leaves its key there, so a later change of language
 * translates what the node says now and not what the page was served with.
 */
export function setText(
  node: HTMLElement | null,
  key: TextKey,
  params?: Record<string, string | number>
): void {
  if (!node) return;
  node.textContent = t(key, params);
  node.dataset.i18n = key;
  if (params) node.dataset.i18nParams = JSON.stringify(params);
  else delete node.dataset.i18nParams;
}

/** Writes a text that is not in the dictionary (a path, a name, a number). */
export function setPlainText(node: HTMLElement | null, text: string): void {
  if (!node) return;
  node.textContent = text;
  delete node.dataset.i18n;
  delete node.dataset.i18nParams;
}

/** `title` and `aria-label` of a control, with their key left in the node. */
export function setTitle(node: HTMLElement | null, key: TextKey): void {
  if (!node) return;
  node.dataset.i18nTitle = key;
  node.title = t(key);
  if (node.hasAttribute("aria-label") && !node.dataset.i18nAria) {
    node.setAttribute("aria-label", t(key));
  }
}

/** Replaces the text of a node but keeps its child elements (an icon, a second line). */
function writeOwnText(node: HTMLElement, text: string): void {
  if (node.childElementCount > 0) {
    for (const child of Array.from(node.childNodes)) {
      if (child.nodeType === 3 && child.textContent?.trim()) {
        child.textContent = text;
        return;
      }
    }
  }
  node.textContent = text;
}

/**
 * Translates the static markup that opts in with `data-i18n`, `data-i18n-title`,
 * `data-i18n-aria` or `data-i18n-placeholder`. A control whose `aria-label` says the same as its
 * `title` only needs the title key. The viewer calls it after creating its controls.
 */
export function applyTranslations(root: ParentNode = document): void {
  if (root === document) document.documentElement.lang = lang;
  root.querySelectorAll<HTMLElement>("[data-i18n]").forEach((node) => {
    const params = node.dataset.i18nParams;
    writeOwnText(
      node,
      t(node.dataset.i18n as TextKey, params ? JSON.parse(params) : undefined)
    );
  });
  root.querySelectorAll<HTMLElement>("[data-i18n-title]").forEach((node) => {
    setTitle(node, node.dataset.i18nTitle as TextKey);
  });
  root.querySelectorAll<HTMLElement>("[data-i18n-aria]").forEach((node) => {
    node.setAttribute("aria-label", t(node.dataset.i18nAria as TextKey));
  });
  root.querySelectorAll<HTMLElement>("[data-i18n-placeholder]").forEach((node) => {
    node.setAttribute("placeholder", t(node.dataset.i18nPlaceholder as TextKey));
  });
}

export function formatBytes(bytes: number): string {
  if (!Number.isFinite(bytes) || bytes <= 0) return "0 MB";
  const mib = bytes / 1_048_576;
  const formatter = new Intl.NumberFormat(lang === "es" ? "es-ES" : "en-GB", {
    maximumFractionDigits: mib < 10 ? 1 : 0,
    minimumFractionDigits: 0,
  });
  if (mib >= 1024) return `${formatter.format(mib / 1024)} GB`;
  return `${formatter.format(mib)} MB`;
}
