# Los datos de juego de una pista de Assetto Corsa

Qué ficheros lee el juego (y Custom Shaders Patch) además de los `.kn5`, qué valores son los
habituales, qué se comprueba en `terracorsa audit <carpeta> --data` y qué decidimos generar. Todo lo
que sigue se contrastó con la documentación del parche y midiendo las pistas que ya están instaladas
en el equipo (58 carpetas con su `data/` sin empaquetar, 270 tarjetas `ui_track.json`).

## Fuentes

- Custom Shaders Patch, wiki de `acc-extension-config`:
  - *Tracks – Surface tweaks* (`_EXT_SURFACE_TYPE`, `_EXT_SURFACE_TYPE_MODIFIER`, perlin):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Tracks-%E2%80%93-Surface-tweaks>
  - *Tracks – Grass FX* (`GRASS_MATERIALS`, `OCCLUDING_MATERIALS`, máscaras, formas):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Tracks-%E2%80%93-Grass-FX>
  - *Tracks – RainFX* (`PUDDLES_MATERIALS`, `SOAKING_MATERIALS`, `SMOOTH_MATERIALS`,
    `ROUGH_MATERIALS`, `LINES_MATERIALS`):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Tracks-%E2%80%93-RainFX>
  - *Tracks – General options* (secciones `[BASIC]`, `[WIND]`, `[VAO]`):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Tracks-%E2%80%93-General-options>
  - *Tracks – Lights* (`[LIGHT_n]`, `[LIGHT_SERIES_n]`):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Tracks-%E2%80%93-Lights>
  - *Other Things – Custom AI* (`[_EXTRA_PERMISSIONS]`):
    <https://github.com/ac-custom-shaders-patch/acc-extension-config/wiki/Other-Things-%E2%80%93-Custom-AI>
- *Content Updates Panel, CSP/Tracks/Enabling extended physics* (`WAV_PITCH=extended-0`):
  <https://cup.acstuff.club/docs/csp/tracks/enabling-extended-physics>
- Formato binario del `.ai` (versión 7, campos por desplazamiento): AcTools, `AcTools/AiFile/*.cs`,
  ya documentado campo a campo en `crates/ac-formats/src/ai.rs`.
- Medición sobre la instalación local del juego, sin copiar ningún contenido: valores de
  `data/surfaces.ini` de 58 pistas, claves de `data/cameras*.ini`, `data/map.ini`,
  `ui/ui_track.json` y los muñecos `AC_*` de sus `.kn5` leídos con el lector de este repositorio.

## `data/surfaces.ini`

Cada bloque `[SURFACE_n]` describe una superficie física. Una malla se une a un bloque por su
nombre: dígitos iniciales + la clave hasta el primer `_` (`1ROAD_main_3` → `ROAD`). `WALL` es la
excepción: **no** se declara, y precisamente por eso el juego trata `1WALL_*` como muro sólido; si se
declara, cada muro pasa a ser suelo pisable y el coche se sube a las biondas.

Claves que lee el juego: `KEY`, `FRICTION`, `DAMPING`, `WAV`, `WAV_PITCH`, `FF_EFFECT`,
`DIRT_ADDITIVE`, `IS_VALID_TRACK`, `BLACK_FLAG_TIME`, `SIN_HEIGHT`, `SIN_LENGTH`, `IS_PITLANE`,
`VIBRATION_GAIN`, `VIBRATION_LENGTH`. El parche añade `_EXT_SURFACE_TYPE`,
`_EXT_SURFACE_TYPE_MODIFIER` y los `_EXT_PERLIN_*`.

Valores medidos en las pistas instaladas (p10 / mediana / p90):

| KEY | FRICTION | DAMPING | IS_VALID_TRACK | DIRT_ADDITIVE | SIN_HEIGHT | SIN_LENGTH |
|---|---|---|---|---|---|---|
| ROAD | 0,98 / 0,98 / 1,00 | 0 / 0 / 0 | 1 | 0 | 0..0,01 | 0 |
| PITLANE | 0,95 / 0,96 / 0,97 | 0 | 1 | 0 | 0 | 0 |
| KERB | 0,92 / 0,94 / 0,97 | 0 | 1 | 0 | 0..0,012 | 0..0,35 |
| GRASS | 0,60 / 0,62 / 0,90 | 0 / 0,02 / 0,05 | 0 | 0,36 / 0,40 / 1,00 | 0,009 / 0,030 / 0,040 | 0,45 / 1,20 / 1,60 |
| GRAVEL | 0,68 / 0,70 / 0,80 | 0,036 / 0,060 / 0,14 | 0..1 | 0,75 | 0,020 / 0,030 / 0,050 | 0,46 / 0,80 / 1,00 |
| SAND | 0,52 / 0,55 / 0,80 | 0,10 / 0,20 / 0,35 | 0 | 0,70 | 0,030 / 0,040 / 0,050 | 0,50 / 1,50 / 1,50 |
| DIRT | 0,72 / 0,76 / 0,76 | 0,037 / 0,040 / 0,08 | 1 | 0,60 | 0,020 | 0,90 |
| WATER | 0,34 / 0,35 / 0,35 | 0,65 | 0 | 0 | 0 | 0 |
| SNOW | 0,47 / 0,48 / 0,48 | 0,18 | 1 | 0,50 | 0,030 | 1,10 |

Lo que generamos (y por qué):

- `ROAD` 0,98 y `DAMPING` 0. El asfalto es la referencia; el asfalto no amortigua.
- `GRASS` 0,72 / 0,02 / `IS_VALID_TRACK=0`. Hierba que frena sin convertirse en hielo (nunca por
  debajo de 0,60, que es donde el coche ya no vuelve a la calzada) ni en pegamento (por encima de
  0,90 el coche se queda clavado y la vuelta no se invalida si no se pone el flag a 0).
- `GRAVEL`, `DIRT`, `LOOSE`, `SAND` dentro de las bandas de la tabla, con `DAMPING` bajo: con
  amortiguamiento alto la suspensión se endurece en cada rodera.
- `SIN_HEIGHT`/`SIN_LENGTH` son el bache senoidal que **añade la física** encima de la malla. Como
  los badenes de esta pista ya están en la geometría (y `audit` los mide), el asfalto va a cero y
  solo las superficies sueltas llevan onda: si se pusiera en `ROAD`, el bache de la malla y el de
  la física se sumarían.
- `_EXT_SURFACE_TYPE` solo con familias documentadas: `GRASS`, `GRAVEL` (tierra y suelto), `SAND`,
  `SNOW` y `KERB`. El agua **no** tiene familia en el parche, así que no se declara.
- Solo se escriben los bloques que alguna malla nombra: un `SAND` que nada conduce es ruido en el
  fichero que el usuario lee y sube al foro.
- `WAV_PITCH=extended-0` únicamente cuando la pista activa física extendida (scripts de pista);
  sin esa marca la física propia no arranca, y un `.ini` con la marca pero sin
  `[_SCRIPTING_PHYSICS] ALLOW_TRACK_SCRIPTS=1` es una pista que el juego original no puede abrir.

## `ai/fast_lane.ai` y `ai/pit_lane.ai`

Cabecera `i32 version=7, point_count, lap_time, sample_count`; después `point_count` registros de 20
bytes (`x, y, z, distancia, id`) y otros tantos de 72 bytes con 18 `f32` en este orden: `speed`,
`gas`, `brake`, `lat_g`, `radius`, `side_left`, `side_right`, `camber`, `direction`, `normal`,
`length`, `forward`, `tag`, `grade`; cierra un `i32 has_grid`. El juego lee por desplazamiento, así
que el orden no es negociable.

- La línea se remuestrea a ~1 punto por metro: `calculateNormals` normaliza segmentos consecutivos y
  con dos puntos iguales o a menos de un decímetro saca ceros.
- `direction` es el rumbo del `forward` del mismo punto.
- `side_left`/`side_right` son las distancias al borde de la superficie **válida** por cada lado; el
  juego crea las líneas laterales del piloto donde acaba lo válido. En una carretera son los bordes
  de la calzada, no del arcén ni del talud: si mienten hacia arriba, la IA se sale por donde cree
  que hay asfalto.
- `speed` en m/s, `radius` en metros, `grade` como tangente del perfil longitudinal.

## `data/cameras.ini`

`[HEADER]` con `VERSION=3`, `CAMERA_COUNT` y `SET_NAME`, y un `[CAMERA_n]` por cámara con `NAME`,
`POSITION`, `FORWARD`, `UP`, `MIN_FOV`, `MAX_FOV`, `IN_POINT`, `OUT_POINT`, los `SHADOW_SPLIT*`, los
`NEAR_PLANE`/`FAR_PLANE`, la exposición y el `SPLINE*`. `IN_POINT` y `OUT_POINT` son la fracción
`0..1` del recorrido en la que actúa cada cámara: para que una repetición siga al coche toda la
vuelta, los intervalos tienen que cubrir `0..1` sin huecos (en las pistas medidas lo hacen, en
cualquier orden).

`UP` no es el "arriba del mundo": la matriz de vista sale de `FORWARD` y `UP`, y las cámaras de las
pistas del juego llevan los dos perpendiculares. Un `(0, 1, 0)` junto a un `FORWARD` que mira hacia
abajo deja la base torcida.

## `data/map.ini`, `map.png` y `ui/`

`[PARAMETERS]` con `WIDTH`, `HEIGHT`, `MARGIN`, `SCALE_FACTOR`, `X_OFFSET`, `Z_OFFSET`,
`DRAWING_SIZE` (y a veces `MAX_SIZE`). `map.png` es la imagen del minimapa y tiene que medir lo que
dice `WIDTH`/`HEIGHT`; la proyección es `píxel = (mundo + OFFSET) / SCALE_FACTOR`.

`data/sections.ini` es opcional (`[SECTION_n]` con `IN`, `OUT` y `TEXT`, fracciones del recorrido):
solo da nombre a los sectores del cronometraje.

`ui/ui_track.json` lleva `name`, `description`, `tags`, `geotags`, `country`, `city`, `length`,
`width`, `pitboxes`, `run`, `author`, `version`, `url`. En las 270 tarjetas medidas, `author` está
vacío en 178, `city` en 54 y `length` en 36: los campos imprescindibles son `name`, `length`,
`width`, `pitboxes` y `run`; el resto se avisa si falta pero no rompe nada. `run` es texto libre
(`clockwise`, `point to point`, `free roam`, `drift`...).

## Los muñecos `AC_*`

En el primer `.kn5`, como nodos *dummy* cuya matriz tiene la traslación en la última fila y el `+Z`
apuntando hacia donde mira el coche (comprobado contra los muñecos de las pistas instaladas: el eje
`Z` coincide con la dirección de la línea de IA, `|dot| = 1,00`).

- `AC_START_n`: parrilla de salida (modo carrera). `AC_PIT_n`: cajas de boxes (práctica y
  clasificación). `AC_HOTLAP_START_0`: salida de vuelta rápida.
- `AC_AB_START_L/R` y `AC_AB_FINISH_L/R`: el portal de salida y el de meta de un tramo
  punto a punto. Sin las dos parejas el cronómetro no arranca nunca. Las siete piezas
  (`AC_START_0`, `AC_PIT_0`, `AC_HOTLAP_START_0` y las dos parejas) son exactamente las que llevan
  los tramos de rally medidos.
- `AC_TIME_n_L/R`: portales de sector.

`L` es la mitad izquierda mirando en el sentido de la marcha. Un tramo deja el coche detrás del
portal de salida: si el muñeco de salida está pasado el portal, los primeros metros corren sin
cronómetro.

## `extension/ext_config.ini`

Secciones documentadas para una pista: `[BASIC]` (`SUPPORTS_WIND`, `RALLY_TRACK`, `PITBOXES`),
`[RAIN_FX]`, `[GRASS_FX]`, `[LIGHTING]`, `[WIND]`, `[VAO]`, `[KN5]`, `[SPECTATORS]`, más
`[LIGHT_n]`, `[LIGHT_SERIES_n]`, `[MATERIAL_ADJUSTMENT_n]`, `[MESH_ADJUSTMENT_n]` y `[CONDITION_n]`.

- `[RAIN_FX]`: el asfalto de la calzada va en `PUDDLES_MATERIALS` **y** en `SOAKING_MATERIALS`; los
  bordillos también en `PUDDLES_MATERIALS` (sí) pero no en `SMOOTH_MATERIALS` (que es para lo que no
  se oscurece con el agua); la hierba, la tierra y el arcén en `ROUGH_MATERIALS`; la pintura en
  `LINES_MATERIALS`.
- `[GRASS_FX]`: aquí **no** se escribe, y es una decisión, no un olvido. El parche sí tiene una
  forma de que la hierba no salga sobre la calzada (`OCCLUDING_MATERIALS`), pero funciona entre
  mallas: en esta pista la superficie donde nacería la hierba es la propia foto aérea, que cubre todo
  el tramo, y ninguna lista de oclusión distingue el arcén de la pradera de al lado. La máscara de
  color solo sabe de verde. Sin `[GRASS_FX]` no hay forma de que los matojos atraviesen el asfalto.
- `[LIGHT_n]`: `POSITION` o `MESH`/`MESHES`/`MATERIALS`, `DIRECTION` unitaria, `COLOR` con `r, g, b`
  y una intensidad opcional, `RANGE` positiva, `SPOT` en grados.

## Lo que comprueba `audit --data`

`terracorsa audit <carpeta> --data [--json]` abre la carpeta en solo lectura y recorre los `.kn5`
nodo a nodo (sin cargarlos en memoria). Reglas, con su identificador:

| Regla | Qué mira |
|---|---|
| `models/*` | `models.ini` existe, tiene `[MODEL_n]` completos, sus `FILE` están y el `LOD_OUT` va más allá del `LOD_IN` |
| `kn5/unreadable`, `kn5/no-road` | el árbol se puede recorrer y hay malla de asfalto |
| `surfaces/missing`, `surfaces/missing-key`, `surfaces/unknown-key` | el fichero y las 14 claves de cada bloque |
| `surfaces/range`, `surfaces/flag`, `surfaces/sin-pair` | rangos de los números y pares que se anulan |
| `surfaces/duplicate-key`, `surfaces/no-key` | claves repetidas o vacías |
| `surfaces/wall-declared` | `KEY=WALL` declarado (muros pisables) |
| `surfaces/grass-valid`, `surfaces/drivable-invalid`, `surfaces/pitlane-flag` | los flags de validez |
| `surfaces/wav-pitch` | `extended-*` con o sin física extendida |
| `surfaces/ext-type` | familias de CSP |
| `surfaces/used-but-undefined`, `surfaces/defined-but-unused` | mallas y tabla, en los dos sentidos |
| `ai/*` | distancias acumuladas, separación, velocidades, rumbo, lados |
| `ai/side-vs-road`, `ai/side-swapped`, `ai/side-under` | los lados medidos contra el borde real de la calzada |
| `cameras/*` | claves, `CAMERA_COUNT`, `MIN_FOV`/`MAX_FOV`, `FORWARD` unitaria, `UP` perpendicular |
| `cameras/coverage`, `cameras/gap` | los intervalos tapan `0..1` sin huecos |
| `cameras/spacing` | separación entre cámaras (`150..500 m`) |
| `cameras/aim`, `cameras/height`, `cameras/inside-ground` | la visual cruza la calzada; ni enterrada ni pegada al suelo de la malla de terreno |
| `map/*` | claves, tamaño del PNG contra `map.ini`, y que la ruta caiga dentro del lienzo |
| `ui/field`, `ui/optional-field`, `ui/pitboxes`, `ui/length`, `ui/geotags` | la tarjeta |
| `dummies/missing`, `dummies/off-road`, `dummies/height`, `dummies/gate-span`, `dummies/gate-sides`, `dummies/start-order`, `dummies/facing` | los muñecos `AC_*` |
| `csp/*` | secciones y claves documentadas, luces con posición, `LATITUDE`/`LONGITUDE` |

La calzada contra la que se miden los lados de la línea de IA, los muñecos y las cámaras es la unión
de las mallas drivables de todos los `.kn5` que carga `models.ini`: una pista exportada con un
fichero por celda guarda un trozo de firme en cada uno, y solo se mide entera leyéndolos juntos.

## Medición

Tramo real de 38,8 km ya exportado (carpeta ajena, solo lectura), tal como lo dejó el generador
anterior. 1165 comprobaciones en 20 s:

| | antes |
|---|---|
| errores | 2 |
| `surfaces/ext-type` | 1: `_EXT_SURFACE_TYPE=WATER`, que el parche no conoce |
| `cameras/up` | 1 (130 cámaras con la base torcida) |
| `surfaces/used-but-undefined` | 1: la superficie `POST` de los hitos de arista |
| `surfaces/defined-but-unused` | 6 bloques que ninguna malla conduce |
| `ai/direction-chord` | 1: un punto del final con el `forward` torcido |
| `ai/side-under` | 8 de 398 puntos con calzada más ancha que los lados declarados (bocas de cruce) |
| `ai/no-pit-lane` | sin `pit_lane.ai` |

Tramo sintético de 4,5 km generado con `demo` **después** de los arreglos: 321 comprobaciones,
0 errores y 4 avisos (card sin ciudad porque el usuario apagó los metadatos; un punto de 397 que
reclama 2,8 m de calzada que no hay en la boca de un cruce; 22 puntos con calzada más ancha de lo
que declaran los lados; y la ausencia de `pit_lane.ai`, que en un tramo no existe como tal).
