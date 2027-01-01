# Mobiliario y señalización de una carretera convencional

Este documento recoge las reglas que TerraCorsa aplica al mobiliario de la vía —hitos de arista,
paneles de curva, señales de advertencia, barreras de contención, placas de poblado y marcas de
borde— y la fuente de cada una. Cuando la norma no fija un número, o no la he podido leer como
texto, se dice y se explica qué se ha adoptado y por qué.

Solo trata carreteras convencionales de calzada única, con arcén, fuera de autovía, que es lo que
genera el programa.

## 1. Normas citadas

| Norma | Qué regula | Edición en vigor |
| --- | --- | --- |
| **Norma 8.1-IC**, *Señalización vertical* | señales de advertencia, paneles direccionales de curva, carteles de poblado | Orden FOM/534/2014 (BOE 5-4-2014) |
| **Norma 8.2-IC**, *Marcas viales* | líneas de borde y de eje | Orden de 16-7-1987 (BOE 4-8-1987, corrección BOE 29-9-1987) |
| **OC 309/90 C y E**, *Hitos de arista* | hitos de arista: forma, color, separación | Orden Circular DGC 15-1-1990, en vigor |
| **OC 35/2014** | sistemas de contención de vehículos (barreras) | 2-6-2014 |
| **RGC**, RD 1428/2003 (mod. RD 970/2020) | límites genéricos de velocidad | en vigor |

Dos aclaraciones que cuestan una búsqueda cada vez:

- **La Norma 8.2-IC no habla de hitos de arista.** Los hitos son balizamiento y están en la OC
  309/90. La 8.2-IC es de 1987: la revisión de 2014/2016 no existe, solo hubo un borrador en
  consulta en 2020.
- **TB-1 a TB-4 no son paneles de curva permanentes.** Son los paneles de obras de la Norma
  8.3-IC. No hay ninguna tabla que los relacione con el radio. Los paneles de curva permanentes
  son los de la 8.1-IC, dimensionados por caída de velocidad (§2 de este documento).

## 2. Hitos de arista (OC 309/90)

- Forma y color (tipo I, calzada única): sección en «A», lados iguales de 12 cm y ángulo en el
  vértice de 30°; **poste blanco de 1,05 m sobre el borde de la calzada**, enterrado al menos
  50 cm; **banda negra de 250 mm inclinada hacia el eje** de la carretera.
- Refractantes: en el **margen derecho** de cada sentido, rectángulo amarillo de 180 × 50 mm; en
  el **margen izquierdo**, dos círculos blancos de 60 mm separados 150 mm. Es lo que hace que los
  dos lados de la vía no se lean igual de noche.
- **Separación según el radio** (§5; la tabla está reproducida como Tabla 22 en el anejo de
  balizamiento de la DGC). El hito es además un contador de hectómetros: siempre hay uno en el
  cambio de hectómetro y entre medias van 1 a 9 hitos.

  | Radio de la curva (m) | Separación (m) | Hitos por hectómetro |
  | --- | --- | --- |
  | < 100 | 10 | 9 |
  | 100 – 150 | 12,5 | 7 |
  | 151 – 200 | 16,67 (≈ 16,7) | 5 |
  | 201 – 300 | 20 | 4 |
  | 301 – 500 | 25 | 3 |
  | 501 – 700 | 33,33 (≈ 33,3) | 2 |
  | > 700 (recta) | 50 | 1 |

- **En recta, 50 m.** Es el caso más frecuente y el que da el aire de carretera española.
- La transición a la recta se escalona **por hectómetros completos** (12,5 → 16,7 → 25 → 50), y
  entre dos curvas próximas se queda la solución con **más** hitos. El generador no escalona: pasa
  de la separación de la curva a 50 m en cuanto el radio supera el umbral, y aplica el tramo más
  corto en el lado interior.
- **Los dos márgenes**, enfrentados en la misma sección; con **R < 100 m, la mitad de los hitos en
  el lado interior**, que es donde el conductor ya ve la curva de cerca.
- No se pone hito donde hay **hito kilométrico**, y en las **cuñas de incorporación o salida** los
  hitos se sustituyen por captafaros de calzada.
- Sobre una **barrera el hito se atornilla a ella**; el generador no lo hace: donde hay bionda no
  pone hito. Se acepta como simplificación consciente (un poste dentro de una barrera no se ve
  desde el coche; lo que sí se ve es la barrera).
- **No he encontrado ninguna norma estatal que prohíba los hitos dentro de poblado.** La OC 309/90
  no lo dice y la OC 06/2023 se remite a ella. La práctica de proyecto sí los retira en travesía
  (hay farolas, aceras y pasos de peatones que ya balizan), y el generador los retira: se adopta
  como criterio de proyecto, no como obligación normativa.

## 3. Paneles direccionales de curva (Norma 8.1-IC, capítulo 8)

- Panel de **galones blancos sobre fondo azul oscuro**, galón a 45°.
- Tamaños (§8.5): largo **1,60 × 0,40 m** (4 galones), corto **0,80 × 0,40 m** (2 galones),
  mínimo **0,40 × 0,40 m** (1 galón).
- **Cuántos paneles no lo decide el radio, sino la caída de velocidad** ΔV = Va − V2 (§8.3):
  ΔV 15–30 km/h → balizamiento **simple**; 30–45 → **doble**; > 45 → **triple**;
  **ΔV < 15 km/h → ni balizamiento ni P-13**. El generador no calcula V2 por peralte: usa el radio
  como sustituto y lo documenta (§6).
- **Separación entre paneles** (§8.5): d ≈ **R/10**, acotada entre **6 y 40 m**; con paneles de un
  galón, d ≈ R/15 acotada entre 4 y 10 m. El conductor tiene que ver **3 a 5 paneles** a la vez.
- **Cuántos paneles** salen de la separación y del arco: uno al principio del arco y luego uno cada
  d, `arco/d + 1` (marcado como derivación propia: la norma fija la separación, no una cuenta). El
  último panel cierra la batería en el último metro del arco y no hasta una separación antes: un
  arco que se queda sin panel en la salida deja al conductor sin la referencia justo cuando la
  curva se abre. Un arco corto respecto de d lleva igualmente **tres** paneles repartidos por el
  arco, separados nunca menos de 6 m, porque si no el conductor no llega a ver la batería; un arco
  por debajo de 12 m es un quiebro de la polilínea y no lleva ninguno.
- **Un arco, una batería**: si la curvatura de una misma curva afloja en medio y la línea la mide
  como dos tramos del mismo sentido separados por menos de 40 m, los paneles corren por los dos:
  el conductor sigue dentro de la misma curva y no tiene que cruzar un tramo sin panel entre las dos
  mitades.
- **Un panel no se mueve de su estación.** La batería se lee como una serie a `R/10`, así que el
  panel se queda donde le toca, al borde de la plataforma; si la cuneta está en pendiente el poste
  es más largo, pero el panel no se desliza por el arcén ni se corre a lo largo de la vía buscando
  suelo llano. Un panel que se desliza deja dos paneles a tres metros y un hueco de treinta en la
  misma curva, que es justo lo que la auditoría denuncia como arco sin panel.
- **Primer panel**: al principio del arco, perpendicular a la tangente de la recta anterior, a
  **0,5–1,0 m del borde del firme**, con el borde inferior **≥ 1,0 m** sobre el borde de la
  calzada. El resto, perpendicular a las tangentes sucesivas.
- **Dónde no**: en poblado no hay paneles ni `P-13`/`P-14` (los criterios de proyecto de la §2 para
  el mobiliario urbano), ni donde la señal oficial ya anuncia la curva.

## 4. Señales de advertencia P-13 y P-14 (Norma 8.1-IC §8.4)

- **Tampoco hay umbral de radio.** Se pone **P-13** (curva peligrosa a la derecha, a/b) o **P-14**
  (a la izquierda) cuando **ΔV = Va − V2 > 15 km/h**; si ΔV > 30 km/h se añade **S-7**
  (recomendación) o un **R-301** de límite, y los escalones recomendados son de 20 km/h y como
  máximo 40 km/h. Con curvas sucesivas se usan **P-13a/P-13b** (o **P-14a/P-14b**) cuando la
  segunda curva tiene ΔV < 15 km/h por sí misma.
- V2 sale de `V² = 127 · R · (ft + p/100)`, con ft de 0,180 a 40 km/h bajando a 0,087 a 120 km/h
  (§8.2) y peralte p del 7 % en carretera convencional.
- **Distancia de colocación** (§4.4.1.1): **150 a 250 m antes** del peligro, «en función de la
  velocidad de recorrido, de la visibilidad»; mínimo **50 m** entre señales consecutivas. No hay
  tabla de 100/150/200 m por velocidad; la que usa el generador es una interpolación propia.
- Altura y separación laterales (§4.4.2–4.4.3): borde inferior **1,8 m** sobre el borde de la
  calzada con arcén ≥ 1,5 m, **1,5 m** sin arcén, **2,2 m** sobre acera en poblado; lateral
  **≥ 2,5 m** del borde de la calzada, o 1 m (recomendado 1,5 m) donde no hay arcén.

## 5. Carteles de poblado S-500 y S-510 (Norma 8.1-IC §7.1.4)

- **Fondo blanco y letras negras siempre**, en toda la familia S-500 a S-599 (§4.3.4 b).
- **S-500** donde empieza la travesía (edificación en al menos dos tercios de la longitud y trama
  urbana en un margen al menos); **implica el límite zonal de 50 km/h**, y el último R-301 va unos
  50 m antes. **S-510** donde acaba el poblado, y cierra ese límite.
- El tamaño no está fijado numéricamente en la norma: sale de la legibilidad (**800 × altura de
  letra**, §2.3.1) y de las figuras del catálogo. El generador usa una placa 3:1 de 900 × 300 mm
  en poblado y 1.350 × 450 mm fuera, coherente con ese criterio pero no copiado de una tabla.

## 6. Lo que se adopta en el código

Las reglas de arriba se traducen a estos números. Los que son una derivación propia y no un
número de la norma van marcados.

| Elemento | Regla adoptada | Dónde |
| --- | --- | --- |
| Hito de arista, separación | tabla radio→separación de la OC 309/90 (§2), 50 m en recta | `delineator_spacing_m` (`mesh_gen.rs`) |
| Hito de arista, lado interior | con R < 100 m se omite uno de cada dos en el lado interior | ídem |
| Hito de arista, dónde no | ni en travesía, ni en boca de cruce o acceso, ni bajo una barrera, ni sobre la plataforma de un área pavimentada o el asfalto de otra vía, ni donde hay hito kilométrico, ni en una pista sin pavimentar | `mesh_gen.rs`, `furniture.rs` |
| Hito de arista, geometría | 1,05 m sobre el borde de la calzada, 0,12 × 0,08 m de sección, blanco con banda negra | `push_box` en `mesh_gen.rs` |
| Panel de curva, separación | d = R/10 acotada entre 6 y 40 m | `panel_spacing_m` (`curve_signs.rs`) |
| Panel de curva, cuántos | `arco/d + 1`, con el último panel en el último metro del arco y no una separación antes; tres como mínimo si el arco deja, nunca a menos de 6 m | `panel_positions_m` (`curve_signs.rs`) |
| Panel de curva, cuándo | curva con radio ≤ umbral de aviso por velocidad (sustituto de ΔV > 15 km/h: a 90 km/h de límite, ΔV > 15 km/h equivale a R ≲ 220 m con peralte 7 %, que es la derivación propia); en una pista sin pavimentar el umbral es el de `unpaved_reference_kmh` | `curve_radius_thresholds`, `unpaved_reference_kmh` (`sign_rules.rs`), `plan_curve_furniture` (`curve_signs.rs`) |
| Panel de curva, batería | un panel cada d desde el principio del arco, en el exterior del giro, a 0,5–1,0 m del borde del firme | `deduce_curve_furniture`, `chevron_spot_beside` (`engine.rs`) |
| Panel de curva, dónde apoya | el panel no se mueve de su estación: apoya al borde de la plataforma y el poste se alarga si la cuneta está en pendiente | `chevron_base` (`engine.rs`) |
| Panel de curva, arco partido | dos tramos del mismo sentido separados por menos de 40 m (un hueco de la propia curvatura) los baliza una sola batería: el conductor sigue dentro de la misma curva | `plan_curve_furniture` (`curve_signs.rs`) |
| P-13 / P-14 | 150 m antes a 90 km/h, 200 m a ≥ 100 km/h, 75 m a 50 km/h (interpolación propia dentro de la horquilla 150–250 m de la norma) | `advance_warning_distances` (`sign_rules.rs`) |
| P-13 / P-14, series | las curvas que se siguen a menos de 250 m (120 en poblado) y caben en 700 m llevan un solo P-14 delante de la primera | `plan_curve_furniture` (`curve_signs.rs`) |
| P-13 / P-14, sentido contrario | en vía de doble sentido, el otro sentido lleva su placa espejada al otro lado de la calzada, después del arco | ídem |
| P-13 / P-14, dónde no | ni en poblado, ni donde la señal oficial ya anuncia la curva, ni en una curva más suave que el umbral de su velocidad | ídem |
| Barrera, cuándo | desnivel **> 3 m** medido en la banda de 3 a 9 m por fuera del borde del firme (decide el peor punto); talud más tendido que 1:3; cauce por debajo; otra calzada por debajo; exterior de curva de radio < 150 m | `bionda_wanted_on_side` (`mesh_gen.rs`), `guardrail_drop_threshold_m` |
| Barrera, longitud | se unen dos tramos separados por menos de 50 m, salvo sobre boca de cruce, acceso, plataforma o tablero; extremos abatidos al suelo | `emit_biondas` (`mesh_gen.rs`) |
| Pretil de pista, cuándo | desnivel **> 3 m** en la misma banda de 3 a 9 m; nunca por curva, cauce ni talud (§6.1) | `parapet_wanted_on_side` (`mesh_gen.rs`), `guardrail_drop_threshold_m` |
| Pretil de pista, forma | muro de mampostería de 0,70 m × 0,45 m con albardilla de 0,12 m, pie 0,60 m bajo el arcén, extremos hundidos 2,5 m, bloque de colisión de 1 m de profundidad | `emit_parapets` (`mesh_gen.rs`), `PARAPET_PROFILE` |
| Hito kilométrico | solo donde el mapa los trae (`highway=milestone`); el generador no los inventa | ver §7 |
| Hitos de rally (PK) | los del modo rally son marcas de etapa, una por kilómetro, y no pretenden ser hitos kilométricos de la vía | `plan_kilometre_posts` (`stage_dressing.rs`) |

La medida del desnivel para la barrera es **3 m** desde la OC 35/2014 §2.1: un terraplén de más
de 3 m de altura es un elemento de riesgo por sí mismo, sea cual sea su talud; por debajo de 3 m
solo lo es si el talud es más tendido que 5:1 (sin acuerdo) o 3:1 (con acuerdo). Se mide en la
banda de 3 a 9 m por fuera del borde: el arcén del generador acaba a unos 4 m del eje y el talud
puede empezar más allá, así que una sola sonda se perdería el terraplén que arranca lejos.

**El mobiliario de curva lo colocan las mismas reglas que lo auditan.** `crates/pipeline/src/curve_signs.rs`
decide qué curva lleva `P-13`, cuáles se anuncian con un solo `P-14`, a qué distancia va la placa y
cuántos paneles lleva cada arco; el generador lo obedece y `audit --furniture` lo vuelve a preguntar
para buscar en el `.kn5` lo que la regla pide. Como un `.kn5` no dice a qué velocidad está limitada
la vía, y las reglas están escritas en velocidad (el umbral de radio de cada límite), la auditoría
juzga con el límite genérico de la carretera convencional salvo que se le pase el de la vía con
`--limit-kmh`; sin ese dato la auditoría es un paso más estricta que una vía lenta, y las curvas que
caen entre los dos umbrales salen como «sin aviso» aunque el generador tuviera razón al no ponerlo.

**La pista sin pavimentar es el caso extremo de esa duda, y la auditoría lo resuelve leyendo el
firme.** Una pista de tierra o de grava no tiene límite publicado y no lleva hitos de arista: lo que
baliza su borde es el pretil de piedra de su desnivel (§6.1), no un poste blanco. Por eso la
auditoría lee las mallas del firme de la calzada en el `.kn5` (`1DIRT_core_*`, `1GRAVEL_core_*`,
`1SAND_core_*`) y, en las estaciones sin pavimentar:

- no cuenta un hito que falta como hueco (`unpaved_share`, `furniture.rs`);
- juzga las curvas con `unpaved_reference_kmh`, que es el mismo número que el generador usa cuando
  la vía no tiene límite (`speed_at_sample`, `engine.rs`).

Un firme de tierra no es una vía más lenta que se pueda juzgar con la regla del asfalto: es otra
vía, y medirla con el umbral de 90 km/h saca decenas de curvas «sin panel» que ninguna norma pide y
kilómetros de «huecos de hito» que nadie va a balizar.

### 6.1 Protección de un desnivel, según la clase de vía

La OC 35/2014 pide un sistema de contención donde el vehículo puede salirse y caer, pero el sistema
que se instala depende de la vía: el que se atornilla a un arcén de asfalto no existe en una pista
de tierra. El generador elige por clase y la auditoría da por protegida la estación con cualquiera de
los dos.

| Clase de vía | Qué se pone | Cuándo | Medida del desnivel |
| --- | --- | --- | --- |
| Autovía, primaria, secundaria, terciaria, no clasificada (firme pavimentado) | **bionda** de doble onda: chapa a 0,60–0,91 m sobre el arcén, poste sigma cada 4 m, extremos abatidos 8 m, choque propio | desnivel **> 3 m**, talud más tendido que 1:3 en los dos primeros metros, cauce por debajo, otra calzada a distinta cota, o exterior de curva de radio < 150 m | banda de 3 a 6 a 9 m por fuera del borde del firme, decide el peor punto |
| Pista (`highway=track`: tierra, grava, forestal, de montaña) | **pretil de piedra**: muro de mampostería de 0,70 m de alto y 0,45 m de espesor con albardilla, apoyado en el borde del firme y enterrado 0,60 m, con su bloque de colisión | desnivel **> 3 m**; nunca por curva, por cauce ni por talud, porque en una pista de montaña casi todas las curvas son más cerradas que 150 m y el muro acabaría en el exterior de todas | la misma banda de 3 a 9 m por fuera del borde del firme |
| Sendero, circuito, travesía urbana | nada | — | la acera o la fachada son la contención; un circuito la tiene en su propio trazado |

Lo que comparten las dos: la línea de implantación (0,95 m por fuera del borde del firme), la unión
de dos tramos separados por menos de 50 m en uno continuo, y la prohibición de cortar la boca de un
cruce, un acceso o una plataforma. Lo que no comparten es el hueco que dejan en el camino de entrada
—22 m antes y después de la boca para la bionda, que aterriza en rampa; 8 m para el pretil, que
acaba en medio metro de piedra— y por supuesto la chapa.

**El umbral es el mismo para las dos y por eso lo es también la banda de medida**: los 3 m de
terraplén de la OC 35/2014, leídos en la banda de 3 a 9 m por fuera del borde del firme. En una
pista de 4,5 m esa banda cae a 5,25-11,25 m del eje, es decir justo donde la auditoría mide los
suyos (8 m): un terreno que deja 3 m de caída dentro de esos nueve metros tiene un talud más
tendido que 1:3 y es un terraplén, no una ladera; uno que baja 2 m en el mismo sitio es una
pendiente suave y no lleva nada. Con el mismo umbral y la misma banda, el generador y la auditoría
marcan prácticamente las mismas estaciones.

**El pretil no son metros de bionda.** La auditoría lo cuenta como contención (la estación protegida
deja de salir como `drop_without_barrier` y un hueco de hitos bajo él no es hueco) pero no lo suma a
los metros de barrera: una pista de tierra sigue diciendo que lleva 0 m de bionda, que es la verdad.

**Cómo se mide una barrera.** Por el tramo que el muro cubre, no por los vértices de su malla. La
auditoría camina la línea de metro en metro y sólo ve la malla del generador, que pone un vértice por
estación de la vía —cada dos o tres metros, no cada metro de la línea auditada—, así que los metros
entre dos vértices seguidos de un mismo tramo se dan por protegidos hasta 6 m: menos de lo que deja
un extremo abatido (8 m de rampa) y menos que el hueco de una boca de cruce (22 m de bionda, 8 m de
pretil). Sin esa lectura, 12,6 km de bionda se contaban como 4,7 km de vía protegida y una pista con
kilómetros de barrera salía con cientos de «huecos» de un metro detrás de ella.

### 6.2 Cómo se juzga una batería

Por el arco que el conductor recorre sin ver un panel, no por la
cuenta de placas: `arco/d + 1` deja la última hasta una separación antes del final del arco, y el
arco que mide la auditoría sobre el firme no cierra en la misma estación que el que midió el
generador sobre el grafo, así que una separación en cada extremo es costura y no hueco. Lo que se
denuncia es un tramo sin panel más largo que dos separaciones dentro del arco; un hueco de una
treintena de metros en una batería de diecisiete sí se ve.

## 7. Lo que no se puede inventar

- **Hitos kilométricos**: solo donde el mapa trae `highway=milestone` con `distance`. No se ponen
  «cada kilómetro» por bonito: estarían mintiendo sobre el punto kilométrico real.
- **Destinos**: los textos de los paneles S-200 y S-574 salen de OpenStreetMap (`destination`,
  `destination:ref`, nombres de lugar). No se escriben a mano.
- **Nombres de población**: de OSM o del Catastro; nunca de una lista interna.

## 8. Marcas viales que acompañan al mobiliario (Norma 8.2-IC)

- Línea de borde continua **M-2.6 de 0,15 m** en calzada única; **M-2.5 de 0,20 m** en autovía.
- La línea de borde se interrumpe en **intersecciones y accesos permitidos**, y donde se permite
  cruzar se sustituye por la **M-1.12 discontinua de 0,50 m de trazo y 0,50 m de vano** (§3.1.7.a,
  §3.2.6). La norma no da una longitud de hueco: no se inventa.
- Línea de eje: **M-1.2, 3,50 m de trazo y 9,00 m de vano** en convencional; **M-1.3, 2,00 y
  5,50 m** en travesía; continua **M-2.1** con longitud mínima de **100 m** (60 m en travesía).
  El borrador de 2020 cambia la M-1.2 a 4,00/8,50; aquí se usa el texto en vigor.

## 9. Sección transversal: carril, arcén y ancho del firme (Norma 3.1-IC)

La Norma 3.1-IC fija la sección transversal de la carretera convencional: **carriles de 3,00 a
3,50 m** según la categoría de la vía y **arcén pavimentado** a cada lado, de 0,50 m en las
carreteras de la red comarcal y local y de 1,50 m en las de la red básica. El arcén es firme, no
tierra: es la franja por la que el coche puede salirse sin dejar el asfalto.

Lo que adopta el generador, y de dónde sale:

| Elemento | Regla adoptada | Dónde |
| --- | --- | --- |
| Ancho del firme | `width` de OSM (`width:carriageway` cuando el ancho incluye aceras) o de la red oficial del IGN; si la foto aérea mide más, la foto; si no hay nada de eso, el defecto de la clase | `RoadInput::effective_width_m` (`types.rs`), `paved_width.rs` (pipeline) |
| Arcén pavimentado | 0,75 m en primaria, 0,50 m en secundaria y 0,25 m en terciaria, **dentro** del ancho de la clase; ninguno en calles, caminos, pistas ni vías de servicio | `HighwayKind::default_paved_shoulder_m` (`types.rs`) |
| Reparto del firme | los carriles no pasan de 3,50 m cada uno y lo que sobra es arcén, así que un firme de 10 m son dos carriles de 3,50 m y 1,50 m de arcén a cada lado | `HighwayKind::cross_section_m` (`types.rs`) |
| Cara del arcén | firme, con su propia superficie física (clave `ROAD`) y su propia malla, para que se pueda pisar y para que dos pistas de la misma carretera midan el mismo asfalto | `core_tile_with_lines` (`surface/output.rs`) |
| Línea de borde | al borde del **carril**, retranqueada 0,26 m del canto del firme (Norma 8.2-IC §3.2.2) **más el arcén**, no al canto del asfalto | `push_edge_quad_piece` (`mesh_gen.rs`) |

El ancho de la clase no cambia al añadir el arcén: un camino sin etiquetas sigue midiendo lo que
medía y lo que cambia es el reparto (los carriles se estrechan y el arcén aparece a su lado), de
modo que la línea de borde puede ir donde la norma la pone sin mover el borde del asfalto, las
aceras, las cunetas ni el mobiliario.

### 9.1 Cuando la foto aérea manda

OpenStreetMap deja sin `width` y sin `lanes` la mayor parte de las carreteras comarcales, y dos
carreteras de la misma clase pueden medir 5,50 m y 10,50 m de asfalto. Por eso el generador mide
el firme en la foto del vuelo (PNOA) que ya usa para las marcas viales, y lo hace así:

- **Cómo se lee la banda:** en cada estación, cada 10 m a lo largo de la línea, se toma el perfil
  de brillo de la foto de lado a lado y se busca la banda de brillo parecido que rodea al eje. El
  umbral es **relativo al centro de la carretera** (20 unidades por encima o por debajo del brillo
  del medio), no absoluto: el mismo vuelo muestra asfalto claro sobre monte oscuro y asfalto
  oscuro sobre terreno claro, y el arcén es el mismo asfalto con más polvo, unos pocos puntos más
  oscuro que los carriles. Una línea pintada dentro de la calzada puede cortar la banda 0,40 m; un
  muro, un árbol o un arcén de grava la terminan. Una estación cuya banda no se acaba dentro del
  perfil (13 m a cada lado) no mide nada: ahí no hay borde, solo terreno tan claro como el firme.
- **La medida es por lado:** el alcance a cada lado del eje se guarda por separado y cada lado
  toma **la mediana de sus propias estaciones**. Un aparcamiento, un apartadero o la boca de un
  cruce cuelgan de un lado de unas cuantas estaciones y no mueven la mediana de ese lado ni la
  del otro.
- **Se descartan las estaciones raras:** las que se apartan más de **2 m** de la mediana de su
  lado son un aparcamiento, un cruce, una sombra o un arcén de tierra, y se tiran. Si un tramo se
  queda con menos de la **mitad** de sus estaciones, no tiene un ancho propio a lo largo de su
  longitud y se queda con el de su clase.
- **Cuándo se cree:** hacen falta al menos **30 estaciones** (300 m) y que el ancho de las que
  quedan no se mueva más de **3,5 m** entre el percentil 25 y el 75. Se toma la mediana de cada
  lado.
- **El tope y el suelo son de la clase, no de la foto.** El problema de fondo es que la foto no
  distingue el asfalto del arcén de grava claro que lleva al lado: sobre terreno seco los dos
  caen dentro de las mismas 20 unidades de brillo, así que la banda que sale es la carretera
  **más sus hombros**. Por eso lo medido se acota a lo que una vía de esa clase y ese número de
  carriles puede medir:

  | Clase | Suelo | Defecto | Tope |
  | --- | --- | --- | --- |
  | Terciaria, 2 carriles | 5,50 m | 6,00 m | 7,50 m |
  | Secundaria, 2 carriles | 6,00 m | 6,50 m | 8,00 m |
  | Primaria, 2 carriles | 6,50 m | 7,00 m | 8,50 m |
  | Sin clasificar, 2 carriles | 5,00 m | 5,50 m | 7,00 m |
  | Autovía, 2 carriles | 7,00 m | 8,00 m | 9,00 m |

  El tope es `carriles × 3,50 m` (el carril más ancho de la norma) más el arcén pavimentado de la
  clase a cada lado, y nunca por debajo del defecto de la clase; el suelo es `carriles × 2,50 m`
  más el mismo arcén, y nunca por encima del defecto. Una vía de la que OSM sólo dice un carril
  se acota como lo que es, una carretera de dos.
- **Se aplica moviendo el firme, no los carriles:** el ancho que sale se reparte con
  `cross_section_m`, así que los carriles siguen midiendo lo que la norma y el resto es arcén. La
  línea de borde, los hitos y las biondas van donde van con el ancho nuevo.
- **Ensancha y estrecha.** Una diferencia de menos de **0,50 m** hacia arriba no es una medida, y
  hacia abajo hacen falta **0,75 m**: hacer más estrecha una carretera con la foto como única
  prueba es el cambio que puede morder. Nunca se toca una vía con `width` en OSM (esa etiqueta es
  un levantamiento propio y manda), ni una calle de la clase urbana, ni nada dentro de un polígono
  de poblado: allí el ancho lo manda la fachada.

Las constantes viven en `paved_width.rs` (`PROFILE_HALF_SPAN_M`, `PROFILE_STEP_M`,
`PAVED_LUMA_TOLERANCE`, `MIN_CONTRAST`, `MAX_GAP_M`, `MIN_PAVED_M`, `MAX_PAVED_M`,
`STATION_STEP_M`, `MIN_STATIONS`, `SIDE_OUTLIER_M`, `MIN_KEPT_SHARE`, `MAX_SPREAD_M`,
`WIDEN_MARGIN_M`, `NARROW_MARGIN_M`), y el suelo y el tope de cada clase en
`HighwayKind::min_paved_width_m` y `HighwayKind::max_paved_width_m`.

## 10. Qué es «poblado» cuando el mapa no lo dibuja

El S-500 va «donde empieza la travesía» (§5), y la norma lo reconoce por la edificación: fachadas en
al menos dos tercios de la longitud y trama urbana en un margen. De ahí cuelgan el ancho del firme
(la fachada manda sobre la foto, §9.1), el bordillo y la acera, el arcén, el desmonte, la
protección de un desnivel (en una calle la contención es el bordillo, §6.1) y los hitos de arista
(en travesía no hay, §2).

OpenStreetMap contesta con polígonos `landuse=residential`, y sólo en los países donde se dibujan.
Donde no los hay, la calle está dibujada como calle y la casa como casa, y la carretera acaba
pavimentada como campo abierto. El generador completa la respuesta con lo que el mapa sí trae
siempre: `crates/core-geo/src/built_up.rs`.

| Elemento | Regla adoptada | Dónde |
| --- | --- | --- |
| Rejilla | celdas de **50 m** de lado, ancladas al origen de la proyección | `BUILT_UP_CELL_M` |
| Densidad | **5 casas** en **100 m** alrededor del centro de la celda | `BUILT_UP_DENSITY_RADIUS_M`, `BUILT_UP_MIN_BUILDINGS` |
| Cuándo cuenta una casa | una casa «cuenta» si el punto cae dentro de su huella o si alguno de sus vértices cae en el radio: la fachada que da a la calle es la que hace pueblo | `BuildingGrid::count_within` |
| Lugar nombrado | a menos de **150 m** de un nodo o área `place=city`, `town`, `village` o `hamlet`, bastan **2 casas** | `BUILT_UP_PLACE_RADIUS_M`, `BUILT_UP_MIN_BUILDINGS_AT_PLACE` |
| Calle | en una celda que recorre una vía `highway=residential` o `living_street`, bastan **2 casas** | `BUILT_UP_MIN_BUILDINGS_AT_STREET` |
| Contorno | se dibuja el borde de la unión de celdas que pasan, con las paredes rectas fundidas en un solo tramo, un anillo por núcleo. Los huecos interiores se rellenan | `outlines` |
| Lo que dibuja el mapa | `landuse=residential` (y `commercial`, `retail`, `industrial` con casas dentro) manda y se conserva tal cual; el resto sólo rellena donde no hay polígono | `built_up_areas` |
| `landuse` industrial vacío | una parcela industrial dibujada y sin una sola casa es suelo con una carretera: no es poblado | `BuildingGrid::any_inside` |

Los números son una derivación propia (la norma no da ninguno) y están puestos para separar el
pueblo de la casa de labor: dos casas sueltas en un prado siguen siendo campo, una calle con cinco
fachadas es una travesía. El rótulo del lugar y la clase de vía bajan el listón porque son el mapa
diciendo que ahí hay un pueblo, que es justo lo que el polígono ausente habría dicho.

**La auditoría mira lo mismo con otros ojos.** `audit --furniture` no lee el mapa: llama travesía a
toda estación con un bordillo, una acera o una casa a menos de **25 m** de la línea
(`URBAN_HOUSE_REACH_M`, `furniture.rs`). Una casa de labor a 20 m de la carretera cuenta ahí como
poblado y aquí no, así que las dos cifras no tienen por qué coincidir: la del generador es la que
decide dónde se construye y la de la auditoría es una segunda opinión más severa, que es lo que se
quiere de una comprobación.

## 11. El terreno junto al firme: desmonte de tierra, desmonte en roca y terraplén

`audit --ground` mide el terreno que queda por encima (o por debajo) del borde del firme en una
banda de 3 m por fuera de él, y lo clasifica. La norma que aplica es esta:

| Lo que hay sobre el borde | Clase | Talud admitido | Constante |
| --- | --- | --- | --- |
| Terreno que arranca del borde y sube | desmonte (`cut`) | **1,1:1** medido desde el metro que tiene que quedar a nivel | `CUT_SLOPE_MAX` |
| La cara del desmonte, que el generador pinta de roca (`1GRASS_core_rock_*`) | **desmonte en roca** (`rock cut`) | **8:1**, unos 83°, medido **desde el borde** | `ROCK_CUT_SLOPE_MAX` |
| Algo construido entre el borde y el terreno (muro, pretil, fachada, casa del decorado) | aguantado (`held`) | — | `BUILT_PREFIXES` |
| Un banco que sube a otra cota de calzada a menos de 14 m | terraza (`terrace`) | 1,5:1 | `TERRACE_BANK_MAX` |
| Cualquier otra cosa | **defecto** (`defect`) | — | — |

Un desmonte de tierra necesita el primer metro a nivel (`RISE_EDGE_M`) y luego sube como mucho a
1,1:1: es lo que dibuja la sección de una carretera en ladera. **Una roca no se corta así.** Un
desmonte en roca se ejecuta con martillo o con voladura y queda prácticamente vertical, de 4:1 a
10:1 según la calidad del macizo; juzgado con el talud de la tierra, cada desmonte en roca de una
pista de montaña salía como el peor defecto de la pista cuando era una obra bien hecha. Por eso la
cara de roca que pinta el generador tiene su propio límite, mucho más tendido, y se mide desde el
propio borde: la roca arranca del borde y sube, no necesita el metro de reposo de la tierra.

Lo que **no** deja de ser defecto, aunque sea roca:

- **Roca sobre el firme o colgada sobre él.** Si el terreno ya está por encima del borde en el
  primer metro (`RISE_EDGE_M`, 0,4 m), no hay cara de desmonte: hay un montón de roca encima del
  firme o un voladizo sobre la calzada, y eso no lo firma ninguna norma.
- **Una ladera que sube más de 8:1 desde el borde.** Eso ya no es un corte: es un terreno que se
  dejó como estaba, y se marca como defecto.

Del otro lado, el terreno que **baja** bajo el borde se clasifica por su forma: la cuneta del
arcén (`ditch`), el talud del terraplén a 0,7:1 o menos (`bank`), lo que aguanta una barrera o un
muro (`held`), el banco entre dos cotas de calzada (`terrace`) o un agujero (`defect`). Un
**viaducto** no tiene sección: el borde del arcén de un tablero tiene debajo el valle que cruza, a
los metros que sean, y lo aguanta la estructura. Por eso no se leen como agujero los bordes del
propio tablero (`*_deck_*`) ni los de un arcén o una acera que tienen el tablero a menos de 3 m
(`DECK_NEAR_M`, con la cota del borde a menos de 0,6 m, `DECK_LEVEL_M`): ese desnivel es el que
sostiene la obra.

La barrera y el banco entre dos cotas se leen aparte del resto:

- **Una barrera aguanta una caída, no una subida.** La bionda de doble onda y el pretil de piedra
  (`guardrail_l_*`, `guardrail_r_*`, `parapet_*`) cuentan como algo construido que sujeta el
  desnivel que baja: la barrera está ahí por él. El terreno que sube por detrás de la misma bionda
  sigue siendo un banco de tierra que la chapa no retiene, así que ahí no cuenta.
- **Un banco entre dos cotas de calzada** (`terrace`) es una curva de herradura: la carretera pasa
  dos veces por la misma ladera, unos metros más arriba, y el terreno bajo el borde de arriba cae
  hasta la cota de la de abajo. La sección de la calzada superior no puede rellenarlo sin tapar la
  inferior, y ningún muro lo retiene, pero tampoco es un agujero: el nivel de abajo está ahí y lo
  que hay entre los dos es el talud que los une. Se mide como en el lado de la subida
  (`TERRACE_REACH_M`, 14 m), buscando la calzada de abajo a la cota del terreno que hay bajo el
  borde (`TERRACE_LEVEL_M`, 1 m).

**El terraplén se construye bajo el borde, haya arco de borde o no.** La sección lleva su berma a
nivel y su talud de terraplén (3H:2V) en el borde de cualquier vía, no solo dentro del arco que el
plano dibuja: donde no hay arco —los últimos metros antes de un estribo, la franja que deja un
recorte— el firme era la cabeza de un muro de terreno y el coche que se salía un metro caía al
hueco. El relleno se mide desde el borde de la calzada y se desarrolla hasta que corta el terreno
(`surface/heights.rs`, `ground_floor_beside`), y no pasa del final de la vía: más allá del estribo
el suelo es el del valle que cruza el tablero.

**Un puente acaba en su estribo, no en un borde del firme colgado sobre el cauce.** El extremo del
tablero necesita la obra que cierra el terraplén: una cara de estribo de un borde del firme al otro,
del suelo bajo el puente (el cauce que la escena deja abierto) hasta la cara inferior del tablero, y
una aleta por cada lado que mete la arista del firme en el terraplén mientras el suelo esté por
debajo del relleno (`mesh_gen.rs`, `push_bridge_abutment`; `1WALL_bridge_abutment_*` en el puente de
losa y `1WALL_bridge_stone_*` en el de sillería, ambos de colisión). El canto de cabeza del tablero,
sobre el estribo, es del tablero: `1WALL_bridge_deck_*`.

En el plano, la banda de firme de una vía que llega al estribo se recorta contra la línea del
tablero (`surface/plan.rs`, `abutment_cuts`): el casquete redondo con que acaba toda banda dejaba
los últimos metros de arcén pasados el estribo, sobre el valle, con nada debajo. Con el recorte, el
borde del firme del terraplén es la misma línea en la que empieza el tablero, y lo que el audit lee
bajo él —la caída del cauce— lo sujeta la estructura.

Con la superficie nueva la cara la levanta el propio tablero: el muro de estribo se tiende en toda
arista del tablero que tenga un solo triángulo —su extremo, donde el recorte dejó el valle al otro
lado— igual que ya se tendía entre el tablero y el terreno de al lado (`surface/output.rs`,
`abutment_walls`). En el corte de la loseta no se levanta: allí el tablero sigue en la loseta
vecina, que pone la suya si el puente acaba en ella.

Los números de las clases (metros de borde de cada una) salen en el informe de `audit --ground`
y en el JSON del audit (`rock_cut_samples`, `rock_cut_length_m`, `terrace_drop_length_m`).
