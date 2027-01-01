**Español** · [English](how-it-works.md)

# Cómo funciona TerraCorsa

Esta guía explica qué ocurre desde que marcas dos puntos en el mapa hasta que arrancas el coche en Assetto Corsa, sin dar por sentado ningún término técnico.

---

## 1. Qué datos se usan

TerraCorsa combina cuatro tipos de datos públicos que se descargan directamente desde su origen a tu equipo:

1. **La red de carreteras y el entorno (OpenStreetMap):** trazado de calles y carreteras, anchuras, firme (asfalto, tierra, grava), cruces, puentes, túneles, edificios, bosques, ríos, señales y farolas. Se obtiene mediante consultas por caja a la **Overpass API** (un servicio web para leer mapas de OpenStreetMap) o desde ficheros regionales completos descargados de **Geofabrik** para trabajar sin conexión.
2. **Las alturas del terreno (modelo digital de elevación):** una rejilla de altitudes sobre el nivel del mar que da forma a subidas, bajadas y laderas. En España usa el **MDT05** del Instituto Geográfico Nacional (IGN), con un punto de altura cada 5 metros; en otros países configurados usa sus servicios nacionales (como Francia, Suiza o Países Bajos) y en el resto del mundo recurre a teselas globales de relieve (~30 metros por celda).
3. **La foto aérea (ortofoto):** una fotografía tomada desde avión y corregida geométricamente para que encaje exactamente con las coordenadas del mapa. En España procede del **PNOA** del IGN y se proyecta sobre el terreno alrededor de la carretera para que el paisaje real —cultivos, cunetas, rocas o tejados— coincida con lo que ves al conducir.
4. **Edificios oficiales del Catastro (en España):** muchas carreteras rurales pasan por pueblos o caseríos donde OpenStreetMap no tiene dibujadas todas las casas o no indica cuántos pisos tienen. TerraCorsa consulta el servicio público del **Catastro** para añadir las casas que faltan, dar su altura real según el número de plantas y levantar las tapias de las parcelas agrícolas junto a la ruta.

Además, si descargas las **texturas fotográficas** opcionales (de **ambientCG** y **Poly Haven**, libres bajo dominio público CC0), el asfalto, la grava, las fachadas, los tejados y los árboles usan fotografías reales en lugar de texturas generadas por código.

Fuera de las zonas con ortofoto, el suelo se **pinta** loseta a loseta con la cobertura del terreno que trae OpenStreetMap (bosque, pradera, cultivo, roca, suelo urbano) y la pendiente del relieve, a la misma resolución que tendría la foto junto a la carretera (unos 15 cm por texel en la banda de los 60 m más cercanos a la ruta). No es una fotografía, así que lo que hay que medir sobre una foto —el tono del asfalto, las marcas, las copas de los árboles— no se lee de ese suelo, pero deja de repetirse una única textura de hierba sobre toda la loseta.

---

## 2. Cómo se convierten en una pista jugable

### Paso 1: Elegir la ruta y encajar los puntos
Cuando marcas puntos en el mapa (o usas *Buscar tramos*, un código compartido o un fichero GPX en la línea de órdenes), TerraCorsa busca los cruces y tramos de carretera más cercanos y construye un **grafo viario** (un mapa matemático de nodos y conexiones) para calcular la ruta entre la salida y la meta según el modo elegido (**Rally A→B**, **Circuito** o **Free Roam**).

### Paso 2: Resolver las alturas y el perfil vertical
Los datos de altura del terreno tienen una resolución limitada (por ejemplo 5 metros) y a veces presentan pequeños escalones donde una carretera cruza un barranco o pasa por un puente. TerraCorsa resuelve un sistema matemático continuo sobre toda la red de carreteras para suavizar el perfil longitudinal, anclar los cruces al terreno y respetar la altura libre bajo puentes y dentro de túneles. En curvas fuera de poblado añade además **peralte** (inclinación lateral hacia el interior de la curva).

La rasante que se dibuja —la que siguen la carretera y la línea de la IA— abre después cada cambio de pendiente en un **acuerdo vertical** con el radio mínimo de una carretera de montaña (*Kv* 1500 m, el de un trazado a 70-80 km/h): el quiebro que queda donde acaba el perfil de una vía y empieza el de la siguiente deja de llegar al coche como un golpe en mitad de la curva. El terraplén que hace falta para abrirlo se limita a 0,4 m, de modo que un quiebro que pediría metros de relleno se queda con el acuerdo corto en vez de despegar la carretera de su ladera. Ese tope es también el que deja en pie la cuneta y el mobiliario de la orilla: el terreno junto al arcén sigue a la ladera a pocos metros, así que cada metro de relleno sería un escalón al borde de la vía (aquí no se dibuja el terraplén que lo sostendría) y una placa o un poste se descarta cuando el terreno a su lado se le cae, de modo que rellenar un metro costaría las señales de cada quiebro que se abriese.

### Paso 3: La superficie única (*surface core*)
En lugar de fabricar la carretera como una cinta separada flotando encima de una cuadrícula de terreno —lo que suele provocar rendijas, parpadeos o escalones al salir del asfalto—, TerraCorsa construye una **superficie única**:

1. Traza un mapa plano sin solapes que distingue dónde hay **calzada**, **arcén**, **acera**, **talud** y **terreno**.
2. **Triangula** toda la loseta en una sola malla continua respetando los bordes exactos de la carretera y los cruces.
3. Asigna a cada vértice su altura exacta según la superficie a la que pertenece.

El resultado es un suelo continuo sin cortes entre el asfalto, el arcén y la cuneta.

<!-- CAPTURA: Comparativa o vista en planta/3D donde se aprecie la unión continua entre calzada, arcén, cruce y terreno -->

### Paso 4: Edificios, árboles, marcas y señales
Sobre esa base se añaden los detalles del entorno:
- **Edificios y tapias:** fusiona los edificios de OpenStreetMap con los del Catastro español (eliminando duplicados) y extruye cada volumen con fachadas y tejados según su uso (vivienda, nave agrícola o industrial, edificio público).
- **Árboles y vegetación:** combina las zonas de bosque mapeadas con la detección sobre la foto aérea para colocar árboles a lo largo de cunetas y laderas, evitando invadir la calzada ni las isletas.
- **Marcas viales, mobiliario y señales:** pinta líneas continuas, discontinuas, pasos de peatones y cebreados; coloca guardarraíles, muros de contención y farolas; y genera señales verticales (en España con la tipografía oficial *Carretera Convencional* / CCRIGE, descargada una sola vez en tu caché).

### Paso 5: Empaquetado para Assetto Corsa
Finalmente, TerraCorsa escribe una carpeta de pista completa lista para el juego:
- **Modelos 3D (`.kn5`):** el formato binario nativo de Assetto Corsa. La pista es la misma en los tres modos de carga, pero cambia cómo se reparte en archivos: uno solo (**A tope**), tres capas (**Equilibrado**: terreno, carreteras y edificios) o losetas pequeñas (**Tranquilo**: `tile_rX_cY.kn5` listadas en `models.ini`).
- **Física de superficies (`data/surfaces.ini`):** define el agarre, la amortiguación y la vibración de cada superficie (`ROAD`, `DIRT`, `GRAVEL`, `GRASS`, `PAVEMENT`, `KERB`, etc.) según el prefijo de cada malla.
- **Trazada de IA (`ai/fast_lane.ai`), cámaras y ficha:** calcula la línea ideal de carrera, coloca cámaras de TV, genera el mapa en pantalla, las notas de copiloto (`data/pacenotes.json`), `ui/ui_track.json` y `extension/ext_config.ini` para Custom Shaders Patch (lluvia RainFX, farolas y ventanas iluminadas de noche, y viento en árboles).

---

## 3. Por qué no hay cuentas ni nube

TerraCorsa está diseñado para funcionar directamente en tu ordenador sin servidores propios en medio:

- **Privacidad y autonomía:** tus rutas, búsquedas y pistas generadas no pasan por ninguna nube ni requieren registro.
- **Caché local reutilizable:** cada tesela de relieve, foto aérea, dato del Catastro o región de OpenStreetMap que descargas se guarda en tu disco. Si vuelves a generar una zona o ajustas el trazado, el programa reutiliza lo que ya tiene sin volver a pedirlo a internet.
- **Códigos compartibles en texto plano:** cuando compartes un tramo (`terracorsa:v1/tramo/…`), el código ya contiene las coordenadas y los ajustes de ruta en una sola línea de texto. Quien lo recibe lo pega en su equipo y TerraCorsa reconstruye la pista allí mismo.

---

*¿Buscas el detalle técnico por módulos y funciones? Consulta [ARCHITECTURE.md](ARCHITECTURE.md). ¿Algo no carga o falla? Revisa la guía de [Solución de problemas](problemas.md).*
