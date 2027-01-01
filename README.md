**Español** · [English](README.en.md)

# TerraCorsa

**Tu carretera real en Assetto Corsa: gratis, libre y sin cuenta.**

> Versión **0.1.0-beta**. Las pistas se pueden conducir, pero todavía se les ven costuras:
> lee [qué no está bien todavía](#qué-no-está-bien-todavía).

TerraCorsa convierte una carretera o unas calles reales en una pista para **Assetto Corsa (2014)**
a partir de datos geográficos abiertos. Eliges la zona en un mapa, marcas tu tramo y la genera en
la carpeta del juego.

![Carretera de montaña con bionda, señales de curva y pinar](docs/img/carretera.jpg)
![Curva enlazada entre pinos con un talud a la derecha](docs/img/curva.jpg)
![Calle de un pueblo de montaña, con casas a la derecha y aceras de losa](docs/img/pueblo.jpg)

*Dos tramos generados por TerraCorsa, pintados con su visor por programa (`terracorsa kn5 render`); no
son capturas del juego, que ilumina de otra manera. Mapa © colaboradores de OpenStreetMap (ODbL);
relieve y foto aérea © Instituto Geográfico Nacional de España (CC BY 4.0).*

---

## Qué hace

- **Tres tipos de pista:** rally de A a B (con notas de copiloto en `data/pacenotes.json`),
  circuito urbano con vueltas e IA, y zona libre con todas sus calles.
- **Aplicación de escritorio** (`terracorsa-app`): mapa, búsqueda de lugares, trazado automático,
  buscador de tramos (firme, longitud, curvas, desnivel, travesías), vista previa 3D e instalación
  en el juego.
- **Línea de órdenes** (`terracorsa`): `build`, `estimate`, `buscar`, `audit` (examina una pista),
  `regions` (mapas sin conexión), `textures`, `demo` (una escena de prueba sin red).
- **En la pista:** calzada y terreno en una sola malla, peralte, puentes y túneles, marcas viales,
  biondas, señales, farolas, edificios, árboles, y ajustes para Custom Shaders Patch (lluvia, luces
  de noche, viento).
- **En España**, además: relieve de 5 m, foto aérea, edificios y tapias del Catastro.
- **Códigos de tramo:** una línea de texto (`terracorsa:v1/tramo/…`) para pasar un tramo a otra
  persona. También lee trazas GPX desde la línea de órdenes.

## Requisitos

| | |
| --- | --- |
| Sistema | Windows 10 u 11 (con WebView2, que ya traen) o Linux (GTK 3 y WebKitGTK 4.1) |
| Juego | Assetto Corsa (2014). Custom Shaders Patch es opcional y recomendable |
| Memoria | **16 GB de RAM recomendados.** Con 8 GB no se ha probado: [mira lo que gasta](#cuánto-gasta-medido) |
| Disco | De 0,4 GB (tramo de 2 km) a 3 GB (tramo de 39 km) por pista, más la caché de descargas |
| Red | Para el mapa de la aplicación y la primera descarga de datos; `curl` en el sistema (Windows ya lo trae) |

### Modos de carga

En los tres **la pista es la misma**; solo cambian la carga del PC y el tiempo que tarda.

| Modo | En la línea de órdenes | Para qué |
| --- | --- | --- |
| **Tranquilo** | `--profile tranquilo` (o `low`) | Usa 1 o 2 hilos: puedes seguir con otras cosas, tarda más |
| **Equilibrado** (por defecto) | `--profile equilibrado` (o `medium`) | Usa la mitad de los núcleos |
| **A tope** | `--profile a-tope` (o `fast`) | Usa todos los núcleos y algo más de memoria, termina un poco antes |

### Cuánto gasta, medido

Generaciones completas en un PC con Ryzen 5 5500 (6 núcleos, 12 hilos), 16 GB de RAM, Windows 11 y
disco duro, con los datos ya descargados. Cada casilla lleva Tranquilo / Equilibrado / A tope.

| Pista | Memoria máxima (GB) | Tiempo (min) | Tamaño |
| --- | --- | --- | --- |
| Tramo de 2 km con pueblo | 1,0 / 1,0 / 1,1 | 2,3 / 1,8 / 1,7 | 0,4 GB |
| Tramo de 8 km de montaña | 2,1 / 2,2 / 2,3 | 4,8 / 3,8 / 3,4 | 0,9 GB |
| Tramo de 22 km | 2,8 / 2,8 / 3,0 | 8,0 / 5,1 / 4,4 | 1,5 GB |
| Zona libre de 13 km² (100 km de calles) | 3,5 / 3,5 / 3,9 | 10,3 / 7,5 / 6,8 | 2,0 GB |
| Tramo de 39 km | 4,6 (Equilibrado) | 14,2 (Equilibrado) | 2,9 GB |

- **El tramo de 39 km cabe en 16 GB** si no tienes mucho más abierto. Las demás filas
  son de una versión anterior: la actual, en Equilibrado, se queda en 0,9 GB (2 km), 1,9 (8 km),
  2,3 (22 km) y 2,9 (zona libre), con los mismos tiempos.
- **La aplicación gasta algo más que la tabla,** que es solo el generador. Recién abierta ocupa
  0,45 GB, y con la vista previa 3D llegó a 1,3 GB (2 km), 2,6 GB (8 km) y 3,9 GB (22 km).
- **El modo cambia sobre todo el tiempo y el procesador,** no la memoria: de media ocupa entre 1 y 2
  núcleos en Tranquilo, unos 2 en Equilibrado y de 2 a 4 en A tope.
- **La primera vez de cada zona tarda bastante más:** el tramo de 2 km sin nada descargado pasó de
  2 a 11 minutos y bajó más de 125 MB. Más de la mitad fue esperar al Catastro.
- **Sin medir:** PC con 8 GB y otros procesadores. **Linux:** esta versión no la hemos probado; el paquete
  lo hace GitHub. Si pruebas algo de esto, cuéntalo en una incidencia.

## Instalación

**Paquete compilado:** descarga el archivo de tu sistema desde **Releases**, descomprímelo entero en
una carpeta y abre `terracorsa-app`. No hay instalador. Los ejecutables no están firmados, así que
Windows puede avisar la primera vez (*Más información → Ejecutar de todas formas*); comprueba antes
la suma SHA-256 que acompaña a la descarga.

**Desde el código** (Rust; en Linux, además las bibliotecas de desarrollo de GTK y WebKitGTK):

```bash
git clone https://github.com/terracorsa-project/terracorsa.git
cd terracorsa
cargo build --release -p terracorsa-app -p terracorsa-cli
```

## Tu primer tramo en cinco pasos

1. Abre `terracorsa-app`. Recomendado: en **Ajustes → Caché y datos**, descarga las texturas
   fotográficas (una sola vez).
2. Busca un pueblo o un puerto en la barra de arriba.
3. Marca en el mapa la salida y la meta (o usa **Buscar tramos** para que proponga candidatos).
   Empieza con un tramo corto, de 3 a 5 km.
4. Pulsa **Instalar en AC**. Si no encuentra el juego, escribe abajo la ruta de tu carpeta
   `assettocorsa\content\tracks`. La primera vez descarga mapa, relieve y foto: ten paciencia.
5. Abre Assetto Corsa y elige la pista.

Lo mismo desde la línea de órdenes:

```bash
terracorsa build --name navacerrada --mode rally --profile equilibrado \
  --bbox 40.768,-4.022,40.798,-3.992 \
  --waypoints "40.77150,-4.01200;40.78200,-4.00300" \
  --out ./out/navacerrada --online
```

Y copia `./out/navacerrada` a `assettocorsa/content/tracks/navacerrada`.

## Qué no está bien todavía

- **Taludes y laderas:** se ven lisos y borrosos de cerca; en los cortes de roca hay piedras
  estiradas y picos que no parecen roca.
- **Pueblos:** los edificios son cajas con pocas variantes, hay muros demasiado altos o gruesos y
  los bordes de la calle hacen dientes en algunos cruces.
- **Vegetación:** pocas especies, árboles muy parecidos entre sí.
- **Asfalto:** quedan algunos saltos pequeños bajo las ruedas.
- **Glorietas y enlaces complejos** pueden salir simplificados o mal.
- **Fuera de España** hay menos detalle: sin Catastro ni red oficial de carreteras. Catorce países
  tienen relieve o foto oficiales, en todo o en parte ([lista](docs/paises.md)), pero casi ningún tramo
  se ha conducido. En el resto, relieve de unos 30 m y foto de unos 10 m.
- **La pista es la del dato:** si el mapa abierto tiene mal una carretera, la pista también.
- **Sin probar o a medias:** la carga dinámica dentro del juego (`--live-csp`) es solo una idea esbozada, y
  las trazas GPX solo se cargan desde la línea de órdenes. La exportación a Assetto Corsa Rally
  (`--sim ac-rally`) es un esbozo que no da una pista jugable.

## Echa una mano

La beta sale para que la pruebe gente en carreteras que nadie ha probado. Todo suma:

- **Genera la carretera que mejor conozcas** y [cuenta qué falla](https://github.com/TerraCorsa-Project/terracorsa/issues/new/choose), aunque sea pequeño.
- **Datos de tu país o ciudad:** relieve, foto aérea, edificios o árboles con licencia abierta. Con el
  enlace oficial ya ayudas; si es un servicio estándar, se añade [sin tocar Rust](docs/paises.md#cómo-añadir-una-fuente-para-tu-país).
- **Normas de tu país:** señales, color de las líneas y límites de velocidad.
- **Código, traducciones, texturas propias y sugerencias.** Empieza por [CONTRIBUTING.md](CONTRIBUTING.md).

## Cómo avisar de un fallo

Examina la pista y adjunta lo que salga:

```bash
terracorsa audit "ruta/a/assettocorsa/content/tracks/mi_tramo" --exam --shots fallos
```

Imprime los fallos del peor al menos grave, con el metro del tramo, y guarda en `fallos/` una foto
de cada uno de los peores. Abre una incidencia en el repositorio con ese texto, las fotos, tu código
de tramo (botón **Copiar código**), la versión y el modo que usaste. Si lo que falla es la
generación, pega el mensaje de error entero.

El código de tramo lleva las coordenadas: no lo compartas si no quieres decir de dónde es.

## Datos y licencias

El repositorio no incluye datos ni texturas de terceros: se descargan de su fuente a tu equipo, y
cada pista generada lleva un `ATTRIBUTION.txt` con las fuentes que ha usado. **Si compartes una
pista, comparte ese fichero y respeta sus licencias.**

| Dato | Fuente | Licencia |
| --- | --- | --- |
| Carreteras, edificios, usos del suelo, señales | [OpenStreetMap](https://www.openstreetmap.org/copyright) (Overpass o extractos de [Geofabrik](https://download.geofabrik.de/)) | ODbL 1.0 |
| Relieve, foto aérea y red de carreteras (España) | [IGN España / CNIG](https://www.ign.es) | CC BY 4.0 |
| Edificios y tapias (España) | [Dirección General del Catastro](https://www.catastro.hacienda.gob.es) | Datos abiertos, con atribución |
| Relieve y ortofoto (otros países) | IGN France, swisstopo, PDOK y otros organismos oficiales (ver `providers/`) | La de cada uno, anotada en su fichero; todas permiten uso comercial |
| Relieve global | AWS Terrain Tiles / Terrarium | Según sus fuentes, con atribución |
| Foto aérea global | [EOxCloudless](https://cloudless.eox.at) 2016, EOX IT Services GmbH (contiene datos modificados de Copernicus Sentinel 2016) | CC BY 4.0 |
| Texturas fotográficas | [ambientCG](https://ambientcg.com/), [Poly Haven](https://polyhaven.com/) | CC0 1.0 |
| Tipografía de las señales | [CCRIGE](https://github.com/swaree/CCRIGE) | SIL OFL 1.1 |
| Dibujos de señales españolas | [Wikimedia Commons](https://commons.wikimedia.org/wiki/Category:SVG_road_signs_in_Spain) | Dominio público |
| Mapa y buscador de la aplicación | Teselas y Nominatim de OpenStreetMap, PNOA | Sus condiciones de uso |

Las bibliotecas incluidas en los ejecutables están en `LICENCIAS-TERCEROS.txt`.

## Más

- [Países y calidad de los datos](docs/paises.md) (fuera de España, experimental)
- [Cómo funciona](docs/como-funciona.md) · [Solución de problemas](docs/problemas.md)
- [Contribuir](CONTRIBUTING.md) · [Arquitectura](docs/ARCHITECTURE.md)

## Licencia

**GNU Affero General Public License v3.0 o posterior** ([LICENSE](LICENSE)): puedes usar, estudiar,
modificar y compartir TerraCorsa; si distribuyes una versión modificada o la ofreces por red, tienes
que compartir su código con la misma licencia. Proyecto independiente, sin relación con los autores
de Assetto Corsa.
