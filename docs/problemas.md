**Español** · [English](troubleshooting.md)

# Solución de problemas

Guía práctica para resolver los fallos más habituales al descargar datos, generar pistas o cargarlas en Assetto Corsa.

---

## 1. Fuentes externas caídas o lentas

Ningún servicio externo bloquea por completo tu trabajo si ya tienes alternativas o caché, aunque cada uno se comporta de forma distinta:

### Overpass API no responde o da error de límite (`429` / `504`)
- TerraCorsa prueba varios espejos públicos de Overpass y reutiliza cualquier respuesta que ya esté en tu caché.
- Si el recuadro de la etapa es demasiado grande para que un espejo lo conteste de una vez (la consulta agota el tiempo o la memoria del servidor), TerraCorsa lo parte en teselas, las pide por separado y las une: la etapa se genera con los mismos datos, algo más despacio. Cada tesela queda en la caché en disco, así que un reintento continúa donde se quedó.
- Si **ningún** espejo devuelve datos, el error dice qué contestó cada uno y qué región cubre la zona.
- **Solución:** descarga una sola vez la región completa desde **Ajustes → Regiones sin conexión** (por ejemplo `spain` o tu comunidad/país) o por consola:
  ```bash
  terracorsa regions list --parent spain
  terracorsa regions download <id-de-region>
  ```
  Con la región descargada, las generaciones dejan de depender de Overpass.

### El servicio de relieve (IGN MDT) no responde o no hay datos de altura
- Si el proveedor nacional falla, TerraCorsa intenta automáticamente el respaldo global (AWS Terrain Tiles, ~30 m de celda) y te avisa en el registro.
- Si **ningún** proveedor de relieve responde (por ejemplo, sin conexión y sin datos en caché), `build` se detiene en lugar de generar una pista plana por accidente.
- **Solución:**
  - Comprueba tu conexión y reintenta con `--online` (o con el botón *Reintentar* en la app).
  - Si quieres generar la carretera en llano a propósito para probar la geometría, acepta generar en llano en el aviso de la app o añade `--allow-flat` en la CLI (el fichero `README_TRACK.txt` de la pista dejará constancia).

### La foto aérea (PNOA) falta, tarda o llega incompleta
- Si falla la ortofoto o faltan algunas teselas, la pista se genera igualmente usando un color o textura genérica del terreno donde falten, y aparece un aviso indicando cuántas teselas fallaron.
- **Solución:** en la vista previa 3D de la aplicación pulsa **Reintentar** en el aviso de foto aérea para pedir únicamente las teselas que faltaron sin regenerar toda la escena.

### El Catastro va lento o no responde (España)
- El servicio WFS del Catastro a veces responde despacio en horas punta. Si una tesela falla, la pista sigue generándose con los edificios de OpenStreetMap.
- **Solución:** si solo quieres probar un trazado rápido o evitar esperas, desactiva **Completar edificios con el Catastro** en **Ajustes → Calidad** o pasa `--no-catastro-buildings` en `terracorsa build`.

### Falla la descarga de texturas fotográficas CC0 (ambientCG / Poly Haven)
- Si alguna textura no descarga, TerraCorsa usa sus texturas procedurales integradas para esas superficies y sigue generando pistas sin error.
- **Solución:** vuelve a lanzar `terracorsa textures download` (o pulsa **Reintentar** en **Ajustes → Caché y datos**); solo descargará las que falten.

---

## 2. Trabajar sin conexión a internet

- **Qué funciona sin internet:**
  - `terracorsa demo` (escena sintética de prueba).
  - Cualquier zona cuya región de Geofabrik hayas descargado antes (`regions download`) y cuyas teselas de relieve, ortofoto y Catastro ya estén en tu caché por una ejecución previa.
- **Qué necesita internet al menos la primera vez:**
  - Consultar una zona nueva en Overpass o descargar una región de Geofabrik.
  - Descargar las teselas nuevas de relieve y ortofoto de una zona.
  - Descargar las texturas fotográficas CC0 (`terracorsa textures download`) y la tipografía oficial de señales `CCRIGE.otf` (se descarga una vez a la caché en la primera exportación de pista; si falla sin red la primera vez, el mensaje de error indica la carpeta exacta donde puedes copiar `CCRIGE.otf` y su `LICENSE` manualmente).
  - Abrir la ventana de `terracorsa-app` con mapa 2D y visor 3D (Leaflet y Three.js se cargan desde CDN).
- **Caché personalizada:** si necesitas mover o aislar la caché en otro disco, cámbiala desde **Ajustes → Caché y datos → Carpeta de caché** o exporta la variable de entorno `TERRACORSA_CACHE_DIR`.

---

## 3. Poca RAM, cierres inesperados o mucha lentitud

1. **Cambia al modo Tranquilo:** la pista es la misma; trabaja con 1 o 2 hilos, ocupa menos memoria y deja el PC usable, aunque tarda más. En la línea de órdenes, `--profile tranquilo`. Si queda menos de 1 GB de memoria o de disco, TerraCorsa no empieza y lo dice.
2. **Reduce el radio del horizonte:** en **Ajustes → Calidad**, elige en **Radio del horizonte** `3 km` o `1 km` (de serie son 12 km), y deja **Densidad de árboles** en `Normal` o `Baja`.
3. **No lances dos generaciones a la vez:** cada generación activa usa memoria y CPU intensivos.
4. **Comprueba el tamaño de la caja:** en España, una caja demasiado grande que supere el máximo de 24 teselas del IGN MDT05 (~25 × 22 km) dará error antes de agotar la memoria. Recorta la caja al tramo real que vas a conducir.

---

## 4. La pista no aparece en Assetto Corsa o Content Manager

1. **Comprueba la estructura de carpetas:** dentro de `...\assettocorsa\content\tracks\<nombre_pista>\` deben estar directamente `models.ini`, los archivos `.kn5`, `data\` y `ui\`. Un fallo muy común al copiar a mano es crear una doble carpeta `mi_pista\mi_pista\models.ini`, en cuyo caso AC no la detecta.
2. **Nombre válido (`slug`):** usa minúsculas, números y guiones bajos (`mi_tramo`), sin espacios ni tildes en el nombre de carpeta (`--name` lo normaliza automáticamente).
3. **No encuentra Assetto Corsa:** si el juego no está en una carpeta de Steam habitual, escribe a mano tu carpeta `assettocorsa/content/tracks` en el campo de ruta de la barra inferior antes de pulsar **Instalar en AC**.
4. **Generaste con otro destino (`--sim`):** el único que produce una pista es `ac`, el de por defecto.
5. **Se ve la pista, pero sin lluvia ni farolas nocturnas:** asegúrate de tener **Custom Shaders Patch (CSP)** activado en Content Manager para que el juego cargue `extension/ext_config.ini`.

---

## 5. Otros errores frecuentes

- **Error `curl` no encontrado:** `crates/core-geo` ejecuta `curl` del sistema para las descargas. Instálalo (en Linux: `sudo apt install curl` o equivalente; en Windows 10/11 ya viene incluido).
- **El código `terracorsa:v1/…` da error al pegarlo:** comprueba que lo has copiado entero desde `terracorsa:v1/` sin cortes, que un tramo lleva al menos 2 puntos y un circuito al menos 3, y en la CLI no mezcles `--code` con `--waypoints` ni `--gpx`.
- **Error al cargar un GPX (`--gpx`):** el fichero debe contener al menos dos puntos `<trkpt>` o `<rtept>`.

---

*Volver al [README](../README.md) · Ver [Cómo funciona TerraCorsa](como-funciona.md)*
