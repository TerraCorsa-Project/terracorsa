# Publicar una versión de TerraCorsa

Esta es la guía de la versión que se le da a la gente: un `.zip` para Windows y un
`.tar.gz` para Linux, con los mismos ficheros dentro, sacados siempre de la misma
manera. **Nada de esto publica solo:** la release se crea como borrador y
pre-release, y la publica una persona después de probarla.

## Lo que hay

| Pieza | Para qué |
| --- | --- |
| `scripts/empaquetar.sh` | El paquete de Linux (`terracorsa-<versión>-linux-x64.tar.gz`). |
| `scripts/empaquetar.ps1` | El paquete de Windows (`terracorsa-<versión>-windows-x64.zip`). |
| `scripts/paquete-contenido.txt` | La lista de lo que va dentro. La leen los dos scripts. |
| `scripts/licencias.py` + `scripts/licencias-permitidas.txt` | El aviso de terceros y la comprobación de licencias. |
| `.github/workflows/paquete.yml` | Lo mismo, en los runners de GitHub, y la release en borrador. |

Los dos scripts hacen exactamente lo mismo: compilan en release, copian los dos
ejecutables y lo que diga `scripts/paquete-contenido.txt`, escriben un
`LEEME.txt` corto, generan `LICENCIAS-TERCEROS.txt`, ponen las sumas en
`SHA256SUMS` y sacan el archivo con su `.sha256` al lado. `scripts/empaquetar.sh`
delega en el `.ps1` si se lanza desde Git Bash en Windows.

Dentro del paquete hay siempre lo mismo:

```text
terracorsa-<versión>-<sistema>-x64/
  terracorsa(.exe)          línea de órdenes
  terracorsa-app(.exe)      aplicación de escritorio
  LEEME.txt                 cómo arrancar y qué hace falta
  LICENSE                   AGPL-3.0-or-later, el texto completo
  LICENCIAS-TERCEROS.txt    las licencias de todas las bibliotecas
  SHA256SUMS                sumas de los dos ejecutables
  README.md, README.en.md, CONTRIBUTING.md
  docs/
```

## 1. Antes de empaquetar

1. `main` en verde y todo fusionado:
   ```bash
   cargo clippy --workspace --all-targets -- -D warnings
   cargo test --workspace
   bun test src-ui        # solo si has tocado crates/app/src-ui
   ```
2. Si has tocado `crates/app/src-ui`, regenera `crates/app/ui/app.js` y comitéalo:
   ```bash
   cd crates/app && bun build src-ui/main.ts --outfile ui/app.js --target browser --format iife
   ```
   El paquete **no** lleva `bun`: usa el `ui/app.js` que va en el repositorio
   (está dentro del binario, no es un fichero suelto).
3. README, `docs/` y `CONTRIBUTING.md` al día: van dentro del paquete tal cual.
4. Prueba la aplicación en Windows y en Linux antes de dar la versión por buena.

## 2. Subir la versión

La versión sale de un único sitio: `[workspace.package] version` de `Cargo.toml`.

1. Cámbiala ahí (por ejemplo, de `0.1.0-beta` a `0.2.0`).
2. Refresca el `Cargo.lock`, que también lleva la versión de los crates del
   workspace:
   ```bash
   cargo metadata --format-version 1 > /dev/null
   ```
3. Comitéalo todo junto (`Cargo.toml` y `Cargo.lock`).

Los scripts compilan con `--locked`, así que si se te olvida el `Cargo.lock` el
empaquetado **falla** en vez de sacar un paquete con una versión a medias. Si le
pasas `--version` a un script (el workflow lo hace con la etiqueta), la versión
tiene que coincidir con `Cargo.toml` o el script se para.

## 3. El paquete de Linux, a mano

```bash
./scripts/empaquetar.sh --check
```

- `--check` descomprime el `.tar.gz` en un temporal y arranca el `terracorsa`
  de dentro; además comprueba con `ldd` que `terracorsa-app` encuentra sus
  bibliotecas. Es lo mínimo antes de dar un paquete por bueno.
- Deja `dist/terracorsa-<versión>-linux-x64.tar.gz` y
  `dist/terracorsa-<versión>-linux-x64.tar.gz.sha256`. `dist/` está en
  `.gitignore`.
- Compila `terracorsa-cli` y `terracorsa-app` en perfil `release`. Con
  `--no-build` reutiliza lo que ya haya en `target/release/`; con
  `--profile debug` empaqueta la compilación de depuración (va bien para probar
  el script rápido, pero **no** es lo que se publica).
- `--offline` pasa `--offline` a cargo. Con `CARGO=/ruta/a/un/cargo-envuelto`
  usa ese en vez de `cargo` (así se puede lanzar con el envoltorio de turnos que
  se usa en el portátil de desarrollo).
- El aviso `LICENCIAS-TERCEROS.txt` reproduce el texto de las licencias de las
  fuentes que cargo tenga ya descargadas. Para que salga completo (y como el del
  workflow, que hace `cargo fetch --locked` antes), lanza una vez
  `cargo fetch --locked`: descarga las fuentes de todas las plataformas y no
  compila nada.

Comprobar la descarga como lo hará quien lo baje:

```bash
cd dist && sha256sum -c terracorsa-0.1.0-beta-linux-x64.tar.gz.sha256
```

## 4. El paquete de Windows, a mano

En PowerShell, con el toolchain MSVC de Rust instalado:

```powershell
.\scripts\empaquetar.ps1 -Check
```

Deja `dist\terracorsa-<versión>-windows-x64.zip` y su `.sha256`. Mismos ficheros
que el de Linux, con `.exe`.

Para compilar hace falta lo de siempre (Visual Studio Build Tools con C++). Para
**ejecutar** el paquete solo hace falta WebView2, que viene con Windows 11 y con
Windows 10 actualizado, y `curl`, que ya trae Windows 10 y 11.

## 5. El workflow de GitHub

`.github/workflows/paquete.yml` hace lo mismo en los runners, en dos trabajos
(`ubuntu-latest` y `windows-latest`), y deja los dos paquetes y el fichero de
sumas en una release **en borrador y pre-release**.

- Se dispara **solo** a mano (Actions → Paquete → Run workflow) o al subir una
  etiqueta `v*`. Nunca en cada push y nunca en pull requests.
- Permisos del token: `contents: read` en todo el workflow y `contents: write`
  únicamente en el trabajo que crea la release. No hay `pull_request_target` ni
  nada que escriba fuera de esa release.
- **Ojo, repositorio privado:** el workflow usa los runners de GitHub, y en un
  repositorio privado cada ejecución gasta minutos de la cuenta. Mientras
  TerraCorsa sea privado no se lanza: los paquetes se sacan a mano (secciones 3
  y 4), que es exactamente lo mismo que hace el workflow. Está escrito para
  cuando el repositorio sea público.
- Lo que hace, en orden: resolver la versión y la etiqueta, instalar GTK y
  WebKitGTK en Linux, `cargo fetch --locked` (para que las dos máquinas vean las
  mismas fuentes y el aviso de licencias salga idéntico), el script de cada
  sistema, y al final `gh release create --draft --prerelease`. Después comprueba
  que la release **sigue** siendo borrador y pre-release, y si no lo es, falla.

## 6. Sacar la versión, paso a paso

1. Todo en `main` y en verde (sección 1).
2. Sube la versión y comitea `Cargo.toml` y `Cargo.lock` (sección 2).
3. Haz el paquete de Linux y el de Windows en local y pruébalos (secciones 3 y 4).
4. Etiqueta y sube la etiqueta (esto es lo único que "dispara" algo):
   ```bash
   git tag -a v0.1.0-beta -m "TerraCorsa 0.1.0-beta"
   git push origin v0.1.0-beta
   ```
   Si prefieres probar antes sin etiqueta, lanza el workflow a mano con la versión
   en blanco: usa la de `Cargo.toml` y crea el borrador `v<versión>`. Un borrador
   no crea la etiqueta hasta que se publica.
5. Espera a que el workflow termine y míralo: tiene que estar en verde y la
   release en borrador tiene que llevar `terracorsa-<versión>-linux-x64.tar.gz`,
   `terracorsa-<versión>-windows-x64.zip`, sus dos `.sha256` y `SHA256SUMS`.
6. Descárgalos **de la release** (no de tu carpeta) y compruébalos:
   ```bash
   sha256sum -c terracorsa-0.1.0-beta-linux-x64.tar.gz.sha256
   ```
   ```powershell
   Get-FileHash .\terracorsa-0.1.0-beta-windows-x64.zip -Algorithm SHA256
   ```
7. Pruébalos de verdad:
   - Windows: descomprime, abre `terracorsa-app.exe`, genera un tramo pequeño y
     míralo en Assetto Corsa; `terracorsa.exe --help` tiene que responder.
   - Linux: `tar -xzf`, `chmod +x terracorsa terracorsa-app`, `./terracorsa --help`
     y abre la ventana en un escritorio real.
   - Lee `LEEME.txt` como si no supieras nada del proyecto: si algo no cuadra, se
     arregla antes de publicar.
8. Si algo está mal: arregla, comitea, sube otra vez la etiqueta (`git tag -f`) o
   relanza el workflow. Los ficheros se suben con `--clobber`, así que el
   borrador se actualiza en el sitio. No edites a mano los ficheros de la
   release: si haces eso, lo que hay publicado deja de salir de una etiqueta.
9. **Publicar:** entra en la release, desmarca *Set as a pre-release* y *Set as a
   draft* y publica. En ese momento se crea la etiqueta, si no existía.
10. Avisa de la versión y, si hace falta notas para la gente, escríbelas antes de
    publicar (el workflow pone un texto genérico).

## 7. Cambiar lo que va dentro

- Para añadir o quitar un documento, edita `scripts/paquete-contenido.txt`: es la
  única lista y la leen los dos scripts, así que el paquete de Windows y el de
  Linux no se pueden separar. Las carpetas se copian enteras.
- Los **dos ejecutables** no están en esa lista: son el motivo del paquete y
  están escritos en los dos scripts. Si algún día hay un tercer binario, hay que
  añadirlo en `scripts/empaquetar.sh` y en `scripts/empaquetar.ps1` (y al
  `SHA256SUMS`).
- El `LEEME.txt` se escribe desde cada script; si cambias algo de cómo se arranca
  o de lo que hace falta, cámbialo en los dos.

## 8. Licencias de terceros

`scripts/licencias.py` lee `cargo metadata`, coge todas las dependencias de
`Cargo.lock` y comprueba la expresión de licencia de cada una contra
`scripts/licencias-permitidas.txt`:

- Si todas encajan, escribe `LICENCIAS-TERCEROS.txt` con la lista de componentes
  y el texto completo de cada licencia (lo saca del árbol de fuentes que cargo
  ya tiene descargado; no va a la red).
- Si alguna no encaja, o no declara licencia, **el paquete no se hace**: sale con
  error y dice qué componente y qué licencia es.
- Hacen falta `python3` (o `python`) para empaquetar. No es una dependencia del
  programa, solo de la herramienta de empaquetado.

Si de verdad un componente con otra licencia es compatible con AGPL-3.0-or-later,
se añade su identificador SPDX a `scripts/licencias-permitidas.txt` con un
comentario que diga por qué. Las excepciones de SPDX (`... WITH ...`) van con el
prefijo `exc `.

## 9. Cuando algo falla

| Lo que sale | Qué es |
| --- | --- |
| `me pides la version X y Cargo.toml dice Y` | La etiqueta y `Cargo.toml` no coinciden: sube la versión y vuelve a etiquetar. |
| `the lock file ... needs to be updated` | Te falta el `Cargo.lock`: `cargo metadata --format-version 1 > /dev/null` y comitéalo. |
| `las licencias de las dependencias no valen para AGPL-3.0-or-later` | Alguna dependencia nueva trae otra licencia: mira la lista que imprime y decide (sección 8). |
| `no esta target/release/terracorsa` | Has usado `--no-build` sin compilar antes. |
| `Package libwebkit2gtk-4.1-dev was not found` (en el workflow) | Cambió el nombre del paquete en la imagen Ubuntu: actualiza el paso de dependencias. |
| `a terracorsa-app le faltan bibliotecas` | El paquete se hizo en una máquina sin GTK/WebKitGTK: compila donde estén las bibliotecas de desarrollo. |
| `La release ... no es borrador y pre-release` | Alguien publicó el borrador antes de tiempo. El workflow se para; no vuelve a tocarlo. |

## 10. Lo que esta guía no cubre

- Firmar los binarios (no hay firma de código todavía) ni un instalador: se
  entrega un `.zip` y un `.tar.gz` para descomprimir.
- Publicar en sitios que no sean la release de GitHub.
- Actualizaciones automáticas: cada versión se descarga a mano.
