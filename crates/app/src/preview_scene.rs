// SPDX-License-Identifier: AGPL-3.0-or-later

//! Escenas de vista previa que el servidor local guarda y sirve por HTTP.
//!
//! El JSON de `/api/preview` lleva el manifiesto (nombres, materiales, tamaños y
//! desplazamientos); los vértices y las texturas se piden aparte a
//! `/api/preview/scene.bin?id=…` y `/api/preview/texture?id=…&name=…`, así que una pista de
//! pueblo no viaja como decenas de megabytes de números dentro de una respuesta JSON.
//!
//! Solo se conservan las últimas escenas: el visor pide la suya nada más recibir la respuesta,
//! y una generación nueva deja obsoletas a las anteriores.
//!
//! Cada escena guarda además la caja geográfica de su foto aérea. Con ella, «Reintentar» puede
//! volver a pedir solo las teselas que faltan (las buenas salen de la caché de disco), recomponer
//! la textura y servirla en el mismo sitio, sin regenerar la escena ni mover la cámara.

use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use terracorsa_pipeline::{OrthoTileSummary, PreviewScene};

/// Escenas que se mantienen vivas a la vez (solo la última vista previa generada).
const KEPT_SCENES: usize = 1;

/// Lo que hace falta para rehacer la foto aérea de una escena sin tocarla: una entrada por
/// loseta de terreno (su caja, su textura y el lado pedido) y cuántas llegaron bien.
#[derive(Debug, Clone)]
struct OrthoContext {
    tiles: Vec<OrthoTileSummary>,
    good_tiles: u32,
}

struct Entry {
    id: u64,
    scene: Arc<PreviewScene>,
    ortho: Option<OrthoContext>,
    /// Texturas recompuestas por un reintento; se sirven en lugar de las de la escena.
    refreshed: HashMap<String, Vec<u8>>,
    /// Cambia con cada recompostura: la URL lleva la versión para que el visor no use la caché.
    version: u64,
}

#[derive(Default)]
struct Registry {
    scenes: VecDeque<Entry>,
}

static NEXT_ID: AtomicU64 = AtomicU64::new(1);
static REGISTRY: OnceLock<Mutex<Registry>> = OnceLock::new();

fn registry() -> &'static Mutex<Registry> {
    REGISTRY.get_or_init(|| Mutex::new(Registry::default()))
}

/// Guarda la escena y devuelve el identificador con el que el visor la pedirá.
pub fn register(scene: PreviewScene) -> u64 {
    let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let mut registry = registry().lock().expect("preview registry poisoned");
    while registry.scenes.len() >= KEPT_SCENES {
        registry.scenes.pop_front();
    }
    registry.scenes.push_back(Entry {
        id,
        scene: Arc::new(scene),
        ortho: None,
        refreshed: HashMap::new(),
        version: 0,
    });
    id
}

/// Retira las escenas guardadas para liberar la memoria antes de generar la siguiente vista previa.
pub fn clear() {
    let mut registry = registry().lock().expect("preview registry poisoned");
    registry.scenes.clear();
}

/// Cuántas escenas mantiene vivas el servidor ahora mismo.
pub fn active_count() -> usize {
    let registry = registry().lock().expect("preview registry poisoned");
    registry.scenes.len()
}

/// Ata la foto aérea de la escena: sus losetas y cuántas llegaron bien.
pub fn attach_ortho(id: u64, tiles: Vec<OrthoTileSummary>, good_tiles: u32) {
    let mut registry = registry().lock().expect("preview registry poisoned");
    if let Some(entry) = registry.scenes.iter_mut().find(|entry| entry.id == id) {
        entry.ortho = Some(OrthoContext { tiles, good_tiles });
    }
}

/// Losetas de la foto aérea de la escena, si tiene alguna.
pub fn ortho_tiles(id: u64) -> Option<Vec<OrthoTileSummary>> {
    let registry = registry().lock().expect("preview registry poisoned");
    registry
        .scenes
        .iter()
        .find(|entry| entry.id == id)
        .and_then(|entry| entry.ortho.as_ref().map(|ortho| ortho.tiles.clone()))
}

/// Escena registrada con ese identificador, si todavía está viva.
pub fn get(id: u64) -> Option<Arc<PreviewScene>> {
    let registry = registry().lock().expect("preview registry poisoned");
    registry
        .scenes
        .iter()
        .find(|entry| entry.id == id)
        .map(|entry| Arc::clone(&entry.scene))
}

/// Sustituye las texturas de las losetas recompuestas y devuelve sus nombres y la versión.
pub fn set_ortho_textures(
    id: u64,
    refreshed: Vec<(String, Vec<u8>)>,
) -> Option<(Vec<String>, u64)> {
    let mut registry = registry().lock().expect("preview registry poisoned");
    let entry = registry.scenes.iter_mut().find(|entry| entry.id == id)?;
    entry.ortho.as_ref()?;
    let mut names = Vec::with_capacity(refreshed.len());
    for (name, bytes) in refreshed {
        names.push(name.clone());
        entry.refreshed.insert(name, bytes);
    }
    entry.version += 1;
    Some((names, entry.version))
}

/// Cuántas teselas llegaron bien la última vez que se tocó la foto de esta escena.
pub fn record_good_tiles(id: u64, good_tiles: u32) {
    let mut registry = registry().lock().expect("preview registry poisoned");
    if let Some(entry) = registry.scenes.iter_mut().find(|entry| entry.id == id) {
        if let Some(ortho) = entry.ortho.as_mut() {
            ortho.good_tiles = good_tiles;
        }
    }
}

/// Teselas buenas antes del último reintento, para poder decir cuántas se recuperaron.
pub fn good_tiles(id: u64) -> Option<u32> {
    let registry = registry().lock().expect("preview registry poisoned");
    registry
        .scenes
        .iter()
        .find(|entry| entry.id == id)
        .and_then(|entry| entry.ortho.as_ref().map(|ortho| ortho.good_tiles))
}

/// Bytes de una textura de la escena: la recompuesta manda sobre la que trajo la vista previa.
pub fn texture(id: u64, name: &str) -> Option<Vec<u8>> {
    let registry = registry().lock().expect("preview registry poisoned");
    let entry = registry.scenes.iter().find(|entry| entry.id == id)?;
    if let Some(bytes) = entry.refreshed.get(name) {
        return Some(bytes.clone());
    }
    entry.scene.texture(name).map(<[u8]>::to_vec)
}

/// Tipo MIME de una textura por su contenido: el `.kn5` guarda PNG (`sc6969` lo exige) y la
/// ortofoto puede llegar en JPEG.
pub fn texture_content_type(bytes: &[u8]) -> &'static str {
    if bytes.starts_with(b"\x89PNG") {
        "image/png"
    } else if bytes.starts_with(&[0xFF, 0xD8, 0xFF]) {
        "image/jpeg"
    } else {
        "application/octet-stream"
    }
}
