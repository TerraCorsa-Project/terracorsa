// SPDX-License-Identifier: AGPL-3.0-or-later

//! Reutilización de una exportación al instalar en Assetto Corsa.
//!
//! Vista previa, Exportar e Instalar hacían el mismo trabajo tres veces: la app regeneraba la
//! pista entera desde cero en cada paso. Exportar deja la pista completa en su carpeta temporal;
//! si Instalar pide exactamente la misma pista (misma caja, misma ruta, mismo perfil, mismas
//! opciones y misma versión de la app) y esa carpeta sigue como se dejó, se copia a la carpeta de
//! AC en vez de volver a generarla.
//!
//! La clave es el texto canónico de todos esos datos, y el registro guarda además el manifiesto
//! que se devolvió al exportar para contestar a Instalar con la misma forma.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use terracorsa_pipeline::{
    normalize_horizon_km, BuildRequest, BuildSummary, RouteStyle, SimTarget, TrackModeSpec,
};

/// Nombre del fichero donde queda la última exportación completa.
const RECORD_FILE: &str = "last-export.json";

/// Clave de una generación: la caja, la ruta, el perfil, las opciones y la versión de la app.
///
/// Se guarda como texto canónico (y no como un número) para que dos ejecuciones de la misma app
/// la calculen igual y para poder leerla en el fichero cuando algo no se reutiliza.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct BuildKey(String);

impl BuildKey {
    pub(crate) fn of(req: &BuildRequest) -> Self {
        let mut parts = Vec::new();
        parts.push("v=1".to_string());
        parts.push(format!("app={}", env!("CARGO_PKG_VERSION")));
        parts.push(format!("slug={}", req.slug));
        // The Content Manager card is part of the export: a new name, language or metadata switch
        // must not reuse a folder written with the old card.
        parts.push(format!("name={}", req.display_name));
        parts.push(format!("card_meta={}", req.include_metadata));
        parts.push(format!("card_lang={:?}", req.card_language));
        parts.push(format!("mode={}", mode_text(&req.mode)));
        parts.push(format!("profile={}", req.profile.cli_name()));
        parts.push(format!("sim={}", sim_text(req.sim)));
        parts.push(format!(
            "bbox={:.7},{:.7},{:.7},{:.7}",
            req.bbox[0], req.bbox[1], req.bbox[2], req.bbox[3]
        ));
        parts.push(format!(
            "grid={}",
            req.grid_slots.map_or_else(|| "-".to_string(), |n| n.to_string())
        ));
        parts.push(format!("spawn={}", spawn_text(req.custom_spawn)));
        parts.push(format!("style={}", style_text(req.route_style)));
        // The quality options change what the exporter writes, so another photo level, tree
        // density or landscape ring must not reuse a folder built with the old ones. The horizon
        // is rounded like the engine does, so 2 and 3 km stay the same track.
        parts.push(format!("photo={}", req.photo_resolution.wire()));
        parts.push(format!("trees={}", req.tree_density.wire()));
        parts.push(format!("horizon={}", normalize_horizon_km(req.horizon_km)));
        // The official road network fills lanes, width and surface, so a track built with it is not
        // the folder the build without it left behind.
        parts.push(format!("official={}", req.official_roads));
        // The Catastro adds houses and floors: a folder built without them is not this track.
        parts.push(format!("catastro_fill={}", req.fill_catastro_buildings));
        // The surface core replaces the ground and road meshes: an export from one mode is not
        // the scene the other produces.
        parts.push(format!("surface_core={}", req.surface_core));
        parts.push(format!("flat={}", req.allow_flat_terrain));
        parts.push(format!("live={}", req.live_csp));
        parts.push(format!("online={}", req.online));
        Self(parts.join("|"))
    }

    pub(crate) fn text(&self) -> &str {
        &self.0
    }
}

fn points(pts: &[[f64; 2]]) -> String {
    let mut out = String::new();
    for (i, p) in pts.iter().enumerate() {
        if i > 0 {
            out.push(';');
        }
        out.push_str(&format!("{:.7},{:.7}", p[0], p[1]));
    }
    out
}

fn mode_text(mode: &TrackModeSpec) -> String {
    match mode {
        TrackModeSpec::RallyStage { waypoints } => format!("rally:{}", points(waypoints)),
        TrackModeSpec::StreetCircuit { waypoints } => format!("circuit:{}", points(waypoints)),
        TrackModeSpec::FreeRoam { polygon } => format!("free:{}", points(polygon)),
    }
}

fn sim_text(sim: SimTarget) -> &'static str {
    match sim {
        SimTarget::AssettoCorsa => "ac",
        SimTarget::AssettoCorsaRally => "ac-rally",
    }
}

fn style_text(style: RouteStyle) -> &'static str {
    match style {
        RouteStyle::Auto => "auto",
        RouteStyle::FullRoad => "full-road",
        RouteStyle::UrbanCircuit => "urban-circuit",
        RouteStyle::MixedGravel => "mixed-gravel",
    }
}

fn spawn_text(spawn: Option<[f64; 4]>) -> String {
    match spawn {
        Some(v) => format!("{:.7},{:.7},{:.7},{:.7}", v[0], v[1], v[2], v[3]),
        None => "-".to_string(),
    }
}

/// Un fichero de la exportación, con su tamaño, que es lo que se comprueba al reutilizarla.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct RecordedFile {
    pub name: String,
    pub size: u64,
}

/// La última exportación completa: su clave, dónde quedó y el manifiesto que se devolvió.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct ExportRecord {
    pub key: String,
    pub slug: String,
    pub dir: PathBuf,
    /// Hora de la exportación (`HH:MM`), para contarlo en el registro al reutilizarla.
    pub stamp: String,
    pub files: Vec<RecordedFile>,
    pub manifest: Value,
}

impl ExportRecord {
    /// Apunta una exportación recién terminada. El manifiesto se guarda sin las listas que solo
    /// sirven para pintar la vista previa: la respuesta de Instalar no las usa y el registro
    /// quedaría de varios megas.
    pub(crate) fn new(key: &BuildKey, summary: &BuildSummary, stamp: &str) -> Self {
        let files = recorded_files(&summary.output_dir).unwrap_or_default();
        Self {
            key: key.text().to_string(),
            slug: summary.slug.clone(),
            dir: summary.output_dir.clone(),
            stamp: stamp.to_string(),
            files,
            manifest: compact_manifest(summary),
        }
    }
}

pub(crate) fn recorded_files(dir: &Path) -> io::Result<Vec<RecordedFile>> {
    fn walk(dir: &Path, root: &Path, out: &mut Vec<RecordedFile>) -> io::Result<()> {
        for entry in fs::read_dir(dir)? {
            let entry = entry?;
            let path = entry.path();
            if path.is_dir() {
                walk(&path, root, out)?;
            } else if path.is_file() {
                let name = path
                    .strip_prefix(root)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                out.push(RecordedFile {
                    name,
                    size: entry.metadata()?.len(),
                });
            }
        }
        Ok(())
    }
    let mut files = Vec::new();
    walk(dir, dir, &mut files)?;
    files.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(files)
}

fn compact_manifest(summary: &BuildSummary) -> Value {
    let mut value = serde_json::to_value(summary).unwrap_or(Value::Null);
    if let Some(object) = value.as_object_mut() {
        // La vista previa (mallas, materiales, texturas, línea de la IA) no viaja al registro: el
        // visor ya la tiene de la exportación y repetirla serían casi dos megas de manifiesto
        // para contestar a Instalar. Sin ella, la app no vuelve a pintar la escena al instalar.
        object.insert("preview".to_string(), Value::Null);
    }
    value
}

fn record_path(config_dir: &Path) -> PathBuf {
    config_dir.join(RECORD_FILE)
}

pub(crate) fn load(config_dir: &Path) -> Option<ExportRecord> {
    let raw = fs::read_to_string(record_path(config_dir)).ok()?;
    serde_json::from_str(&raw).ok()
}

pub(crate) fn save(config_dir: &Path, record: &ExportRecord) -> io::Result<()> {
    fs::create_dir_all(config_dir)?;
    let raw = serde_json::to_vec_pretty(record)?;
    let path = record_path(config_dir);
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, raw)?;
    fs::rename(&tmp, &path)
}

/// La exportación de `key`, si la hay y si su carpeta sigue como se dejó.
pub(crate) fn matching_record(config_dir: &Path, key: &BuildKey) -> Option<ExportRecord> {
    let record = load(config_dir)?;
    if record.key != key.text() || !is_intact(&record) {
        return None;
    }
    Some(record)
}

/// ¿Sigue la carpeta exportada con los mismos ficheros y tamaños?
pub(crate) fn is_intact(record: &ExportRecord) -> bool {
    if record.files.is_empty() || !record.dir.is_dir() {
        return false;
    }
    record.files.iter().all(|file| {
        fs::metadata(record.dir.join(&file.name)).is_ok_and(|meta| meta.is_file() && meta.len() == file.size)
    })
}

/// Copia terminada: el manifiesto que se contesta y la línea que va al registro.
pub(crate) struct CopyOutcome {
    pub manifest: Value,
    /// La única línea de diario de esta tirada, que la app apunta en el registro del día.
    pub entry: terracorsa_pipeline::LogEntry,
}

/// Copia la exportación en `out_dir` y devuelve el manifiesto que se contestó al exportar, con la
/// carpeta de destino y la hora de la exportación.
///
/// Se copia primero a una carpeta hermana y solo después se cambia por la de AC: si la copia se
/// corta a medias, la pista que hubiera antes sigue donde estaba.
pub(crate) fn install_copy(record: &ExportRecord, out_dir: &Path) -> io::Result<CopyOutcome> {
    let started = std::time::Instant::now();
    let staging = staging_dir(out_dir)?;
    if staging.exists() {
        fs::remove_dir_all(&staging)?;
    }
    fs::create_dir_all(&staging)?;
    copy_tree(&record.dir, &staging)?;
    if out_dir.exists() {
        fs::remove_dir_all(out_dir)?;
    }
    if let Some(parent) = out_dir.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::rename(&staging, out_dir)?;
    let elapsed = started.elapsed();

    let entry = terracorsa_pipeline::LogEntry {
        time: terracorsa_pipeline::journal::now_stamp().1,
        stage: "Instalar".to_string(),
        source: "copia local".to_string(),
        message: reused_note(&record.stamp),
        duration_ms: Some(elapsed.as_millis() as u64),
    };

    let mut manifest = record.manifest.clone();
    if let Some(object) = manifest.as_object_mut() {
        object.insert(
            "output_dir".to_string(),
            Value::String(out_dir.to_string_lossy().into_owned()),
        );
        // Nada se ha generado en esta tirada: los tiempos del motor no son suyos (la app pintaba
        // «Total 0ms»), los avisos ya se leyeron al exportar y el diario de la exportación se
        // repite entero si viaja en el manifiesto. Lo que queda es la línea de la copia.
        object.insert("timings".to_string(), Value::Null);
        object.insert("warnings".to_string(), Value::Array(Vec::new()));
        object.insert(
            "log".to_string(),
            serde_json::to_value(std::slice::from_ref(&entry)).unwrap_or(Value::Null),
        );
    }
    Ok(CopyOutcome { manifest, entry })
}

fn staging_dir(out_dir: &Path) -> io::Result<PathBuf> {
    let name = out_dir
        .file_name()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "la carpeta de AC no tiene nombre"))?;
    let mut staging = out_dir.to_path_buf();
    staging.set_file_name(format!(".{}.installing", name.to_string_lossy()));
    Ok(staging)
}

fn copy_tree(from: &Path, to: &Path) -> io::Result<()> {
    fs::create_dir_all(to)?;
    for entry in fs::read_dir(from)? {
        let entry = entry?;
        let source = entry.path();
        let target = to.join(entry.file_name());
        if source.is_dir() {
            copy_tree(&source, &target)?;
        } else {
            fs::copy(&source, &target)?;
        }
    }
    Ok(())
}

/// La línea que el registro dedica a la reutilización. El registro ya pone delante la fase
/// («Instalar»), así que aquí va solo lo que pasó.
pub(crate) fn reused_note(stamp: &str) -> String {
    format!("copiada la exportación de las {stamp} (misma zona, ruta y perfil)")
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_pipeline::{
        PhotoResolution, ResourceProfile, RouteStyle, SimTarget, TrackModeSpec, TreeDensity,
    };

    fn request() -> BuildRequest {
        BuildRequest {
            slug: "prueba".to_string(),
            display_name: "prueba".to_string(),
            mode: TrackModeSpec::RallyStage {
                waypoints: vec![[40.19, -5.53], [40.20, -5.52], [40.21, -5.51]],
            },
            profile: ResourceProfile::Medium,
            sim: SimTarget::AssettoCorsa,
            bbox: [40.17, -5.62, 40.20, -5.40],
            out_dir: PathBuf::from("salida"),
            live_csp: false,
            online: false,
            grid_slots: None,
            live_daemon_url: None,
            live_daemon_token: None,
            custom_spawn: None,
            route_style: RouteStyle::Auto,
            allow_flat_terrain: false,
            photo_resolution: Default::default(),
            tree_density: Default::default(),
            horizon_km: terracorsa_pipeline::DEFAULT_HORIZON_KM,
            cache_ortho: true,
            cache_elevation: true,
            official_roads: false,
            fill_catastro_buildings: true,
            surface_core: true,
            cache_dir: None,
            include_metadata: true,
            card_language: Default::default(),
        }
    }

    #[test]
    fn a_new_track_name_or_card_switch_changes_the_key() {
        let base = request();
        let mut renamed = request();
        renamed.display_name = "Otro nombre".to_string();
        assert_ne!(BuildKey::of(&base), BuildKey::of(&renamed));

        let mut bare_card = request();
        bare_card.include_metadata = false;
        assert_ne!(BuildKey::of(&base), BuildKey::of(&bare_card));
    }

    #[test]
    fn a_new_photo_resolution_tree_density_or_horizon_changes_the_key() {
        let base = request();

        let mut sharper_photo = request();
        sharper_photo.photo_resolution = PhotoResolution::High;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&sharper_photo),
            "la foto de nivel 17 cambia la pista exportada"
        );

        let mut more_trees = request();
        more_trees.tree_density = TreeDensity::High;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&more_trees),
            "otra densidad de árboles cambia la pista exportada"
        );

        let mut wider_landscape = request();
        wider_landscape.horizon_km = 5;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&wider_landscape),
            "otro horizonte cambia la pista exportada"
        );

        // El motor redondea el horizonte a los anillos que existen: 2 y 3 km son el mismo paisaje.
        let mut three = request();
        three.horizon_km = 3;
        let mut rounded = request();
        rounded.horizon_km = 2;
        assert_eq!(BuildKey::of(&three), BuildKey::of(&rounded));
    }

    #[test]
    fn asking_for_the_official_road_network_changes_the_key() {
        let base = request();
        let mut with_official = request();
        with_official.official_roads = true;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&with_official),
            "la red oficial rellena carriles, ancho y firme: no es la misma pista"
        );
    }

    #[test]
    fn asking_for_the_catastro_houses_changes_the_key() {
        let base = request();
        let mut without = request();
        without.fill_catastro_buildings = false;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&without),
            "las casas del Catastro son geometría: no es la misma pista"
        );
    }

    #[test]
    fn toggling_the_surface_core_changes_the_key() {
        let base = request();
        let mut without = request();
        without.surface_core = false;
        assert_ne!(
            BuildKey::of(&base),
            BuildKey::of(&without),
            "el núcleo de superficie cambia las mallas de suelo y calzada: no es la misma pista"
        );
    }

    #[test]
    fn moving_the_box_the_route_or_the_profile_changes_the_key_and_repeating_does_not() {
        let base = request();
        assert_eq!(
            BuildKey::of(&base),
            BuildKey::of(&request()),
            "pedir lo mismo dos veces tiene que dar la misma clave"
        );

        let mut other_box = request();
        other_box.bbox[2] += 0.0001;
        assert_ne!(BuildKey::of(&base), BuildKey::of(&other_box));

        let mut other_route = request();
        other_route.mode = TrackModeSpec::RallyStage {
            waypoints: vec![[40.19, -5.53], [40.20, -5.52], [40.21, -5.50]],
        };
        assert_ne!(BuildKey::of(&base), BuildKey::of(&other_route));

        let mut other_profile = request();
        other_profile.profile = ResourceProfile::Fast;
        assert_ne!(BuildKey::of(&base), BuildKey::of(&other_profile));
    }

    #[test]
    fn installing_copies_the_exported_folder_and_says_where_it_came_from() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let exported = tmp.path().join("export/prueba");
        fs::create_dir_all(exported.join("data")).expect("carpeta de la exportación");
        fs::write(exported.join("terrain.kn5"), b"terreno").expect("kn5");
        fs::write(exported.join("data/surfaces.ini"), b"[SURFACE_0]").expect("ini");

        let record = ExportRecord {
            key: "clave".to_string(),
            slug: "prueba".to_string(),
            dir: exported.clone(),
            stamp: "17:23".to_string(),
            files: recorded_files(&exported).expect("ficheros"),
            manifest: serde_json::json!({
                "slug": "prueba",
                "output_dir": exported,
                "timings": {"total_ms": 44000, "kn5_write_ms": 12000},
                "warnings": [],
            }),
        };

        let ac_dir = tmp.path().join("ac/prueba");
        fs::create_dir_all(&ac_dir).expect("carpeta de AC");
        fs::write(ac_dir.join("sobra.kn5"), b"de una pista anterior").expect("resto");

        let copied = install_copy(&record, &ac_dir).expect("copia");

        assert_eq!(
            fs::read(ac_dir.join("terrain.kn5")).expect("kn5 copiado"),
            b"terreno"
        );
        assert_eq!(
            fs::read(ac_dir.join("data/surfaces.ini")).expect("ini copiado"),
            b"[SURFACE_0]"
        );
        assert!(
            !ac_dir.join("sobra.kn5").exists(),
            "la carpeta de AC se reemplaza entera"
        );
        assert!(
            !tmp.path().join("ac/.prueba.installing").exists(),
            "la carpeta de paso no puede quedarse"
        );
        assert_eq!(
            copied.manifest["output_dir"],
            serde_json::json!(ac_dir.to_string_lossy()),
            "el manifiesto tiene que apuntar a la carpeta de AC"
        );
        assert!(
            copied.manifest["timings"].is_null(),
            "no se generó nada: el manifiesto no lleva tiempos del motor"
        );
        assert!(
            copied.entry.message.contains("17:23"),
            "la línea del registro tiene que decir de cuándo es la exportación: {}",
            copied.entry.message
        );
    }

    #[test]
    fn a_reused_install_writes_one_journal_line_and_none_of_the_export_run() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let exported = tmp.path().join("export/prueba");
        fs::create_dir_all(exported.join("data")).expect("carpeta de la exportación");
        fs::write(exported.join("terrain.kn5"), b"terreno").expect("kn5");

        let record = ExportRecord {
            key: "clave".to_string(),
            slug: "prueba".to_string(),
            dir: exported.clone(),
            stamp: "17:23".to_string(),
            files: recorded_files(&exported).expect("ficheros"),
            manifest: serde_json::json!({
                "slug": "prueba",
                "output_dir": exported,
                "timings": {"total_ms": 44000, "kn5_write_ms": 12000},
                "warnings": ["Texturas fotográficas incompletas"],
                "log": [
                    {"time": "17:10:01", "stage": "Inicio", "source": "app",
                     "message": "Exportación .kn5", "duration_ms": null},
                    {"time": "17:10:44", "stage": "Mallas", "source": "caché de disco",
                     "message": "120 mallas", "duration_ms": 43000},
                ],
            }),
        };

        let ac_dir = tmp.path().join("ac/prueba");
        let copied = install_copy(&record, &ac_dir).expect("copia");

        let log = copied
            .manifest["log"]
            .as_array()
            .expect("el manifiesto trae su diario");
        assert_eq!(
            log.len(),
            1,
            "Instalar no puede repetir el diario de la exportación: {log:?}"
        );
        assert_eq!(log[0]["stage"], serde_json::json!("Instalar"));
        let message = log[0]["message"].as_str().expect("mensaje");
        assert!(
            message.contains("17:23"),
            "la línea tiene que decir de cuándo es la exportación: {message}"
        );
        assert!(
            log[0]["duration_ms"].as_u64().is_some(),
            "la línea tiene que llevar el tiempo real de la copia: {log:?}"
        );
        assert!(
            copied.manifest["timings"].is_null(),
            "sin tiempos de generación: la app pintaba «Total 0ms»"
        );
        assert_eq!(
            copied.manifest["warnings"].as_array().map(Vec::len),
            Some(0),
            "la copia no es un aviso"
        );
    }

    #[test]
    fn a_touched_export_is_not_reused() {
        let tmp = tempfile::tempdir().expect("carpeta temporal");
        let exported = tmp.path().join("export/prueba");
        fs::create_dir_all(&exported).expect("carpeta de la exportación");
        fs::write(exported.join("terrain.kn5"), b"terreno").expect("kn5");
        let record = ExportRecord {
            key: BuildKey::of(&request()).text().to_string(),
            slug: "prueba".to_string(),
            dir: exported.clone(),
            stamp: "17:23".to_string(),
            files: recorded_files(&exported).expect("ficheros"),
            manifest: serde_json::Value::Null,
        };
        save(tmp.path(), &record).expect("guardar el registro");
        assert!(matching_record(tmp.path(), &BuildKey::of(&request())).is_some());

        fs::write(exported.join("terrain.kn5"), b"otra cosa").expect("kn5 cambiado");
        assert!(
            matching_record(tmp.path(), &BuildKey::of(&request())).is_none(),
            "un fichero con otro tamaño no vale para reutilizar"
        );
    }
}
