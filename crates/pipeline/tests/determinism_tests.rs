// SPDX-License-Identifier: AGPL-3.0-or-later

//! Dos tiradas iguales tienen que dejar exactamente los mismos ficheros.
//!
//! La escena sintética de `demo` no toca la red y siempre es la misma, así que cualquier
//! diferencia entre dos exportaciones seguidas sale del generador: un mapa recorrido en un orden
//! que cambia, una suma en coma flotante que depende de ese orden o un trabajo en paralelo cuyo
//! resultado se recoge según termina cada hilo.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use terracorsa_pipeline::{OsmSource, PipelineRunner, ResourceProfile, SimTarget};

fn out_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "terracorsa_determinism_{}_{}",
        name,
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

/// Every exported file and its bytes, keyed by its path inside the track folder.
fn exported_files(root: &Path) -> BTreeMap<String, Vec<u8>> {
    fn walk(dir: &Path, root: &Path, out: &mut BTreeMap<String, Vec<u8>>) {
        let Ok(entries) = fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(&path, root, out);
            } else if path.is_file() {
                let key = path
                    .strip_prefix(root)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                if let Ok(bytes) = fs::read(&path) {
                    out.insert(key, bytes);
                }
            }
        }
    }
    let mut files = BTreeMap::new();
    walk(root, root, &mut files);
    files
}

#[test]
fn two_synthetic_builds_export_the_same_bytes() {
    let first_out = out_dir("a");
    let second_out = out_dir("b");
    let build = |out: &Path| {
        let req = PipelineRunner::demo_request(
            out.to_path_buf(),
            "rally",
            ResourceProfile::Medium,
            false,
            false,
            SimTarget::AssettoCorsa,
        );
        PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("escena sintética")
    };
    let first = build(&first_out);
    let second = build(&second_out);

    assert_eq!(
        (first.preview.tree_count, first.preview.ai_spline.len()),
        (second.preview.tree_count, second.preview.ai_spline.len()),
        "dos tiradas iguales dieron distinto número de árboles o de puntos de la línea"
    );
    let a = exported_files(&first_out);
    let b = exported_files(&second_out);
    assert_eq!(
        a.keys().collect::<Vec<_>>(),
        b.keys().collect::<Vec<_>>(),
        "las dos tiradas no dejaron los mismos ficheros"
    );
    for (name, bytes) in &a {
        if !name.ends_with(".kn5") {
            continue;
        }
        assert!(
            b.get(name) == Some(bytes),
            "{name} cambió entre dos tiradas iguales"
        );
    }

    let _ = fs::remove_dir_all(&first_out);
    let _ = fs::remove_dir_all(&second_out);
}

/// FNV-1a of `bytes`, continued from `hash`.
fn fnv1a(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x100_0000_01b3);
    }
    hash
}

/// One digest of every exported file: its path inside the track folder, its length and its bytes,
/// in path order (`BTreeMap` iterates sorted), so a build that writes different bytes cannot give
/// the same digest.
fn exported_digest(files: &BTreeMap<String, Vec<u8>>) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for (name, bytes) in files {
        hash = fnv1a(hash, name.as_bytes());
        hash = fnv1a(hash, &[0]);
        hash = fnv1a(hash, &(bytes.len() as u64).to_le_bytes());
        hash = fnv1a(hash, bytes);
    }
    format!("{hash:016x}")
}

/// Every `.rs` file under `dir`, recursively.
fn rust_sources(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            rust_sources(&path, out);
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
}

/// No code of the generator squares a number with `powi`.
///
/// An optimised build folds `x.powi(2)` into `x * x`; an unoptimised one on Windows calls the C
/// runtime's `pow`, which is a unit in the last place off for a few inputs in ten thousand. That
/// was enough for a distance near a threshold to fall on the other side of it, and a debug build
/// of the synthetic scene exported different `roads.kn5` and `terrain.kn5` than a release build of
/// the same code. `Squared::squared` (in `core-geo`, `road-solver` and `ac-formats`) is the
/// multiplication the release build already did, the same bits in every build.
#[test]
fn no_source_squares_through_the_runtime_pow() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let mut files = Vec::new();
    for krate in fs::read_dir(&crates).expect("carpeta de crates").flatten() {
        rust_sources(&krate.path().join("src"), &mut files);
    }
    assert!(files.len() > 20, "no se encontró el código de los crates en {crates:?}");
    let mut found = Vec::new();
    for file in files {
        let text = fs::read_to_string(&file).unwrap_or_default();
        for (n, line) in text.lines().enumerate() {
            let code = line.trim_start();
            if !code.starts_with("//") && code.contains(".powi(") {
                found.push(format!("{}:{}", file.display(), n + 1));
            }
        }
    }
    assert!(
        found.is_empty(),
        "`powi` da bits distintos en debug y en release; usa `squared()` o un producto: {found:?}"
    );
}

/// Everything the synthetic build of `ResourceProfile::Medium` writes, as one digest.
///
/// The scene is the same on every run and on every machine, and the export is the same bytes for
/// the same numbers: this is what pins it. A change of the generator that moves a coordinate, a
/// normal, a UV, a marking or a name shows up here, and so does a speed change that was meant to
/// leave the output alone but did not. Re-run the test and read the digest it prints to accept a
/// new one, deliberately.
///
/// The last change of it is the strip a junction fills between two ways: the paving of a vertex
/// that lies outside every way's own paved band no longer takes the blend of the two profiles — a
/// bank climbing the whole difference between two levels of road in a couple of metres — but the
/// cut plane of the ways that frame it, the same ceiling the ground beside them stands under. A
/// vertex a little outside a band still counts as its edge (half a metre of slack: the feet
/// measure to the polyline, which falls short of the drawn band on a curve), and inside a band the
/// ceiling is the surface of the way itself, crown and all, so no pavement is pulled down to the
/// lower edge of a way that meets it. Only the wedge between two ways at different heights moves.
///
/// The change pinned here is where the ground is measured from: the hold of the first metre of the
/// bank beside a street is taken from the border the plan draws around its paving and not from the
/// band of the way, which at a junction is a metre narrower than the fill the plan paves there. Only
/// the ground within a couple of metres of a junction that paves past its ways moves; a straight
/// road, where the two edges agree, keeps every vertex it had. A foot whose own band edge is behind
/// the paving of a junction has no say there: the ground leaves the surface that paving is drawn
/// with, which is what the two meet flush.
///
/// The last change of it is the paving of that same fill: a vertex the plan paves outside every
/// band is a strip between two levels of road, and where the two are near enough in height for the
/// width the fill has it is a ramp between them now — its height kept within the ramp of every edge
/// it is welded to — instead of the cut plane of the lower way, which left it flat at that edge and
/// climbed the whole difference in the last half of the strip. Only the strip moves, and only where
/// the plan fills between two ways; a junction of coplanar ways keeps its vertices.
///
/// The change pinned here is the pit lane: the export writes `ai/pit_lane.ai` from the boxes it
/// also writes as `AC_PIT_*`, to the racing line a little ahead of them, so the synthetic stage
/// leaves one more file than before. The city of the card does not move it: the synthetic data
/// carries no `place` node, which is exactly the case where nothing names the card and the field
/// stays empty.
///
/// The change pinned here is the country of the card: it is no longer a fixed one. The value the
/// export used to write for every stage on Earth — the country of the machine that wrote it — is
/// gone, and a scene whose data names no country writes an empty field and one tag less. The
/// synthetic scene is one of those: no boundary answer and no installed region around it, so the
/// card now says nothing instead of the wrong thing.
///
/// The change pinned here is where the shape of the verge comes from: the position, not the class
/// of the triangle the plan happens to paint there. A vertex inside the band of a way — past its
/// paving and within the width of its ditch, its level verge and its talud — takes the
/// cross-section whether its triangle is a verge, a footpath crossing it or the sliver an overlay
/// left between two bands, and a footpath or a bridge never draws a band of its own. Read as open
/// ground, a trail over the fill of a road fell to the raw hillside a metre under the asphalt: the
/// hole beside the paving that `audit --ground` counts. Only ground within a couple of metres of a
/// way moves, and only where something other than the verge was painted over its band.
///
/// The change pinned here is not of the generator but of the processor it answers for. On Windows
/// `sin`, `cos`, `tan`, `exp` and `acos` are the C runtime's, which picks one of two
/// implementations by whether the processor has FMA3, and the two disagree in the last bit for
/// about one input in a hundred: the digest before this one was that of a processor with FMA3, and
/// one without it wrote other bytes from the same binary. Every build now asks the runtime for the
/// implementation all x86-64 processors run (`float_math::pin_runtime_math`), so this digest is
/// the one every processor writes; on the machine that pinned the old one, a few coordinates moved
/// by a unit in the last place and the files that hold them changed.
///
/// The change pinned here is where the border the plan draws belongs: it is measured for the point
/// and not for the way, so a way thirty metres off found the paving the point stands by nearer than
/// its own band edge and took it for its own — its fill face and its cut plane applied behind the
/// kerb of the street the point is actually beside, a wall of ground eleven metres over a pavement
/// on every stage with pavements. Past the reach the plan paves beyond a band (a façade, the fillet
/// of a junction) that border is another way's, and the band is what the ground beside this one
/// reads; and the ground may not stand over the cut plane of any of the ways near it, so the plane
/// of a foot whose own edge is behind the paving no longer gives way to the one of a way that is at
/// its own edge. Only ground where the ways near a point disagree moves.
///
/// The change pinned here is the pair of the two above, on the base that carries the processor
/// pin, and the side of a street without a pavement of its own: the plan runs the paving of a
/// street with a pavement out to the façades on both sides, and behind that paving the ground of a
/// fill is now held off it as behind a pavement instead of falling to the raw ground. Only that
/// side moves, and only where no other street is near enough for the paving to be their junction's.
///
/// The change pinned here is the barrier of an unpaved track: where the ground falls more than three
/// metres beside a `highway=track`, in the same band the bionda probes, the corridor now lays the
/// stone parapet of its edge (`parapet_l_*`, `parapet_r_*` and their `1WALL_` blocks) instead of
/// leaving the drop with nothing. The synthetic stage has tracks of that kind, so `roads.kn5` gains
/// those meshes and no vertex of the paved roads moves. Pinned together with the ground held behind
/// the façade paving above.
///
/// The change pinned here is the speed and the radius of the AI line at its tightest corners, and
/// only those: no point of the line moves, so `ai/fast_lane.ai` keeps every coordinate and every
/// metre of `dist` and changes its `speed` and `radius` extras. A corner's speed now bottoms out at
/// six metres per second instead of eight, the crawl a hand-made stage leaves at a hairpin (its own
/// files never go under twenty-one kilometres an hour), and a point the line turns back on is
/// written with the radius of the turn — metres run per radian of it — instead of the ten-kilometre
/// «straight» a circle through three collinear points used to give.
///
/// The change pinned here is the built-up area of a map that draws no `landuse`: the houses of a
/// scene are read back into the area they describe (`core-geo`'s `built_up`), so a street runs down
/// a village with its kerb, its pavement and its street section even where no polygon was mapped.
/// The town of the offline scene is drawn that way — a plaza, its streets and its houses, and no
/// land use at all — so the half kilometre of the stage that crosses it is a travesía now: the
/// kerb and the pavement of a street, the street section under the asphalt, twenty-two fewer edge
/// posts and the barrier of that stretch gone. Every metre outside the town keeps its bytes.
/// Pinned together with the AI line's corner speeds above.
///
/// The change pinned here is the profile of a stage read from a coarse relief. The sampler now says
/// how wide its cell is, and a road on a grid of tens of metres averages the ground over one of
/// those cells before the profile is solved, because a grade every thirty metres is the saw of the
/// grid and not the hill; the synthetic stage's grid is forty-seven metres wide, so its heights move.
/// Pinned with the fence of the vertical curves, which no longer drags back into the drawn profile
/// the step it has just taken out of the solved one: it compares against a grade-limited copy of the
/// heights instead of the raw ones. Pinned together with the two changes above.
///
/// The change pinned here is the ground beside the paving the plan draws past the band of a road
/// in the open: out past the blend of the profiles of the ways near it there was no edge to take
/// the cut plane from, and the ground there was the raw hillside, standing its metres over the
/// stones a metre behind the border of the paving. It is held from the edge of its own way now, so
/// only ground a couple of metres outside the border of a paved strip moves, and it only goes down.
/// Pinned together with the changes above.
///
/// The change pinned here is the edge post of a stretch whose barrier is a chain of stubs. The
/// white post is bolted to the beam where a barrier runs, so a run of beam takes the posts of its
/// length out; a run shorter than twenty-five metres is not a barrier a driver reads as the edge of
/// the road, and taking the post out for it left the synthetic stage balized with neither a beam
/// nor a post. Those stretches carry their posts again: `buildings.kn5` holds three more of them
/// and no other file moves. Pinned together with the changes above.
///
/// The change pinned here is the fill of a road in the open: the ground beside the paving of any
/// way is held up to the face of its embankment, and no longer only behind a pavement. Where the
/// plan draws no verge beside a road — the last metres before an abutment, the strip a dropped
/// sliver leaves — the ground was the raw hillside from the first metre, a wall of earth at the
/// edge of the asphalt the wheels drop off. The ground of the band beside every road on a fill
/// comes up to the face, so `terrain.kn5` holds more vertices and no other file moves. Pinned
/// together with the changes above.
///
/// The change pinned here is the line the AI follows: the side distances of `ai/fast_lane.ai` are
/// measured on the carriageway the meshes draw around the line instead of the width the solver
/// planned, so a junction mouth or a lay-by opens them out to the tarmac that is there, and the line
/// nodes where it doubles back on itself are dropped before it is written. Only the AI files move.
/// Pinned together with the changes above.
///
/// The two changes above were made apart and land together here: the fill beside the road moves
/// `terrain.kn5` and the line the AI follows moves the AI files, so their combined build has a
/// digest of its own. Pinned together with the changes above.
///
/// The change pinned here is the abutment of a bridge. The paving of a way that closes on a deck
/// used to run a few metres past the line where the deck begins — the round cap of the band — and
/// the ground beside it falls away there, so the last metres of the road were asphalt over the
/// valley with nothing under them. The paving stops square on the abutment line now, and the face
/// that closes the end of the deck runs from the road down to the ground under the bridge, built
/// from the deck's own end edge. The synthetic stage has a deck that ends that way, so `roads.kn5`
/// gains the faces of the abutment and loses the sliver of asphalt over the drop. Pinned together
/// with the changes above.
///
/// The change pinned here is the asphalt of the route: it is drawn on the smoothed profile its AI
/// line follows instead of on the saw the ground solver left in it, and the node where two ways of
/// the route meet takes one height for both. The road under the line is the line, which moves the
/// road meshes of the synthetic stage and the ground that is held to their edge.
///
/// The two changes above were made apart and land together here (the abutment of a bridge and the
/// asphalt of the route drawn on its AI profile). Pinned together with the changes above.
///
/// The change pinned here is the abutment cut at the far end of a deck: it was laid on the outside
/// of the deck there — the direction the band of the way takes at its end already points into it —
/// so it took the first metres of the asphalt of the approach, as deep as half the band plus half a
/// metre, and left a trench of verge between the deck and the road the AI line drives over. Both
/// ends cut into the deck now. The synthetic stage has a deck, so `roads.kn5` has those metres of
/// asphalt back and `terrain.kn5` follows with the ground that is held to the edge of the paving,
/// and the few vertices of a post beside that edge in `buildings.kn5` move with it.
///
/// The change pinned here is the ground between two carriageways at different levels: beside the
/// lower one it is held to that road's own edge instead of to the blend of both profiles, which
/// lifted it metres over the shoulder. The timing gates are laid across the line the AI drives, at
/// their own distance along it. `terrain.kn5` and the dummies of the gates move.
///
/// Several changes land together here. The classic ribbon is kept only where the plan paves
/// nothing (a bore, a way below layer 0). The lanes of the route take the route's own surface, two
/// levels that pass close keep theirs, and the face between them drops from the berm of the upper
/// one. The classic retaining walls go where the core has cut the hill behind them away. The stage
/// starts on the first good stretch of its route, and the cars and the pits with it. Roads, ground,
/// walls and the dummies of the start all move.
///
/// The change pinned here is the roof of a house and the post of the edge. A roof without a
/// `roof:shape` tag is now the roof the place builds: a flat deck closed by its parapet where the
/// land builds azoteas, a steeper pitch covered in slate where it rains, and a block of four floors
/// or a wide footprint roofed flat wherever it stands. The wall of the house comes from the palette
/// of the place too. An edge post leaves the streets a pavement or a façade makes, and the stretches
/// that are a street are the ones the audit reads back out of the meshes, so the two cannot
/// disagree. `buildings.kn5` moves with the roofs and the posts, and no other file does.
///
/// The change pinned here is the node of the route: it takes its height from the smoothed profile
/// the AI line follows, read at the station of the node, instead of continuing the grade of each
/// arm over the cut of the corner. The synthetic stage has nodes, so the asphalt of its route moves
/// with the ground that is held to its edge.
///
/// And the ground beside the low street of a hillside: it is held by that street's own cut plane
/// over the first metres of its edge, where before the fill of the road above came down onto its
/// pavement. `terrain.kn5` moves beside every kerb with a road above it.
///
/// And the bank of the route: it is read once along the line of the stage and every way that
/// shares one of its nodes takes it there, so two sections no longer meet a node with banks of
/// their own and tilt the surface between their rows. The asphalt of the synthetic route moves.
///
/// And a way that runs a couple of metres over the route: its plane leaves the lane of the stage
/// and the difference is taken in the verge, so the ground beside that lane moves with it.
///
/// The change pinned here is the cost of a frame in a forest. A tree is no longer written as a 3D
/// crown out to 260 m with a star of crossed cards behind it. Every tier of a group of trees is
/// written from one cell of 60 m and carries the same bounding sphere, so one distance drives all
/// of them (`bounding_sphere` of `Kn5Mesh`) and no distance falls between two tiers: the crown holds
/// a tree in 3D until the eye is 120 m from it, three crossed cards take over with an overlap of
/// 20 m and hand over to one out to 900 m. A card wears only the painted parts of its atlas cell —
/// the crown and the trunk of the silhouette, measured by `tree_silhouette_parts` — and the cards of
/// the near tier carry a fan of low boughs out to the edge of the crown, so the ground the crown
/// stood on stays under a drawn tier once the crown hands over. The trunk the car hits is a physics
/// body that is no longer drawn. `terrain.kn5` and `terrain_mid.kn5` carry the new nodes; the road,
/// the houses and the AI line keep every byte.
///
/// The change pinned here is what is always drawn. A skin of rock, a guardrail and a prop are cut
/// into cells of their own once they stand for more than a few tens of metres of map —120 m, or
/// 400 m for a prop— and every cell carries a bounding sphere and the distance its size on screen
/// gives it (`screen_lod_out_m`), so a rock leaves at the distance its own bulk stops covering two
/// pixels and a big one stays. The triangles of zero area a skin carries where a cut meets itself
/// are no longer written. And each vertex is written once: a tile laid out quad by quad repeats it,
/// and the writer points the triangles at the first copy (`shared_vertices`), the preview buffers
/// read from the same place. `terrain.kn5`, `terrain_mid.kn5`, `roads.kn5` and `buildings.kn5`
/// lose vertices and nodes, and the picture keeps its triangles.
///
/// The change pinned here is the roadside: closures and props that never reach the lane of the
/// route, plot walls at one height over their own ground, one paint and one width per road, and
/// the ground beside it with materials of its own instead of the bare aerial photo.
///
/// The change pinned here is the shape of a pine. The trunk of a conifer is thinner (0.022 of its
/// height instead of 0.030), flares over the first metre and a half and tapers to a fifth of its
/// radius at the foot of the crown, drawn in `LOD0` with eight sides and five rings and a bark
/// that repeats about once a metre; the physics body of the trunk follows the same radius. Every
/// tier of a conifer wears a whole painted pine on three upright cards cut to its outline, and
/// the near crown adds boughs in whorls; the tree atlas keeps the coverage of its cells in every
/// mip. `terrain.kn5` carries the new crowns, cards and atlas.
///
/// The change pinned here is what the eye gets apart from what the wheels get. The ground and the
/// plot walls are written twice: whole and never drawn for the physics, and lighter for the
/// picture, each mesh on its own and with nothing moved near a drivable way. The paint and wear of
/// the asphalt are cut in cells with the distance they are seen from. Every node now has a name of
/// its own, whatever the profile: the tree batches of a cell count on from near to far, and the
/// plates and bales of a stage take the tag of their cell.
///
/// Since then: the faces of rock are projected from one side (rock banks with the stone of the
/// cuttings), and the grass of a bench takes a patch of its picture instead of a line of it. The
/// chimneys start at the eave, inside the roof, and nothing is put on the empty corner of an L.
///
/// And no balcony hangs where the ground outside comes up to the first floor, and no arrow board
/// stands down a drop of the drawn ground (which is now indexed around every place a board may go).
///
/// And the car parks and squares are paved by the core, at the height of their street, with the
/// narrow level strips beside them; the paving of a one-lane street has no kerb; and the sheets
/// laid over the ground have a face under their edges.
///
/// And the rock of the cuttings is lit like its banks, in their colour, with no scraps left over.
/// And the edge lines are drawn taut past the dents of the outline, and the walls between levels
/// come down at their ends.
/// And the roofs follow the plan of their house, the rock ends in a broken line and small gaps
/// are asphalt.
/// And the islands and the asphalt under their ends follow the road between their corners.
/// And the card of the track links to the page of the project, now at terracorsa.org.
/// And the scene is built with an empty cache, without the photo textures a machine may hold.
const SYNTHETIC_BUILD_DIGEST: &str = "2c52df24ed92faf1";
#[test]
fn the_synthetic_build_writes_the_pinned_bytes() {
    let out = out_dir("pinned");
    // A cache of its own, empty: with the photo textures of the machine the scene is another one.
    let cache = out_dir("pinned-cache");
    let mut req = PipelineRunner::demo_request(
        out.clone(),
        "rally",
        ResourceProfile::Medium,
        false,
        false,
        SimTarget::AssettoCorsa,
    );
    req.cache_dir = Some(cache.clone());
    PipelineRunner::build_with_source(&req, OsmSource::Demo).expect("escena sintética");
    let files = exported_files(&out);
    let digest = exported_digest(&files);
    let _ = fs::remove_dir_all(&out);
    let _ = fs::remove_dir_all(&cache);
    // One line per file, to tell which ones changed when two machines disagree.
    for (name, bytes) in &files {
        println!("{:016x} {:>10} {name}", fnv1a(0xcbf2_9ce4_8422_2325, bytes), bytes.len());
    }
    assert_eq!(
        digest, SYNTHETIC_BUILD_DIGEST,
        "la escena sintética ya no escribe los mismos bytes: {digest}"
    );
}
