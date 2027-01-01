// SPDX-License-Identifier: AGPL-3.0-or-later

//! Cuánto mide un téxel de la foto del terreno allí donde mira el conductor.
//!
//! La nitidez del suelo no la fija solo el lado de la textura: la fija el par (lado de textura,
//! tamaño del trozo de terreno que cubre). Este módulo lo mide sobre la escena de verdad —los
//! triángulos de terreno que ya llevan su UV y el plan de fotos que los va a vestir— y devuelve
//! los metros por téxel por bandas de distancia a la ruta, que es lo que se compara entre builds.
//!
//! Con `TC_MEDIR_NITIDEZ=1` el test de medida imprime además el reparto por bandas.

use terracorsa_road_solver::{GeneratedScene, Point2};

use super::{point_box_distance, TerrainTilePlan};

/// Metros por téxel de los triángulos de terreno de una escena, agrupados por distancia a la ruta.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TexelDensity {
    /// Metros por téxel de los triángulos que caen dentro de la banda nítida.
    pub near_m_per_texel: f64,
    /// Metros por téxel de los triángulos de la banda media.
    pub mid_m_per_texel: f64,
    /// Metros por téxel de los triángulos de la banda lejana.
    pub far_m_per_texel: f64,
    /// Triángulos medidos en cada banda.
    pub near_triangles: usize,
    pub mid_triangles: usize,
    pub far_triangles: usize,
    /// Área de terreno de cada banda, en metros cuadrados.
    pub near_area_m2: f64,
    /// Bytes de DDS que piden las fotos de estas losetas, cadena de mips incluida.
    pub dds_bytes: u64,
    /// Kilómetros de ruta con los que se reparte [`Self::dds_bytes`].
    pub route_km: f64,
}

impl TexelDensity {
    /// Megabytes de DDS por kilómetro de ruta.
    pub fn megabytes_per_km(&self) -> f64 {
        if self.route_km <= 0.0 {
            return 0.0;
        }
        self.dds_bytes as f64 / (1024.0 * 1024.0) / self.route_km
    }
}

/// Mide los metros por téxel de los triángulos de terreno de `scene` a partir de sus UV y del
/// plan de fotos que los cubre.
///
/// Cada triángulo lleva su UV de 0 a 1 dentro de la loseta, así que la relación entre su área en
/// el suelo y su área en el mapa de textura es exactamente la de metros por téxel de esa loseta.
/// Se agrupa por la banda del plan al que pertenece el triángulo, y solo cuentan los triángulos
/// cuya loseta existe en el plan (los que no tienen foto no se miden).
pub fn measure_texel_density(
    scene: &GeneratedScene,
    plans: &[TerrainTilePlan],
    route_points: &[Point2],
) -> TexelDensity {
    let mut near_area = 0.0;
    let mut near_px = 0.0;
    let mut mid_area = 0.0;
    let mut mid_px = 0.0;
    let mut far_area = 0.0;
    let mut far_px = 0.0;
    let mut near_triangles = 0;
    let mut mid_triangles = 0;
    let mut far_triangles = 0;

    for chunk in &scene.chunks {
        for mesh in &chunk.meshes {
            if !mesh.name.starts_with("1GRASS_tile_") || mesh.indices.len() < 3 {
                continue;
            }
            let Some((cell_x, cell_z, sub)) = super::terrain_tile_from_mesh_name(&mesh.name) else {
                continue;
            };
            let Some(plan) = plans
                .iter()
                .find(|plan| plan.slot.key(plan.cell_x, plan.cell_z) == (cell_x, cell_z, sub))
            else {
                continue;
            };
            let pixels = f64::from(plan.texture_side);
            for triangle in mesh.indices.as_chunks::<3>().0 {
                let [a, b, c] = [0_usize, 1, 2].map(|i| mesh.vertices[triangle[i] as usize]);
                let area_m2 = triangle_area_xz(a.pos, b.pos, c.pos);
                if area_m2 <= 0.0 {
                    continue;
                }
                let area_uv =
                    triangle_area_uv(a.uv, b.uv, c.uv).max(f64::from(f32::EPSILON));
                let centre_x = (f64::from(a.pos[0]) + f64::from(b.pos[0]) + f64::from(c.pos[0]))
                    / 3.0;
                let centre_z = (f64::from(a.pos[2]) + f64::from(b.pos[2]) + f64::from(c.pos[2]))
                    / 3.0;
                let distance = route_points
                    .iter()
                    .map(|point| point_box_distance(*point, centre_x, centre_z, centre_x, centre_z))
                    .fold(f64::INFINITY, f64::min);
                // Téxeles que ocupa el triángulo: su área en el mapa de textura por los píxeles
                // del lado del cuadrado.
                let texels = area_uv * pixels * pixels;
                let per_band = terracorsa_core_geo::TerrainPhotoBand::of_distance(distance);
                match per_band {
                    terracorsa_core_geo::TerrainPhotoBand::Near => {
                        near_area += area_m2;
                        near_px += texels;
                        near_triangles += 1;
                    }
                    terracorsa_core_geo::TerrainPhotoBand::Mid => {
                        mid_area += area_m2;
                        mid_px += texels;
                        mid_triangles += 1;
                    }
                    terracorsa_core_geo::TerrainPhotoBand::Far => {
                        far_area += area_m2;
                        far_px += texels;
                        far_triangles += 1;
                    }
                }
            }
        }
    }

    let route_km = route_length_m(route_points) / 1000.0;
    TexelDensity {
        // Metros por téxel de una superficie es la raíz de su área entre sus téxeles.
        near_m_per_texel: sqrt_ratio(near_area, near_px),
        mid_m_per_texel: sqrt_ratio(mid_area, mid_px),
        far_m_per_texel: sqrt_ratio(far_area, far_px),
        near_triangles,
        mid_triangles,
        far_triangles,
        near_area_m2: near_area,
        dds_bytes: plans.iter().map(TerrainTilePlan::dds_bytes).sum(),
        route_km,
    }
}

fn sqrt_ratio(area: f64, texels: f64) -> f64 {
    if area <= 0.0 || texels <= 0.0 {
        return 0.0;
    }
    (area / texels).sqrt()
}

fn triangle_area_xz(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f64 {
    let (ax, az) = (f64::from(a[0]), f64::from(a[2]));
    let (bx, bz) = (f64::from(b[0]), f64::from(b[2]));
    let (cx, cz) = (f64::from(c[0]), f64::from(c[2]));
    0.5 * ((bx - ax) * (cz - az) - (cx - ax) * (bz - az)).abs()
}

fn triangle_area_uv(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f64 {
    let (ax, ay) = (f64::from(a[0]), f64::from(a[1]));
    let (bx, by) = (f64::from(b[0]), f64::from(b[1]));
    let (cx, cy) = (f64::from(c[0]), f64::from(c[1]));
    0.5 * ((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)).abs()
}

/// Longitud de la ruta que dan sus puntos, en metros.
pub(crate) fn route_length_m(route_points: &[Point2]) -> f64 {
    route_points
        .windows(2)
        .map(|pair| pair[0].dist(pair[1]))
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::{
        enforce_terrain_photo_budget, plan_box_terrain_tiles, plan_terrain_tiles,
        TERRAIN_PHOTO_BUDGET_BYTES_PER_KM,
    };
    use terracorsa_core_geo::{LocalProjection, ORTHO_TILE_NEAR_METERS_PER_PIXEL};
    use terracorsa_road_solver::{
        terrain_uv, GeneratedChunk, MeshData, MeshMaterial, SurfaceKind, Vertex,
    };

    /// Una loseta de terreno de `tile_m` metros con una rejilla de `steps × steps` triángulos,
    /// UV de 0 a 1 dentro de su caja, como la que emite el generador de mallas.
    fn tile_mesh(name: &str, rect: [f64; 4], steps: usize) -> MeshData {
        let mut mesh = MeshData {
            name: name.to_string(),
            material: "grass".to_string(),
            surface_kind: SurfaceKind::Grass,
            mesh_material: MeshMaterial::Grass,
            is_physics: true,
            vertices: Vec::new(),
            indices: Vec::new(),
        };
        let [x0, z0, x1, z1] = rect;
        let dx = (x1 - x0) / steps as f64;
        let dz = (z1 - z0) / steps as f64;
        for row in 0..=steps {
            for col in 0..=steps {
                let x = x0 + col as f64 * dx;
                let z = z0 + row as f64 * dz;
                mesh.vertices.push(Vertex {
                    pos: [x as f32, 0.0, z as f32],
                    normal: [0.0, 1.0, 0.0],
                    uv: terrain_uv(rect, x, z),
                });
            }
        }
        let stride = (steps + 1) as u32;
        for row in 0..steps as u32 {
            for col in 0..steps as u32 {
                let a = row * stride + col;
                mesh.indices.extend([a, a + 1, a + stride, a + 1, a + stride + 1, a + stride]);
            }
        }
        mesh
    }

    /// Escena sintética: un corredor de celdas de `cell_m` metros alrededor de una ruta recta,
    /// con cada celda partida igual que la parte el generador de mallas.
    fn corridor_scene(cell_m: f64, cells: i32, split: bool) -> (GeneratedScene, Vec<Point2>) {
        let mut chunks = Vec::new();
        for cell_x in 0..cells {
            for cell_z in -1..=1 {
                let x0 = f64::from(cell_x) * cell_m;
                let z0 = f64::from(cell_z) * cell_m;
                let mut meshes = Vec::new();
                if split {
                    let slot = cell_m / 2.0;
                    for sub_y in 0..2 {
                        for sub_x in 0..2 {
                            let rect = [
                                x0 + f64::from(sub_x) * slot,
                                z0 + f64::from(sub_y) * slot,
                                x0 + f64::from(sub_x + 1) * slot,
                                z0 + f64::from(sub_y + 1) * slot,
                            ];
                            meshes.push(tile_mesh(
                                &format!("1GRASS_tile_{cell_x}_{cell_z}_s{sub_x}_{sub_y}"),
                                rect,
                                4,
                            ));
                        }
                    }
                } else {
                    meshes.push(tile_mesh(
                        &format!("1GRASS_tile_{cell_x}_{cell_z}"),
                        [x0, z0, x0 + cell_m, z0 + cell_m],
                        8,
                    ));
                }
                chunks.push(GeneratedChunk {
                    cell_x,
                    cell_z,
                    origin: [x0 as f32, 0.0, z0 as f32],
                    meshes,
                });
            }
        }
        let route: Vec<Point2> = (0..=200)
            .map(|i| Point2::new(f64::from(i) * (cell_m * f64::from(cells) / 200.0), 0.0))
            .collect();
        (
            GeneratedScene {
                chunks,
                ai_fast_lane: Vec::new(),
                tv_cameras: Vec::new(),
                water: None,
            },
            route,
        )
    }

    #[test]
    fn the_sharp_band_of_the_corridor_reaches_the_resolution_of_the_flight() {
        let proj = LocalProjection::new(40.0, -2.0).expect("proyección");
        let (scene, route) = corridor_scene(600.0, 8, true);
        let plans = plan_terrain_tiles(&scene, 600.0, &proj, &route);
        assert!(!plans.is_empty(), "el corredor tiene que tener plan");

        let density = measure_texel_density(&scene, &plans, &route);
        assert!(
            density.near_triangles > 0 && density.mid_triangles > 0,
            "las dos bandas del corredor tienen que medirse: {density:?}"
        );
        assert!(
            density.near_m_per_texel <= ORTHO_TILE_NEAR_METERS_PER_PIXEL,
            "{:.3} m/téxel junto a la ruta no llega a los {ORTHO_TILE_NEAR_METERS_PER_PIXEL} \
             m/px del vuelo",
            density.near_m_per_texel
        );
        assert!(
            density.mid_m_per_texel <= 0.5,
            "{:.3} m/téxel en la banda media pasa de 0,5",
            density.mid_m_per_texel
        );
        assert!(
            density.far_m_per_texel <= 1.5 + 1e-9,
            "{:.3} m/téxel en la banda lejana pasa de 1,5",
            density.far_m_per_texel
        );
        assert!(
            density.megabytes_per_km() <= 35.0,
            "{:.1} MB/km de fotos del terreno pasa del presupuesto",
            density.megabytes_per_km()
        );
    }

    #[test]
    fn a_whole_cell_texture_is_twice_as_coarse_as_the_quarters_it_replaced() {
        // El mismo corredor con la celda entera (sin partir) mide el doble de metros por téxel en
        // la banda nítida: es la diferencia que paga la foto por cuartos.
        let proj = LocalProjection::new(40.0, -2.0).expect("proyección");
        let (split_scene, route) = corridor_scene(600.0, 8, true);
        let (whole_scene, _) = corridor_scene(600.0, 8, false);
        let split = measure_texel_density(
            &split_scene,
            &plan_terrain_tiles(&split_scene, 600.0, &proj, &route),
            &route,
        );
        let whole = measure_texel_density(
            &whole_scene,
            &plan_terrain_tiles(&whole_scene, 600.0, &proj, &route),
            &route,
        );
        assert!(
            split.near_m_per_texel * 1.8 < whole.near_m_per_texel,
            "por cuartos {:.3} m/téxel contra celda entera {:.3}",
            split.near_m_per_texel,
            whole.near_m_per_texel
        );
    }

    #[test]
    fn the_photo_budget_degrades_the_farthest_tiles_first() {
        // El presupuesto se reparte por kilómetro de ruta: con el pasillo lleno de losetas y muy
        // pocos kilómetros que lo paguen, el plan se recorta bajando primero las más lejanas.
        let bbox =
            terracorsa_core_geo::BoundingBox::new(40.000, -1.400, 40.060, -1.100).expect("caja");
        let route = [[40.030, -1.400], [40.030, -1.100]];
        let mut plans = plan_box_terrain_tiles(&bbox, 600.0, &route);
        let bytes_before: u64 = plans.iter().map(terracorsa_pipeline_plan_bytes).sum();
        let budget = enforce_terrain_photo_budget(&mut plans, 1_500.0);
        assert!(
            budget.degraded > 0,
            "un pasillo de varios kilómetros con 1,5 km de presupuesto tiene que recortar algo"
        );
        assert!(
            budget.bytes <= budget.budget_bytes,
            "el plan se queda en {} bytes con presupuesto de {}",
            budget.bytes,
            budget.budget_bytes
        );
        assert!(
            budget.bytes < bytes_before,
            "recortar tiene que ahorrar bytes: {} contra {}",
            budget.bytes,
            bytes_before
        );
        // Ninguna loseta más cercana que otra se quedó con menos detalle que la de más allá.
        let mut by_distance: Vec<(f64, terracorsa_core_geo::TerrainPhotoBand)> = plans
            .iter()
            .map(|plan| (plan.route_distance_m, plan.band))
            .collect();
        by_distance.sort_by(|a, b| a.0.total_cmp(&b.0));
        for pair in by_distance.windows(2) {
            assert!(
                pair[0].1 <= pair[1].1,
                "una loseta a {:.0} m va en {:?} y otra a {:.0} m en {:?}",
                pair[0].0,
                pair[0].1,
                pair[1].0,
                pair[1].1
            );
        }
    }

    #[test]
    fn an_open_area_loses_the_sharpest_band_everywhere_before_any_tile_goes_blurred() {
        let bbox =
            terracorsa_core_geo::BoundingBox::new(40.000, -1.400, 40.060, -1.300).expect("box");
        let route = [[40.030, -1.400], [40.030, -1.300]];
        let mut plans = plan_box_terrain_tiles(&bbox, 600.0, &route);
        let sharp = |plans: &[TerrainTilePlan], band| plans.iter().filter(|p| p.band == band).count();
        let far = terracorsa_core_geo::TerrainPhotoBand::Far;
        let (before, near) = (sharp(&plans, far), terracorsa_core_geo::TerrainPhotoBand::Near);
        assert!(sharp(&plans, near) > 4);
        let bytes: u64 = plans.iter().map(terracorsa_pipeline_plan_bytes).sum();
        let km = bytes as f64 * 0.7 / TERRAIN_PHOTO_BUDGET_BYTES_PER_KM as f64;
        let budget = crate::engine::fit_photo_budget(&mut plans, km * 1_000.0, true);
        assert!(budget.degraded > 0 && budget.bytes <= budget.budget_bytes);
        assert_eq!(sharp(&plans, far), before, "nothing went to the blurred band");
    }

    /// Bytes de DDS que pide un plan, para comparar antes y después de recortarlo.
    fn terracorsa_pipeline_plan_bytes(plan: &TerrainTilePlan) -> u64 {
        plan.dds_bytes()
    }

    #[test]
    fn the_budget_is_a_share_of_the_route_and_not_of_the_box() {
        assert_eq!(TERRAIN_PHOTO_BUDGET_BYTES_PER_KM, 35 * 1024 * 1024);
    }
}
