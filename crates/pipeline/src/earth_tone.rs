// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The colour of the unpaved tracks: the earth of the place, read off the aerial photo.
//!
//! Gravel and dirt ways are two surfaces for the tyre but one ground for the eye: a track that
//! forks, or whose map tag changes along it, keeps the colour of the soil beside it instead of
//! going from brown to nearly white stone.

use terracorsa_ac_formats::{
    decode_image_rgba8, generate_procedural_png, PhotoTextureInput, ProceduralTextureKind,
};
use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_road_solver::surface::plan::PlanWay;
use terracorsa_road_solver::MeshMaterial;

use crate::marking_detect::PhotoSampler;

/// Metres past the edge of a way the photo is read at.
const BESIDE_M: [f64; 3] = [1.0, 2.5, 4.0];
/// Metres between two readings along a way.
const EVERY_M: f64 = 12.0;
/// Fewest readings worth trusting.
const FEWEST: usize = 24;
/// Range of brightness a track is painted with: darker than this it is shade or wet ground,
/// lighter it glares under the sun of the game.
const LUMA_RANGE: (f64, f64) = (72.0, 112.0);
/// Earth used where the photo says nothing: a middle brown.
const DEFAULT_EARTH: [u8; 3] = [118, 98, 74];
/// Side of the painted sheet (px) when there is no photograph of the surface.
const SHEET_PX: u32 = 1024;

fn luma(rgb: [f64; 3]) -> f64 {
    0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
}

/// Bare ground: not green, not in shade, not a white roof or a painted line.
fn is_earth(rgb: [u8; 3]) -> bool {
    let c = rgb.map(f64::from);
    let l = luma(c);
    (55.0..=200.0).contains(&l) && c[0] >= c[1] && c[1] >= c[2] * 0.95
}

/// The median colour of the bare ground beside `ways`, brought to a paintable brightness and a
/// hue of earth.
pub fn earth_colour(
    ways: &[PlanWay],
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
) -> [u8; 3] {
    let unpaved = |w: &&PlanWay| matches!(w.material, MeshMaterial::Gravel | MeshMaterial::Dirt);
    let mut seen: [Vec<u8>; 3] = Default::default();
    for way in ways.iter().filter(unpaved) {
        let mut along = 0.0;
        for pair in way.points.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len = (dx * dx + dz * dz).sqrt();
            if len < 1e-6 {
                continue;
            }
            while along < len {
                let t = along / len;
                for side in [-1.0, 1.0] {
                    for beside in BESIDE_M {
                        let off = side * (way.carriageway_m * 0.5 + beside);
                        let (x, z) = (a[0] + dx * t - dz / len * off, a[1] + dz * t + dx / len * off);
                        let (lat, lon) = proj.unproject(x, z);
                        if let Some(rgb) = sampler.sample_lat_lon(lat, lon).filter(|c| is_earth(*c)) {
                            for k in 0..3 {
                                seen[k].push(rgb[k]);
                            }
                        }
                    }
                }
                along += EVERY_M;
            }
            along -= len;
        }
    }
    if seen[0].len() < FEWEST {
        return DEFAULT_EARTH;
    }
    paintable(seen.map(|mut v| {
        v.sort_unstable();
        f64::from(v[v.len() / 2])
    }))
}

/// `rgb` within [`LUMA_RANGE`] and never greyer than an earth.
fn paintable(rgb: [f64; 3]) -> [u8; 3] {
    let l = luma(rgb).max(1.0);
    let k = l.clamp(LUMA_RANGE.0, LUMA_RANGE.1) / l;
    let [r, g, b] = rgb.map(|c| c * k);
    let mid = luma([r, g, b]);
    let warm = [r.max(mid * 1.08), g.clamp(mid * 0.92, mid * 1.02), b.min(mid * 0.82)];
    warm.map(|c| c.clamp(0.0, 255.0).round() as u8)
}

/// Repaints `rgb` so that its mean is `target`, keeping the relief of its grain.
fn recolour(rgb: &mut [u8], target: [u8; 3]) {
    let mut sum = [0u64; 3];
    for px in rgb.chunks_exact(3) {
        for k in 0..3 {
            sum[k] += u64::from(px[k]);
        }
    }
    let n = (rgb.len() / 3).max(1) as f64;
    let mean = luma(sum.map(|s| s as f64 / n)).max(1.0);
    for px in rgb.chunks_exact_mut(3) {
        let shade = luma([f64::from(px[0]), f64::from(px[1]), f64::from(px[2])]) / mean;
        for k in 0..3 {
            px[k] = (f64::from(target[k]) * shade).clamp(0.0, 255.0).round() as u8;
        }
    }
}

/// Gives the gravel and dirt textures of the track the colour `earth`: the photograph of the
/// surface where there is one, the painted sheet otherwise.
pub fn tint_unpaved(photos: &mut Vec<PhotoTextureInput>, earth: [u8; 3]) {
    for (name, kind) in [
        ("gravel.png", ProceduralTextureKind::Gravel),
        ("dirt.png", ProceduralTextureKind::Dirt),
    ] {
        let at = photos.iter().position(|p| p.texture_name == name);
        let source = match at {
            Some(i) => Some(photos[i].color.clone()),
            None => generate_procedural_png(kind, SHEET_PX).ok(),
        };
        let Some((width, height, rgba)) = source.and_then(|s| decode_image_rgba8(&s).ok()) else {
            continue;
        };
        let mut rgb: Vec<u8> = rgba.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
        recolour(&mut rgb, earth);
        let Ok(color) = terracorsa_core_geo::providers::ortho::encode_png_rgb(&rgb, width, height)
        else {
            continue;
        };
        match at {
            Some(i) => photos[i].color = color,
            None => photos.push(PhotoTextureInput {
                texture_name: name.to_string(),
                color,
                normal: None,
                detail: None,
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pale_grey_photo_is_painted_as_a_mid_brown_earth() {
        let [r, g, b] = paintable([190.0, 188.0, 184.0]);
        assert!(r > g && g > b, "not an earth: {r} {g} {b}");
        assert!(luma([f64::from(r), f64::from(g), f64::from(b)]) <= LUMA_RANGE.1 + 4.0);
        assert!(!is_earth([90, 130, 60]), "grass is not earth");
    }

    #[test]
    fn a_recoloured_sheet_takes_the_mean_colour_and_keeps_its_grain() {
        let mut rgb = vec![200, 200, 200, 100, 100, 100];
        recolour(&mut rgb, [120, 90, 60]);
        assert_eq!(&rgb, &[160, 120, 80, 80, 60, 40]);
    }
}
