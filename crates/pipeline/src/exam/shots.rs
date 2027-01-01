// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! A picture from the driver's seat of each of the worst faults, with the place marked.

use std::path::Path;

use rayon::prelude::*;

use super::scene::Scene;
use super::Fault;
use crate::kn5tool::paint::paint_track;
use crate::kn5tool::raster::{PaintMode, Panel, Sheet};
use crate::kn5tool::scan::scan;
use crate::kn5tool::Track;

const SIZE: (usize, usize) = (960, 540);
/// Metres before the fault the car stands.
const BACK_M: usize = 11;
const EYE_M: f32 = 1.3;
const FOV_DEG: f32 = 62.0;
/// Pictures painted at once: each painter holds its own textures.
const PAINTERS: usize = 3;

/// The corners of a box around the point, drawn over the picture.
fn mark(sheet: &mut Sheet, panel: &Panel, point: [f32; 3]) {
    let c = panel.to_camera(point);
    if c[2] < 0.5 {
        return;
    }
    let x = sheet.width as f32 * 0.5 + panel.focal * c[0] / c[2];
    let y = sheet.height as f32 * 0.5 - panel.focal * c[1] / c[2];
    let half = (panel.focal / c[2]).clamp(14.0, 60.0);
    let mut dot = |x: f32, y: f32| {
        let (x, y) = (x as i64, y as i64);
        if x >= 0 && y >= 0 && (x as usize) < sheet.width && (y as usize) < sheet.height {
            let i = (y as usize * sheet.width + x as usize) * 3;
            sheet.rgb[i..i + 3].copy_from_slice(&[255, 0, 255]);
        }
    };
    let mut k = 0.0;
    while k <= half * 0.6 {
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0_f32)] {
            for thick in 0..3 {
                let t = thick as f32;
                dot(x + sx * (half - k), y + sy * (half - t));
                dot(x + sx * (half - t), y + sy * (half - k));
            }
        }
        k += 1.0;
    }
}

/// The camera looking at the fault from the road before it.
fn camera(scene: &Scene, fault: &Fault) -> Panel {
    let at = (fault.s / super::scene::STATION_M) as usize;
    let at = at.min(scene.stations.len() - 1);
    let from = scene.stations[at.saturating_sub(BACK_M)];
    let eye = [from.p[0], from.p[1] + EYE_M, from.p[2]];
    let (dx, dy, dz) = (fault.x - eye[0], fault.y - eye[1], fault.z - eye[2]);
    let flat = dx.hypot(dz);
    let (mut yaw, pitch) = if flat > 1.0 {
        (
            dx.atan2(-dz).to_degrees(),
            dy.atan2(flat).to_degrees().clamp(-22.0, 14.0),
        )
    } else {
        (from.dir[0].atan2(-from.dir[1]).to_degrees(), -12.0)
    };
    // Keep part of the road in view when the fault is far to a side.
    let ahead = from.dir[0].atan2(-from.dir[1]).to_degrees();
    let turn = (yaw - ahead + 540.0).rem_euclid(360.0) - 180.0;
    yaw = ahead + turn.clamp(-55.0, 55.0);
    Panel::new(
        0,
        0,
        0,
        SIZE.0,
        SIZE.1,
        eye,
        yaw,
        pitch - 2.0,
        FOV_DEG,
        PaintMode::Shaded,
        String::new(),
    )
}

/// Paints the `count` first faults into `out` and records the file name on each.
pub fn take(
    track: &Track,
    scene: &Scene,
    faults: &mut [Fault],
    out: &Path,
    count: usize,
) -> Result<(), String> {
    let count = count.min(faults.len());
    if count == 0 || scene.stations.is_empty() {
        return Ok(());
    }
    std::fs::create_dir_all(out).map_err(|e| format!("cannot create {}: {e}", out.display()))?;
    let scanned = scan(track)?;
    let cameras: Vec<Panel> = faults[..count].iter().map(|f| camera(scene, f)).collect();
    // One walk of the files for each thread, each painting its share of the pictures.
    let share = count.div_ceil(rayon::current_num_threads().clamp(1, PAINTERS));
    let painted: Vec<Result<(), String>> = faults[..count]
        .par_chunks_mut(share)
        .zip(cameras.par_chunks(share))
        .enumerate()
        .map(|(chunk, (faults, cameras))| {
            let mut sheets: Vec<Sheet> = (0..faults.len())
                .map(|_| Sheet::new(SIZE.0, SIZE.1, PaintMode::Shaded))
                .collect();
            let panels: Vec<Panel> = cameras
                .iter()
                .enumerate()
                .map(|(i, panel)| {
                    let mut panel = panel.clone();
                    panel.sheet = i;
                    panel
                })
                .collect();
            let report = paint_track(track, &scanned, &mut sheets, &panels)?;
            for warning in &report.warnings {
                eprintln!("Aviso (fotos): {warning}");
            }
            for (i, fault) in faults.iter_mut().enumerate() {
                mark(&mut sheets[i], &panels[i], [fault.x, fault.y, fault.z]);
                let number = chunk * share + i + 1;
                let name = format!("fallo-{number:02}-m{:05.0}.png", fault.s);
                sheets[i]
                    .write_png(&out.join(&name))
                    .map_err(|e| format!("cannot write {name}: {e}"))?;
                fault.shot = Some(name);
            }
            Ok(())
        })
        .collect();
    painted.into_iter().collect::<Result<(), String>>()?;
    Ok(())
}
