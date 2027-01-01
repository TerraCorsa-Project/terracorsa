// SPDX-License-Identifier: AGPL-3.0-or-later

//! Bruma de distancia cocida en la foto del anillo de horizonte.
//!
//! El juego no siempre trae niebla (depende del tiempo y de lo que ponga CSP), así que el terreno
//! lejano se queda con el color de la foto hasta el borde del mundo y se ve como un recorte duro
//! contra el cielo. Lo que se hace aquí es lo que hace cualquier pintura de paisaje: mezclar cada
//! píxel hacia el color del cielo según lo lejos que esté del centro de la pista, que es donde
//! está el jugador. Al estar cocida en la textura, no cuesta nada en el juego y no depende de la
//! niebla.

/// Gradiente de bruma de un anillo de paisaje.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HazeGradient {
    /// Centro de la pista, en metros de la proyección.
    pub centre: [f64; 2],
    /// Distancia a la que la bruma empieza a notarse (m).
    pub start_m: f64,
    /// Distancia a la que la bruma llega a su tope (m).
    pub end_m: f64,
    /// Cuánto color del cielo se mezcla en el borde del anillo, `0..=1`.
    pub strength: f32,
    /// Color del cielo junto al horizonte, en `0..1` por canal.
    pub sky: [f32; 3],
}

impl HazeGradient {
    /// Bruma de un anillo que llega a `reach_m` del centro: nada en los primeros kilómetros y el
    /// tope en el borde.
    pub fn for_ring(centre: [f64; 2], reach_m: f64) -> Self {
        let reach = reach_m.max(2_000.0);
        Self {
            centre,
            start_m: (reach * 0.25).max(1_500.0),
            end_m: reach.max(3_000.0),
            strength: 0.55,
            sky: [0.62, 0.70, 0.82],
        }
    }

    /// Cuánto se mezcla el cielo en `(x, z)`, en `0..=strength`.
    pub fn strength_at(&self, x: f64, z: f64) -> f32 {
        let dx = x - self.centre[0];
        let dz = z - self.centre[1];
        let distance = (dx * dx + dz * dz).sqrt();
        let span = (self.end_m - self.start_m).max(1.0);
        let t = ((distance - self.start_m) / span).clamp(0.0, 1.0);
        // Suave al principio y casi plano al final: la bruma de verdad crece así.
        self.strength * (t * t * (3.0 - 2.0 * t)) as f32
    }

    /// Devuelve la foto de un rectángulo con la bruma cocida, o `None` si no se puede leer.
    pub fn bake(&self, bytes: &[u8], rect: [f64; 4]) -> Option<Vec<u8>> {
        let (width, height, rgba) = terracorsa_ac_formats::decode_image_rgba8(bytes).ok()?;
        if width == 0 || height == 0 {
            return None;
        }
        let mut baked = rgba.clone();
        for y in 0..height {
            let z = rect[1] + (rect[3] - rect[1]) * (f64::from(y) + 0.5) / f64::from(height);
            for x in 0..width {
                let px = rect[0] + (rect[2] - rect[0]) * (f64::from(x) + 0.5) / f64::from(width);
                let strength = self.strength_at(px, z);
                if strength <= 0.0 {
                    continue;
                }
                let index = ((y * width + x) * 4) as usize;
                for channel in 0..3 {
                    let value = f32::from(baked[index + channel]) / 255.0;
                    let mixed = value + (self.sky[channel] - value) * strength;
                    baked[index + channel] = (mixed.clamp(0.0, 1.0) * 255.0).round() as u8;
                }
            }
        }
        encode_png(width, height, &baked)
    }
}

/// PNG de un búfer RGBA8.
fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut bytes, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().ok()?;
        writer.write_image_data(rgba).ok()?;
    }
    bytes.shrink_to_fit();
    Some(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn png(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
        let mut pixels = Vec::with_capacity((width * height * 4) as usize);
        for _ in 0..width * height {
            pixels.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
        }
        encode_png(width, height, &pixels).expect("png")
    }

    fn centre_pixel(bytes: &[u8]) -> [u8; 3] {
        let (width, height, rgba) = terracorsa_ac_formats::decode_image_rgba8(bytes).expect("foto");
        let index = (((height / 2) * width + width / 2) * 4) as usize;
        [rgba[index], rgba[index + 1], rgba[index + 2]]
    }

    #[test]
    fn the_haze_grows_with_the_distance_and_stops_at_the_ring_edge() {
        let haze = HazeGradient::for_ring([0.0, 0.0], 12_000.0);
        assert_eq!(haze.strength_at(0.0, 0.0), 0.0);
        assert_eq!(haze.strength_at(1_000.0, 0.0), 0.0);
        let middle = haze.strength_at(8_000.0, 0.0);
        let edge = haze.strength_at(12_000.0, 0.0);
        assert!(middle > 0.0 && middle < edge, "{middle} no crece hasta {edge}");
        assert!((edge - haze.strength).abs() < 1e-6);
        // Más allá del borde no sigue creciendo.
        assert!((haze.strength_at(40_000.0, 0.0) - edge).abs() < 1e-6);
    }

    #[test]
    fn the_haze_keeps_the_ground_near_the_track_and_pulls_the_far_one_to_the_sky() {
        let haze = HazeGradient::for_ring([0.0, 0.0], 12_000.0);
        let dark = [40_u8, 60, 30];
        let near = png(8, 8, dark);
        let far = png(8, 8, dark);
        let near_rect = [-1_000.0, -1_000.0, 1_000.0, 1_000.0];
        let far_rect = [10_000.0, -1_000.0, 12_000.0, 1_000.0];
        let near_baked = haze.bake(&near, near_rect).expect("near");
        let far_baked = haze.bake(&far, far_rect).expect("far");
        // El suelo cercano no se toca.
        assert_eq!(centre_pixel(&near_baked), dark);
        // El lejano se acerca al color del cielo, canal a canal.
        let far_pixel = centre_pixel(&far_baked);
        for channel in 0..3 {
            assert!(
                far_pixel[channel] > dark[channel],
                "canal {channel} no se ha acercado al cielo: {far_pixel:?}"
            );
        }
        let sky = haze.sky.map(|v| (v * 255.0) as u8);
        assert!(
            far_pixel[2] > far_pixel[0],
            "el terreno lejano tiene que tirar a azul: {far_pixel:?} frente a {sky:?}"
        );
    }

    #[test]
    fn a_photo_that_cannot_be_read_is_left_alone() {
        let haze = HazeGradient::for_ring([0.0, 0.0], 12_000.0);
        assert!(haze.bake(b"no es una imagen", [0.0, 0.0, 1.0, 1.0]).is_none());
    }
}
