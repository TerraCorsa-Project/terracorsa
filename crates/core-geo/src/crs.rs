// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Forward projections of the grids that national elevation files are cut on.
//!
//! Only what a declarative provider can name in `native_epsg`: the ETRS89 and WGS84 UTM zones,
//! the British National Grid and the European equal-area grid. Everything takes WGS84 degrees;
//! ETRS89 is read as WGS84, half a metre apart at most.

use crate::proj::{WGS84_A, WGS84_E2, WGS84_F};
use crate::square::Squared;

/// A projected coordinate system a provider's files can be in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NativeCrs {
    /// UTM zone of the northern hemisphere, on WGS84 (`326xx`) or ETRS89 (`258xx`).
    Utm(u8),
    /// British National Grid, `EPSG:27700`.
    BritishGrid,
    /// ETRS89 Lambert azimuthal equal-area, `EPSG:3035`.
    EuropeEqualArea,
}

impl NativeCrs {
    /// The system behind an EPSG code, or `None` when it is not one of the supported ones.
    pub fn from_epsg(code: u32) -> Option<Self> {
        match code {
            25828..=25838 => Some(Self::Utm((code - 25800) as u8)),
            32601..=32660 => Some(Self::Utm((code - 32600) as u8)),
            27700 => Some(Self::BritishGrid),
            3035 => Some(Self::EuropeEqualArea),
            _ => None,
        }
    }

    /// `(east, north)` in metres of a WGS84 position in degrees.
    pub fn forward(self, lat: f64, lon: f64) -> (f64, f64) {
        match self {
            Self::Utm(zone) => TransverseMercator {
                a: WGS84_A,
                f: WGS84_F,
                k0: 0.9996,
                lat0: 0.0,
                lon0: f64::from(zone) * 6.0 - 183.0,
                false_east: 500_000.0,
                false_north: 0.0,
            }
            .forward(lat, lon),
            Self::BritishGrid => {
                let (lat, lon) = wgs84_to_osgb36(lat, lon);
                TransverseMercator {
                    a: AIRY_A,
                    f: AIRY_F,
                    k0: 0.999_601_271_7,
                    lat0: 49.0,
                    lon0: -2.0,
                    false_east: 400_000.0,
                    false_north: -100_000.0,
                }
                .forward(lat, lon)
            }
            Self::EuropeEqualArea => laea_europe(lat, lon),
        }
    }
}

struct TransverseMercator {
    a: f64,
    f: f64,
    k0: f64,
    lat0: f64,
    lon0: f64,
    false_east: f64,
    false_north: f64,
}

impl TransverseMercator {
    /// Krüger's series to the fourth power of the third flattening: under a millimetre anywhere
    /// inside a zone and well past its edges.
    fn forward(&self, lat: f64, lon: f64) -> (f64, f64) {
        let n = self.f / (2.0 - self.f);
        let (n2, n3, n4) = (n * n, n * n * n, n * n * n * n);
        let radius = self.a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0);
        let alpha = [
            n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0 + 41.0 * n4 / 180.0,
            13.0 * n2 / 48.0 - 3.0 * n3 / 5.0 + 557.0 * n4 / 1440.0,
            61.0 * n3 / 240.0 - 103.0 * n4 / 140.0,
            49_561.0 * n4 / 161_280.0,
        ];
        let e = (self.f * (2.0 - self.f)).sqrt();
        let conformal = |lat_deg: f64| {
            let s = lat_deg.to_radians().sin();
            (s.atanh() - e * (e * s).atanh()).sinh()
        };
        let place = |t: f64, d_lon: f64| {
            let xi = t.atan2(d_lon.cos());
            let eta = (d_lon.sin() / (1.0 + t * t).sqrt()).atanh();
            let (mut x, mut y) = (eta, xi);
            for (j, a) in alpha.iter().enumerate() {
                let k = 2.0 * (j as f64 + 1.0);
                y += a * (k * xi).sin() * (k * eta).cosh();
                x += a * (k * xi).cos() * (k * eta).sinh();
            }
            (x, y)
        };
        let (x, y) = place(conformal(lat), (lon - self.lon0).to_radians());
        let (_, y0) = place(conformal(self.lat0), 0.0);
        (
            self.false_east + self.k0 * radius * x,
            self.false_north + self.k0 * radius * (y - y0),
        )
    }
}

const AIRY_A: f64 = 6_377_563.396;
const AIRY_F: f64 = 1.0 / 299.324_964_6;

/// WGS84 to OSGB36 degrees with the published seven-parameter shift, good to about three metres.
/// The exact answer needs a national grid of corrections that is not worth shipping for terrain.
fn wgs84_to_osgb36(lat: f64, lon: f64) -> (f64, f64) {
    let (phi, lam) = (lat.to_radians(), lon.to_radians());
    let nu = WGS84_A / (1.0 - WGS84_E2 * phi.sin().squared()).sqrt();
    let (x, y, z) = (
        nu * phi.cos() * lam.cos(),
        nu * phi.cos() * lam.sin(),
        nu * (1.0 - WGS84_E2) * phi.sin(),
    );
    let sec = |s: f64| (s / 3600.0).to_radians();
    let (rx, ry, rz) = (sec(-0.1502), sec(-0.2470), sec(-0.8421));
    let s = 1.0 + 20.4894e-6;
    let xb = -446.448 + s * x - rz * y + ry * z;
    let yb = 125.157 + rz * x + s * y - rx * z;
    let zb = -542.060 - ry * x + rx * y + s * z;

    let e2 = AIRY_F * (2.0 - AIRY_F);
    let p = xb.hypot(yb);
    let mut phi = zb.atan2(p * (1.0 - e2));
    for _ in 0..6 {
        let nu = AIRY_A / (1.0 - e2 * phi.sin().squared()).sqrt();
        phi = (zb + e2 * nu * phi.sin()).atan2(p);
    }
    (phi.to_degrees(), yb.atan2(xb).to_degrees())
}

/// Lambert azimuthal equal-area on GRS80, centred at 52° N 10° E.
fn laea_europe(lat: f64, lon: f64) -> (f64, f64) {
    let e2 = WGS84_E2;
    let e = e2.sqrt();
    let q = |phi: f64| {
        let s = phi.sin();
        (1.0 - e2) * (s / (1.0 - e2 * s * s) + (e * s).atanh() / e)
    };
    let (phi0, lam0) = (52.0_f64.to_radians(), 10.0_f64.to_radians());
    let qp = q(std::f64::consts::FRAC_PI_2);
    let rq = WGS84_A * (qp / 2.0).sqrt();
    let beta = (q(lat.to_radians()) / qp).clamp(-1.0, 1.0).asin();
    let beta0 = (q(phi0) / qp).asin();
    let d = WGS84_A * phi0.cos() / ((1.0 - e2 * phi0.sin().squared()).sqrt() * rq * beta0.cos());
    let dl = lon.to_radians() - lam0;
    let b = rq
        * (2.0 / (1.0 + beta0.sin() * beta.sin() + beta0.cos() * beta.cos() * dl.cos())).sqrt();
    (
        4_321_000.0 + b * d * beta.cos() * dl.sin(),
        3_210_000.0
            + b / d * (beta0.cos() * beta.sin() - beta0.sin() * beta.cos() * dl.cos()),
    )
}

/// Name of the 5 km square of the British National Grid whose south-west corner is at
/// `(east, north)`: the two letters of the 100 km square and the kilometres inside it (`AB0510`).
pub fn british_square_5km(east: f64, north: f64) -> Option<String> {
    let (e100, n100) = ((east / 100_000.0).floor(), (north / 100_000.0).floor());
    if !(0.0..=6.0).contains(&e100) || !(0.0..=12.0).contains(&n100) {
        return None;
    }
    let (e100, n100) = (e100 as i32, n100 as i32);
    let letter = |index: i32| {
        // The alphabet of the grid has no I.
        let skip = i32::from(index > 7);
        char::from(b'A' + (index + skip) as u8)
    };
    let first = (19 - n100) - (19 - n100) % 5 + (e100 + 10) / 5;
    let second = (19 - n100) * 5 % 25 + e100 % 5;
    let km = |v: f64| ((v.rem_euclid(100_000.0)) / 5000.0).floor() as i32 * 5;
    Some(format!("{}{}{:02}{:02}", letter(first), letter(second), km(east), km(north)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(got: (f64, f64), want: (f64, f64), tolerance: f64) {
        assert!(
            (got.0 - want.0).abs() < tolerance && (got.1 - want.1).abs() < tolerance,
            "{got:?} is not {want:?}"
        );
    }

    #[test]
    fn utm_agrees_with_the_local_projection_and_known_corners() {
        // On the central meridian the easting is the false one and the northing is the scaled
        // meridian arc; 45° N is a published value.
        close(NativeCrs::Utm(32).forward(45.0, 9.0), (500_000.0, 4_982_950.4), 0.1);
        let local = crate::proj::LocalProjection::new(47.0, 9.0).unwrap();
        let [x, z] = local.project(47.6, 11.2);
        let (_, n0) = NativeCrs::Utm(32).forward(47.0, 9.0);
        let (e, n) = NativeCrs::Utm(32).forward(47.6, 11.2);
        close((e, n), (500_000.0 + 0.9996 * x, n0 - 0.9996 * z), 0.02);
    }

    #[test]
    fn the_british_grid_lands_within_the_accuracy_of_the_shift() {
        // Worked example of the Ordnance Survey guide: 52°39'28.72"N 1°42'57.79"E in ETRS89 is
        // 651409.804 E, 313177.450 N.
        let (e, n) = NativeCrs::BritishGrid.forward(52.657_977_4, 1.716_052_3);
        close((e, n), (651_409.8, 313_177.4), 6.0);
    }

    #[test]
    fn the_european_grid_matches_the_worked_example_of_its_registry() {
        // EPSG guidance note 7-2: 50° N 5° E.
        close(NativeCrs::EuropeEqualArea.forward(50.0, 5.0), (3_962_799.45, 2_999_718.85), 0.05);
    }

    #[test]
    fn british_squares_are_named_like_the_map_sheets() {
        assert_eq!(british_square_5km(320_000.0, 505_000.0).as_deref(), Some("NY2005"));
        assert_eq!(british_square_5km(651_409.0, 313_177.0).as_deref(), Some("TG5010"));
        assert_eq!(british_square_5km(80_000.0, 5_000.0).as_deref(), Some("SV8005"));
        assert_eq!(british_square_5km(-10.0, 5_000.0), None);
    }

    #[test]
    fn unknown_codes_are_refused() {
        assert_eq!(NativeCrs::from_epsg(25832), Some(NativeCrs::Utm(32)));
        assert_eq!(NativeCrs::from_epsg(5514), None);
    }
}
