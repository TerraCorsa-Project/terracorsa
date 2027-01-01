// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Local Transverse Mercator coordinate projection on the WGS84 ellipsoid.
//!
//! # Coordinate System Convention
//! TerraCorsa uses a right-handed Y-up local Cartesian coordinate system centered at
//! `(origin_lat, origin_lon)` so all coordinates stay small and well within
//! Assetto Corsa's 32-bit float precision budget:
//! - `+X` = **East** (meters)
//! - `+Y` = **Up** (elevation above sea level / datum, meters)
//! - `+Z` = **South** (meters, i.e., `z = -north_meters`)
//!
//! Note that `X (East) × Y (Up) = Z (South)` forms a standard right-handed
//! Y-up 3D frame where `-Z` points North.

use serde::{Deserialize, Serialize};

use crate::error::{GeoError, Result};
use crate::square::Squared;

/// WGS84 semi-major axis in meters.
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 first eccentricity squared: `e^2 = 2f - f^2`.
pub const WGS84_E2: f64 = 2.0 * WGS84_F - WGS84_F * WGS84_F;
/// WGS84 second eccentricity squared: `e'^2 = e^2 / (1 - e^2)`.
pub const WGS84_EP2: f64 = WGS84_E2 / (1.0 - WGS84_E2);
/// Mean Earth radius in meters (for spherical haversine helper).
pub const EARTH_MEAN_RADIUS_M: f64 = 6_371_008.8;

/// A 3D point in local Assetto Corsa meter space (`+X` East, `+Y` Up, `+Z` South).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LocalPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl LocalPoint {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Converts to single-precision `[x, y, z]` suitable for `.kn5` and `.ai` binaries.
    pub fn to_f32_array(self) -> [f32; 3] {
        [self.x as f32, self.y as f32, self.z as f32]
    }
}

/// Local Transverse Mercator projection centered at `(origin_lat, origin_lon)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LocalProjection {
    origin_lat: f64,
    origin_lon: f64,
    origin_lat_rad: f64,
    origin_lon_rad: f64,
    origin_meridian_arc: f64,
    scale_factor: f64,
}

impl LocalProjection {
    /// Creates a new local Transverse Mercator projection centered at `(origin_lat, origin_lon)`
    /// in decimal degrees with central scale factor `k0 = 1.0`.
    pub fn new(origin_lat: f64, origin_lon: f64) -> Result<Self> {
        if !origin_lat.is_finite() || !(-89.5..=89.5).contains(&origin_lat) {
            return Err(GeoError::ProjectionError(format!(
                "origin_lat {origin_lat} out of valid Transverse Mercator range [-89.5, 89.5]"
            )));
        }
        if !origin_lon.is_finite() || !(-180.0..=180.0).contains(&origin_lon) {
            return Err(GeoError::ProjectionError(format!(
                "origin_lon {origin_lon} out of valid range [-180.0, 180.0]"
            )));
        }

        let origin_lat_rad = origin_lat.to_radians();
        let origin_lon_rad = origin_lon.to_radians();
        let origin_meridian_arc = meridional_arc(origin_lat_rad);

        Ok(Self {
            origin_lat,
            origin_lon,
            origin_lat_rad,
            origin_lon_rad,
            origin_meridian_arc,
            scale_factor: 1.0,
        })
    }

    pub fn origin_lat(&self) -> f64 {
        self.origin_lat
    }

    pub fn origin_lon(&self) -> f64 {
        self.origin_lon
    }

    /// Projects WGS84 `(lat, lon)` degrees into local `[x_meters, z_meters]`
    /// where `+X` is East and `+Z` is South (`z = -north_meters`).
    pub fn project(&self, lat: f64, lon: f64) -> [f64; 2] {
        let phi = lat.to_radians();
        let lambda = lon.to_radians();
        let d_lambda = wrap_angle_rad(lambda - self.origin_lon_rad);

        let sin_phi = phi.sin();
        let cos_phi = phi.cos();
        let tan_phi = if cos_phi.abs() > 1e-12 {
            sin_phi / cos_phi
        } else {
            0.0
        };

        let n = WGS84_A / (1.0 - WGS84_E2 * sin_phi * sin_phi).sqrt();
        let t = tan_phi * tan_phi;
        let c = WGS84_EP2 * cos_phi * cos_phi;
        let a = d_lambda * cos_phi;
        let a2 = a * a;
        let a3 = a2 * a;
        let a4 = a2 * a2;
        let a5 = a4 * a;
        let a6 = a4 * a2;

        let m = meridional_arc(phi);

        let x_east = self.scale_factor
            * n
            * (a
                + (1.0 - t + c) * a3 / 6.0
                + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * WGS84_EP2) * a5 / 120.0);

        let y_north = self.scale_factor
            * (m - self.origin_meridian_arc
                + n * tan_phi
                    * (a2 / 2.0
                        + (5.0 - t + 9.0 * c + 4.0 * c * c) * a4 / 24.0
                        + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * WGS84_EP2) * a6
                            / 720.0));

        [x_east, -y_north]
    }

    /// Projects `(lat, lon, elev_m)` into a 3D [`LocalPoint`] (`+X` East, `+Y` Up, `+Z` South).
    pub fn project_3d(&self, lat: f64, lon: f64, elev_m: f64) -> LocalPoint {
        let [x, z] = self.project(lat, lon);
        LocalPoint::new(x, elev_m, z)
    }

    /// Projects `(lat, lon, elev_m)` directly to Assetto Corsa `f32` coordinates `[x, y, z]`.
    pub fn project_ac_f32(&self, lat: f64, lon: f64, elev_m: f64) -> [f32; 3] {
        let [x, z] = self.project(lat, lon);
        [x as f32, elev_m as f32, z as f32]
    }

    /// Inverse projects local `(x_meters, z_meters)` (`+X` East, `+Z` South) back to WGS84 `(lat, lon)` degrees.
    pub fn unproject(&self, x_meters: f64, z_meters: f64) -> (f64, f64) {
        let y_north = -z_meters;
        let m1 = self.origin_meridian_arc + y_north / self.scale_factor;

        let e2 = WGS84_E2;
        let e4 = e2 * e2;
        let e6 = e4 * e2;

        let mu = m1 / (WGS84_A * (1.0 - e2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0));
        let sqrt_one_minus_e2 = (1.0 - e2).sqrt();
        let e1 = (1.0 - sqrt_one_minus_e2) / (1.0 + sqrt_one_minus_e2);
        let e1_2 = e1 * e1;
        let e1_3 = e1_2 * e1;
        let e1_4 = e1_2 * e1_2;

        let phi1 = mu
            + (3.0 * e1 / 2.0 - 27.0 * e1_3 / 32.0) * (2.0 * mu).sin()
            + (21.0 * e1_2 / 16.0 - 55.0 * e1_4 / 32.0) * (4.0 * mu).sin()
            + (151.0 * e1_3 / 96.0) * (6.0 * mu).sin()
            + (1097.0 * e1_4 / 512.0) * (8.0 * mu).sin();

        let sin_phi1 = phi1.sin();
        let cos_phi1 = phi1.cos().max(1e-12);
        let tan_phi1 = sin_phi1 / cos_phi1;

        let denom = 1.0 - e2 * sin_phi1 * sin_phi1;
        let n1 = WGS84_A / denom.sqrt();
        let r1 = WGS84_A * (1.0 - e2) / denom.powf(1.5);
        let t1 = tan_phi1 * tan_phi1;
        let c1 = WGS84_EP2 * cos_phi1 * cos_phi1;

        let d = x_meters / (n1 * self.scale_factor);
        let d2 = d * d;
        let d3 = d2 * d;
        let d4 = d2 * d2;
        let d5 = d4 * d;
        let d6 = d4 * d2;

        let lat_rad = phi1
            - (n1 * tan_phi1 / r1)
                * (d2 / 2.0
                    - (5.0 + 3.0 * t1 + 10.0 * c1 - 4.0 * c1 * c1 - 9.0 * WGS84_EP2) * d4 / 24.0
                    + (61.0 + 90.0 * t1 + 298.0 * c1 + 45.0 * t1 * t1 - 252.0 * WGS84_EP2
                        - 3.0 * c1 * c1)
                        * d6
                        / 720.0);

        let lon_rad = self.origin_lon_rad
            + (d
                - (1.0 + 2.0 * t1 + c1) * d3 / 6.0
                + (5.0 - 2.0 * c1 + 28.0 * t1 - 3.0 * c1 * c1 + 8.0 * WGS84_EP2
                    + 24.0 * t1 * t1)
                    * d5
                    / 120.0)
                / cos_phi1;

        (lat_rad.to_degrees(), normalize_lon_deg(lon_rad.to_degrees()))
    }

    /// Computes spherical haversine distance in meters between two `(lat, lon)` pairs.
    pub fn haversine_distance_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
        let p1 = lat1.to_radians();
        let p2 = lat2.to_radians();
        let dp = (lat2 - lat1).to_radians();
        let dl = (lon2 - lon1).to_radians();
        let a = (dp / 2.0).sin().squared() + p1.cos() * p2.cos() * (dl / 2.0).sin().squared();
        let c = 2.0 * a.sqrt().atan2((1.0 - a).sqrt());
        EARTH_MEAN_RADIUS_M * c
    }

    /// Returns `(meters_per_degree_lat, meters_per_degree_lon)` on WGS84 at `lat` degrees.
    pub fn meters_per_degree(lat: f64) -> (f64, f64) {
        let phi = lat.to_radians();
        let sin_phi = phi.sin();
        let denom = 1.0 - WGS84_E2 * sin_phi * sin_phi;
        let m_rad = WGS84_A * (1.0 - WGS84_E2) / denom.powf(1.5);
        let n_rad = WGS84_A / denom.sqrt();
        let deg_to_rad = std::f64::consts::PI / 180.0;
        (m_rad * deg_to_rad, n_rad * phi.cos() * deg_to_rad)
    }
}

fn meridional_arc(phi: f64) -> f64 {
    let e2 = WGS84_E2;
    let e4 = e2 * e2;
    let e6 = e4 * e2;
    let c0 = 1.0 - e2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0;
    let c2 = 3.0 * e2 / 8.0 + 3.0 * e4 / 32.0 + 45.0 * e6 / 1024.0;
    let c4 = 15.0 * e4 / 256.0 + 45.0 * e6 / 1024.0;
    let c6 = 35.0 * e6 / 3072.0;
    WGS84_A
        * (c0 * phi - c2 * (2.0 * phi).sin() + c4 * (4.0 * phi).sin() - c6 * (6.0 * phi).sin())
}

fn wrap_angle_rad(mut angle: f64) -> f64 {
    while angle > std::f64::consts::PI {
        angle -= 2.0 * std::f64::consts::PI;
    }
    while angle < -std::f64::consts::PI {
        angle += 2.0 * std::f64::consts::PI;
    }
    angle
}

fn normalize_lon_deg(mut lon: f64) -> f64 {
    while lon > 180.0 {
        lon -= 360.0;
    }
    while lon < -180.0 {
        lon += 360.0;
    }
    lon
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_projects_to_zero_and_roundtrips() {
        // Puerto de Navacerrada, Madrid, Spain
        let origin_lat = 40.7885;
        let origin_lon = -4.0038;
        let proj = LocalProjection::new(origin_lat, origin_lon).unwrap();

        let [x0, z0] = proj.project(origin_lat, origin_lon);
        assert!(x0.abs() < 1e-9, "x0={x0}");
        assert!(z0.abs() < 1e-9, "z0={z0}");

        // 5 km NE offset
        let target_lat = 40.8250;
        let target_lon = -3.9500;
        let [x, z] = proj.project(target_lat, target_lon);
        assert!(x > 4000.0 && x < 5000.0, "expected ~4535m East, got {x}");
        assert!(
            z < -3500.0 && z > -4500.0,
            "expected ~-4050m South (North is -Z), got {z}"
        );

        let (rt_lat, rt_lon) = proj.unproject(x, z);
        assert!((rt_lat - target_lat).abs() < 1e-9);
        assert!((rt_lon - target_lon).abs() < 1e-9);
    }

    #[test]
    fn ac_coordinate_axes_match_documentation() {
        let proj = LocalProjection::new(40.0, -3.0).unwrap();
        let east = proj.project(40.0, -2.99);
        let north = proj.project(40.01, -3.0);
        let south = proj.project(39.99, -3.0);

        assert!(east[0] > 0.0, "+X must be East");
        assert!(north[1] < 0.0, "-Z must be North");
        assert!(south[1] > 0.0, "+Z must be South");

        let p3d = proj.project_ac_f32(40.0, -3.0, 1234.5);
        assert_eq!(p3d[1], 1234.5);
    }

    #[test]
    fn invalid_origin_rejected() {
        assert!(LocalProjection::new(90.0, 0.0).is_err());
        assert!(LocalProjection::new(40.0, 181.0).is_err());
        assert!(LocalProjection::new(f64::NAN, 0.0).is_err());
    }
}
