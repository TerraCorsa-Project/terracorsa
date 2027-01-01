// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The surface core: one ground mesh with the road network stamped into it.
//!
//! Instead of separate road ribbons, junction discs, verge strips and a terrain grid stitched
//! together afterwards, the ground is built in three steps (see the design note in the internal
//! repo, `contexto/diseno-nucleo.md`):
//!
//! 1. [`plan`]: a planar map of non-overlapping surfaces (carriageway, shoulder, verge);
//! 2. a constrained triangulation of the whole area with those boundaries as fixed edges;
//! 3. a height for every vertex from the surface it belongs to.
//!
//! This module lives beside the current mesh generator and is not used by it yet.

pub mod between;
pub mod decals;
mod gaps;
pub mod heights;
pub mod level_walls;
mod edge_paint;
pub mod house_fronts;
pub mod islands;
pub mod junction_paint;
mod kerbs;
pub mod mesh;
pub mod mesh_guard;
pub mod output;
pub mod plan;
mod rock_patches;
mod mouth_banks;
mod road_normals;
pub mod route_rows;
pub(crate) mod street_levels;
