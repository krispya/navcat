//! Navigation mesh generation and querying, a Rust port of the TypeScript library
//! [navcat](https://github.com/isaac-mason/navcat).
//!
//! - [`generate`] turns triangles into the polygons of a nav mesh tile, step by step.
//! - [`query`] holds the nav mesh, and finds paths and positions on it.
//! - [`blocks`] combines the steps for common cases, such as generating a whole nav mesh.
//!
//! Results match the TypeScript library exactly: both use `f64` and evaluate in the same order.

pub mod blocks;
pub mod generate;
pub mod geometry;
pub mod math;
pub mod query;

mod hash;
mod index_pool;

/// Checks the example in the readme.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
