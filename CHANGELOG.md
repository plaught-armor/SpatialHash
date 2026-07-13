# Changelog

All notable changes to this project are documented here. Format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versioning is
[SemVer](https://semver.org/).

## [1.0.0]

Initial release.

### Added
- `SpatialHash2D` and `SpatialHash3D` — uniform spatial-hash grids indexing a
  caller-owned position array (SoA join by integer index; existence-based cell
  membership).
- `build()` bulk rebuild-per-frame plus incremental `add()` / `move()` /
  `remove()`.
- `query_radius()` — indices within a radius; returns cells examined.
- `query_nearest()` — k nearest, nearest-first; bounded Chebyshev-shell
  expansion with an early-out once the k-th best is provably closest.
- Headless correctness harness (`tests/test_spatial_hash.gd`) cross-checking
  both grids against brute-force scans (radius, nearest, incremental edits,
  negative coordinates, k>N clamp).
- Benchmark and a visual 2D example scene.
