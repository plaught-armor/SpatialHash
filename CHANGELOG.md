# Changelog

All notable changes to this project are documented here. Format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versioning is
[SemVer](https://semver.org/).

## [1.0.0] - 2026-07-29

Initial release. Nothing prior shipped, so the performance pass and the
determinism work that followed the first cut are folded in here rather than
recorded as changes against a version nobody could have used.

### Added
- `SpatialHash2D` and `SpatialHash3D` — uniform spatial-hash grids indexing a
  caller-owned position array (SoA join by integer index; existence-based cell
  membership).
- `build()` bulk rebuild-per-frame plus incremental `add()` / `move()` /
  `remove()`.
- `query_radius()` — indices within a radius; returns cells examined.
- `query_nearest()` — k nearest, nearest-first; a bounded top-k maintained
  while scanning, over cells expanded in Chebyshev shells, with an early-out
  once the k-th best is provably closer than any unexamined shell.
- Headless correctness harness (`tests/test_spatial_hash.gd`) cross-checking
  both grids against brute-force scans: radius, nearest, incremental edits,
  negative coordinates, k>N clamp, sparse clouds forcing deep shell expansion,
  exact-tie handling, and `build()` against a run of `add()` calls.
- Benchmark and a visual 2D example scene.

### Guarantees
- **Nearest-K is deterministic in its identities, not only its distances.**
  Points at exactly equal distance are returned lowest-index-first, so the
  result is a pure function of the point set and the query — independent of
  insertion order, of removals, and of which internal path the query took.
  Callers hashing returned indices across machines (lockstep, replay
  verification) can rely on this; see the README for what it does *not* cover
  (`query_radius` ordering, caller-side position determinism, and single- vs
  double-precision engine builds).
- **A misconfigured `cell_size` stays bounded.** A `cell_size` far below the
  typical gap between points would otherwise make nearest-K expand through
  O(ring²) / O(ring³) empty cells before reaching the first occupied one.
  The walk is capped and falls back to a single sweep of the occupied cells,
  which is exact and O(occupied cells). It is a safety net, not a substitute
  for tuning `cell_size` to roughly the query radius.
- **Queries never write to the grid**, so concurrent readers are safe.
- **Control flow contains no floating-point-derived branches**, so query paths
  cannot differ between platforms over a `libm` rounding difference.

### Performance
Measured on Godot 4.8.dev, best of 7 runs pinned to one core; ratios hold from
4.4.1 onward. Absolute figures drift with hardware.
- `query_radius` versus a brute-force O(N) scan: 13.6x at N=1000, 36.1x at
  N=5000, 67.9x at N=20000 — the win grows with N because the cells touched
  stay roughly constant.
- Ordering ties by index rather than by arrival costs under 10% of
  `query_nearest` (1.00x at k=1, 0.90x at k=32) and nothing on `build()`.

### Requires
Godot 4.4 or newer. Verified against 4.4.1, 4.6, 4.7, 4.7.1 and 4.8.dev —
1010 checks pass on each.
