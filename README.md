# Spatial Hash

A uniform spatial-hash grid for Godot 4.4+ — answer *"which agents are near point P?"* without testing all N. `SpatialHash2D` and `SpatialHash3D` index a caller-owned position array and serve **radius** and **nearest-K** queries by touching only the handful of cells covering the query, independent of population size.

Built for boids, perception sweeps, flow fields, proximity triggers, splitting-damage — anywhere a per-frame O(N²) neighbor scan is the bottleneck.

```
N= 1000  grid  3230 us   brute  44258 us   13.7x
N= 5000  grid  6108 us   brute 223889 us   36.7x
N=20000  grid 13053 us   brute 887488 us   68.0x
```
*(SpatialHash2D, 2000 radius queries, build-once-per-frame. `addons/spatial_hash/benchmark/benchmark.gd`, Godot 4.8.dev. Absolute numbers drift with hardware; the ratio and its growth with N are the point.)*

## Design

The grid is a **pure index over your data** — it never owns positions. You keep agent positions in one `PackedVector2Array` / `PackedVector3Array` (structure-of-arrays); the grid stores only integer indices into it, bucketed by cell. This is the data-oriented shape: existence-based membership (an index is *present* in the bucket for the cell it occupies — no per-agent `cell` field to desync), a single SoA join key, and a query that does less work rather than the same work faster.

## Install

Copy `addons/spatial_hash/` into your project's `addons/`. The two classes register as `class_name` globals — no plugin to enable, no autoload.

## Usage

Two modes; pick one per grid.

### Rebuild per frame (boids, most agents moving)

```gdscript
var positions: PackedVector2Array   # your SoA — index i is agent i
var _hash := SpatialHash2D.new(8.0) # cell_size ~= your query radius
var _near: PackedInt32Array = []    # reuse the buffer, don't realloc

func _physics_process(_dt: float) -> void:
    _hash.build(positions)          # one O(N) pass
    for i in positions.size():
        _near.clear()
        _hash.query_radius(positions, positions[i], 10.0, _near)
        for j in _near:             # neighbours of agent i
            ...
```

### Incremental (mostly-static sets)

```gdscript
_hash.add(i, positions[i])          # insert
_hash.move(i, old_pos, positions[i])# reslot after moving (no-op if same cell)
_hash.remove(i, positions[i])       # delete
```

### Nearest-K

```gdscript
var out: PackedInt32Array = []
var found := _hash.query_nearest(positions, muzzle_pos, 3, out) # 3 closest
# out holds up to 3 indices, nearest-first; `found` = min(k, size())
```

## API

Both `SpatialHash2D` and `SpatialHash3D` (swap `Vector2`→`Vector3`):

| Method | Notes |
|---|---|
| `_init(cell_size: float)` | Tune `cell_size` to ~the typical query radius for the ~3×3 (2D) / ~3×3×3 (3D) sweet spot. |
| `build(positions) -> void` | Bulk rebuild; index `i` placed at cell of `positions[i]`. Clears first. |
| `add(index, pos) -> void` | Incremental insert. Don't double-add an index. |
| `move(index, old_pos, new_pos) -> void` | Reslot; same-cell move is a no-op. |
| `remove(index, pos) -> void` | Delete; `pos` locates the bucket. No-op if absent. |
| `query_radius(positions, center, radius, out) -> int` | Appends indices within `radius` to `out`; returns cells examined. `out` is **not** cleared — you reuse it. |
| `query_nearest(positions, center, k, out) -> int` | Appends up to `k` nearest indices, nearest-first; returns count. Heavier than radius — a convenience query, not the hot path. |
| `clear() -> void` / `size() -> int` / `cell_count() -> int` | |

**Contract:** the `positions` array passed to any query MUST be the one whose indices you inserted — the indices in the grid are positions into it (the SoA join key). `out` is appended to, so `clear()` it yourself between queries to reuse the buffer.

**On `cell_size`:** the sweet spot is ~the typical query radius. Too large and every query drags in neighbours it must then reject one by one; too small and `query_nearest` has to expand through more rings to reach k. A `cell_size` far *below* the typical gap between points is the degenerate case — the ring walk would probe a vast empty span — so `query_nearest` caps that walk and falls back to a single sweep of the occupied cells, which is exact and bounded. That is a safety net, not a substitute for tuning: it costs O(occupied cells) per query.

## Determinism (lockstep netcode, replay verification)

`query_nearest` returns *a* correct k-nearest set — the distances are exact and unique. Which of several **exactly equidistant** points you get is not pinned: the base classes break ties by whichever the scan reached first, and that follows bucket order, which follows insertion history. Two grids holding identical points return identical distances but can return disjoint index sets:

```gdscript
var forward := SpatialHash2D.new(8.0)
forward.build(points)                         # inserted 0, 1, 2, ...
var reverse := SpatialHash2D.new(8.0)
for i in range(points.size() - 1, -1, -1):    # same points, opposite order
    reverse.add(i, points[i])
# same distances, different indices, when points tie exactly
```

Fine for gameplay — you asked for *the nearest 5*, and you got five genuinely nearest. It matters only if you hash returned **indices** across machines.

For that, use `SpatialHash2DDeterministic` / `SpatialHash3DDeterministic`. Same API (they subclass the originals), but candidates are ordered by *(distance, then index)* — a total order, so the result is a pure function of the point set and the query, independent of insertion order, removals, or which internal path the query took. Costs 14–18% on `query_nearest`; nothing else changes.

```gdscript
var _hash := SpatialHash2DDeterministic.new(8.0)   # drop-in; everything else identical
```

Three things it does **not** give you:

- **`query_radius` ordering.** Its output order follows bucket order. Treat it as a set — `sort()` it before hashing. Membership is already deterministic.
- **A deterministic simulation.** Your positions must already be bit-identical on every machine. That is the caller's problem, and the harder half.
- **Agreement across mismatched engine builds.** `Vector2`/`Vector3` are `real_t`; a double-precision Godot build computes different distances than a single-precision one. Clients must run matching builds — a lockstep constraint that predates this addon.

## Example

`addons/spatial_hash/example/example.tscn` (the project's main scene) — a drifting point cloud, grid rebuilt each frame, points within radius of the mouse highlighted. Run it and move the mouse: only the local neighborhood lights up.

## Tests / benchmark

```
godot --headless --script tests/test_spatial_hash.gd                     # cross-checks vs brute force, exits nonzero on fail
godot --headless --script addons/spatial_hash/benchmark/benchmark.gd     # the table above
```

## License

MIT — see `LICENSE`.
