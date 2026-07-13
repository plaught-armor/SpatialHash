class_name SpatialHash3D
extends RefCounted
## A uniform spatial-hash grid over 3D points — the DOD answer to "who is near
## point P?" without testing all N. The grid stores integer INDICES into a
## caller-owned position array; it never owns the positions (D4: positions live
## in one SoA on the caller — a manager, a `PackedVector3Array`). The hash is a
## pure index over that array.
##
## D2 — each cell is an existence-set: an agent's index is PRESENT in the bucket
##      for the cell it occupies. The bucket IS the truth; no per-agent "cell"
##      field to desync.
## D4 — buckets hold only `int` indices into the caller's SoA position array.
## D8 "do less" — a radius query visits only the cells covering the query AABB
##      (~3x3x3 when cell_size ~= radius), not the whole population. Cells touched
##      is independent of N.
##
## Two usage modes:
##   1. Rebuild-per-frame (`build`) — canonical when most agents move each frame
##      (boids, perception sweeps). Cheapest correct shape there.
##   2. Incremental (`add`/`move`/`remove`) — for mostly-static sets where a full
##      rebuild each frame would dominate.
## Pick one per grid; do not interleave build() with incremental edits on the
## same frame's data.
##
## The 3D twin of SpatialHash2D. Same API, cubic cells; a radius sweep touches a
## box of cells so cost grows with the cube of (radius / cell_size) — keep
## cell_size near the query radius.

## World-space edge length of one cubic cell. Set once at construction; tune to
## roughly the typical query radius for the ~3x3x3 sweet spot.
var _cell_size: float

## cell coordinate -> dense list of agent indices occupying that cell.
var _cells: Dictionary[Vector3i, PackedInt32Array] = { }

## Total indices held (sum of bucket sizes). O(1) `size()`.
var _count: int = 0

## Occupied-cell bounding box, used to bound the nearest-K ring expansion. Only
## meaningful when `_count > 0`. `remove()` does NOT shrink these (conservative:
## a stale-wide box costs a few extra empty rings, never a wrong answer).
var _min_cell: Vector3i = Vector3i.ZERO
var _max_cell: Vector3i = Vector3i.ZERO


func _init(cell_size: float) -> void:
	# Boundary precondition (M10) — fail loud, not assert (C12 strips in release).
	if cell_size <= 0.0:
		push_error("[SpatialHash3D] cell_size must be > 0, got %f" % cell_size)
		cell_size = 1.0 # keep the object usable rather than dividing by zero later
	_cell_size = cell_size


## Cell coordinate containing world point `p`.
func _cell_of(p: Vector3) -> Vector3i:
	return Vector3i(
		floori(p.x / _cell_size),
		floori(p.y / _cell_size),
		floori(p.z / _cell_size),
	)


## Drop all indices. O(number of occupied cells).
func clear() -> void:
	_cells.clear()
	_count = 0


## Number of indices currently held.
func size() -> int:
	return _count


## Number of non-empty cells.
func cell_count() -> int:
	return _cells.size()


## Bulk rebuild from a full position array: index `i` is inserted at the cell of
## `positions[i]`. Clears first. Use once per frame when most agents moved.
func build(positions: PackedVector3Array) -> void:
	clear()
	for i: int in positions.size():
		_insert(i, _cell_of(positions[i]))


## Add index `index` (a position into the caller's array) at world point `pos`.
## Caller must not double-add the same index; lifecycle is the caller's (as with
## an existence-set — presence is the truth).
func add(index: int, pos: Vector3) -> void:
	_insert(index, _cell_of(pos))


## Remove index `index`, known to sit at world point `pos`. `pos` locates the
## bucket (existence-based: no reverse index->cell map to keep in sync). No-op if
## the index is not in that cell's bucket.
func remove(index: int, pos: Vector3) -> void:
	_erase(index, _cell_of(pos))


## Move index `index` from `old_pos` to `new_pos`. If both map to the same cell
## the grid is unchanged (the caller's position array carries the sub-cell delta);
## otherwise it is a bucket erase + insert.
func move(index: int, old_pos: Vector3, new_pos: Vector3) -> void:
	var old_cell: Vector3i = _cell_of(old_pos)
	var new_cell: Vector3i = _cell_of(new_pos)
	if old_cell == new_cell:
		return
	_erase(index, old_cell)
	_insert(index, new_cell)

# --- internal ---------------------------------------------------------------


func _insert(index: int, c: Vector3i) -> void:
	if _count == 0:
		_min_cell = c
		_max_cell = c
	else:
		_min_cell = Vector3i(
			mini(_min_cell.x, c.x),
			mini(_min_cell.y, c.y),
			mini(_min_cell.z, c.z),
		)
		_max_cell = Vector3i(
			maxi(_max_cell.x, c.x),
			maxi(_max_cell.y, c.y),
			maxi(_max_cell.z, c.z),
		)
	# Dict-stored packed arrays are copy-on-write: pull, append, set back (C2-family
	# value semantics — the returned array is not a live handle into the Dict). Split
	# the miss path so the hit path never builds a throwaway default array.
	if _cells.has(c):
		var bucket: PackedInt32Array = _cells[c]
		bucket.append(index)
		_cells[c] = bucket
	else:
		var seed: PackedInt32Array = [index]
		_cells[c] = seed
	_count += 1


func _erase(index: int, c: Vector3i) -> void:
	if not _cells.has(c):
		return
	var bucket: PackedInt32Array = _cells[c]
	var at: int = bucket.find(index)
	if at == -1:
		return
	# Swap-back removal: order within a cell is irrelevant, so O(1) not O(k) shift
	# (avoids P6 pop-shift cost). Last element overwrites the hole, then drop tail.
	var last: int = bucket.size() - 1
	bucket[at] = bucket[last]
	bucket.resize(last)
	if bucket.is_empty():
		_cells.erase(c)
	else:
		_cells[c] = bucket
	_count -= 1

# --- queries ----------------------------------------------------------------


## Append to `out` the indices of agents within `radius` of `center`. Returns the
## number of CELLS examined — the "do less" number, ~constant regardless of N.
## `positions` MUST be the array whose indices were inserted (the SoA join key).
## `out` is appended to, not cleared — caller clears/reuses it (P20 reuse-buffer).
func query_radius(
		positions: PackedVector3Array,
		center: Vector3,
		radius: float,
		out: PackedInt32Array,
) -> int:
	var r2: float = radius * radius
	var lo: Vector3i = _cell_of(center - Vector3(radius, radius, radius))
	var hi: Vector3i = _cell_of(center + Vector3(radius, radius, radius))
	var cells_examined: int = 0
	for cx: int in range(lo.x, hi.x + 1):
		for cy: int in range(lo.y, hi.y + 1):
			for cz: int in range(lo.z, hi.z + 1):
				var key: Vector3i = Vector3i(cx, cy, cz)
				if not _cells.has(key):
					continue
				cells_examined += 1
				for idx: int in _cells[key]:
					if positions[idx].distance_squared_to(center) <= r2:
						out.append(idx)
	return cells_examined


## Append to `out` up to `k` indices nearest `center`, sorted nearest-first.
## Returns the count appended (min(k, size())). Expands cells in Chebyshev shells
## from the center cell, stopping once the k-th best is provably closer than any
## unexamined shell. The shell count is bounded by the occupied-cell span, so the
## loop always terminates (NASA rule 2). Heavier than `query_radius` — this is a
## convenience query, not the per-frame hot path.
func query_nearest(
		positions: PackedVector3Array,
		center: Vector3,
		k: int,
		out: PackedInt32Array,
) -> int:
	if k <= 0 or _count == 0:
		return 0
	var c0: Vector3i = _cell_of(center)
	# Bound: the farthest any occupied cell sits from c0 along any axis.
	var max_ring: int = maxi(
		maxi(
			maxi(absi(c0.x - _min_cell.x), absi(_max_cell.x - c0.x)),
			maxi(absi(c0.y - _min_cell.y), absi(_max_cell.y - c0.y)),
		),
		maxi(absi(c0.z - _min_cell.z), absi(_max_cell.z - c0.z)),
	)
	var cand: PackedInt32Array = []
	for ring: int in max_ring + 1:
		_collect_ring(c0, ring, cand)
		if cand.size() < k:
			continue
		# After fully scanning shell R, any unexamined point sits in a cell at
		# Chebyshev distance >= R+1, hence Euclidean distance >= R * cell_size
		# from `center` (center may sit at c0's far edge). Stop once the k-th
		# best is within that guaranteed-clear band.
		var kth2: float = _kth_smallest_dist2(positions, center, cand, k)
		var band: float = ring * _cell_size
		# `<=` not `<`: a point in an unexamined shell can equal `band` but never
		# beat it, so equality is still safe to stop on. Do not tighten to `<`.
		if kth2 <= band * band:
			break
	# Partial selection of the k nearest, nearest-first. O(n*k), k small — all
	# packed arrays (no Array/lambda alloc), strict `<` comparator (C11). Ties
	# resolve in arbitrary order.
	var m: int = cand.size()
	var d2: PackedFloat32Array = []
	d2.resize(m) # P7 pre-size
	for i: int in m:
		d2[i] = positions[cand[i]].distance_squared_to(center)
	var n: int = mini(k, m)
	for i: int in n:
		var best: int = i
		for j: int in range(i + 1, m):
			if d2[j] < d2[best]:
				best = j
		if best != i:
			var td: float = d2[i]
			d2[i] = d2[best]
			d2[best] = td
			var ti: int = cand[i]
			cand[i] = cand[best]
			cand[best] = ti
		out.append(cand[i])
	return n


# Append every index whose cell is at exactly Chebyshev distance `ring` from c0
# (the surface of the (2*ring+1)^3 cube), skipping the already-scanned interior.
func _collect_ring(c0: Vector3i, ring: int, cand: PackedInt32Array) -> void:
	if ring == 0:
		if _cells.has(c0):
			cand.append_array(_cells[c0])
		return
	for dx: int in range(-ring, ring + 1):
		for dy: int in range(-ring, ring + 1):
			for dz: int in range(-ring, ring + 1):
				if maxi(maxi(absi(dx), absi(dy)), absi(dz)) != ring:
					continue # shell only, no interior rescan
				var key: Vector3i = Vector3i(c0.x + dx, c0.y + dy, c0.z + dz)
				if _cells.has(key):
					cand.append_array(_cells[key])


# k-th smallest squared distance among candidate indices (1-based k). Assumes
# cand.size() >= k (guarded by caller).
func _kth_smallest_dist2(
		positions: PackedVector3Array,
		center: Vector3,
		cand: PackedInt32Array,
		k: int,
) -> float:
	var d2: PackedFloat32Array = []
	d2.resize(cand.size()) # P7 pre-size, no per-append grow
	for i: int in cand.size():
		d2[i] = positions[cand[i]].distance_squared_to(center)
	d2.sort()
	return d2[k - 1]
