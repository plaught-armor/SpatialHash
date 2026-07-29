class_name SpatialHash3D
extends RefCounted
## A uniform spatial-hash grid over 3D points — answers "who is near point P?"
## without testing all N. The grid stores integer INDICES into a caller-owned
## position array; it never owns the positions. Those live in one
## structure-of-arrays on the caller (a manager, a `PackedVector3Array`), and the
## hash is a pure index over it.
##
## Each cell is an existence-set: an agent's index is PRESENT in the bucket for
## the cell it occupies. The bucket IS the truth — there is no per-agent "cell"
## field that could desync from it. Buckets hold nothing but `int` indices into
## the caller's position array.
##
## A radius query visits only the cells covering the query AABB (~3x3x3 when
## cell_size ~= radius), never the whole population, so the cells touched stay
## independent of N. The win is doing less work, not the same work faster.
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

## Ceiling for the `_ring_walk_limit` search, so that loop is explicitly bounded.
const MAX_WALK_LIMIT: int = 1 << 16

## Cached ring-walk limit, valid while `_walk_limit_cells` matches `_cells.size()`.
var _walk_limit: int = 0
var _walk_limit_cells: int = -1

## Occupied-cell bounding box, used to bound the nearest-K ring expansion. Only
## meaningful when `_count > 0`. `remove()` does NOT shrink these (conservative:
## a stale-wide box costs a few extra empty rings, never a wrong answer).
var _min_cell: Vector3i = Vector3i.ZERO
var _max_cell: Vector3i = Vector3i.ZERO


func _init(cell_size: float) -> void:
	# Boundary precondition — fail loud. Not `assert`, which release builds strip.
	if cell_size <= 0.0:
		push_error("[SpatialHash3D] cell_size must be > 0, got %f" % cell_size)
		cell_size = 1.0 # keep the object usable rather than dividing by zero later
	_cell_size = cell_size


## Cell coordinate containing world point `p`.
func _cell_of(p: Vector3) -> Vector3i:
	return Vector3i(floori(p.x / _cell_size), floori(p.y / _cell_size), floori(p.z / _cell_size))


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
##
## The cell math and the bucket insert are spelled out here rather than routed
## through `_cell_of`/`_insert`, and the bounding box is accumulated in plain ints
## instead of rebuilding a `Vector3i` per point. Measured 1.9x over the helper-call
## form at N=20000 (Godot 4.7) — this is the per-frame path, so it earns the
## duplication. `add()` keeps the helpers; edit both when the cell math changes.
func build(positions: PackedVector3Array) -> void:
	clear()
	var n: int = positions.size()
	if n == 0:
		return
	var cs: float = _cell_size
	var first: Vector3 = positions[0]
	var min_x: int = floori(first.x / cs)
	var min_y: int = floori(first.y / cs)
	var min_z: int = floori(first.z / cs)
	var max_x: int = min_x
	var max_y: int = min_y
	var max_z: int = min_z
	for i: int in n:
		var p: Vector3 = positions[i]
		var cx: int = floori(p.x / cs)
		var cy: int = floori(p.y / cs)
		var cz: int = floori(p.z / cs)
		min_x = mini(min_x, cx)
		min_y = mini(min_y, cy)
		min_z = mini(min_z, cz)
		max_x = maxi(max_x, cx)
		max_y = maxi(max_y, cy)
		max_z = maxi(max_z, cz)
		var c: Vector3i = Vector3i(cx, cy, cz)
		if _cells.has(c):
			_cells[c].append(i)
		else:
			var seed: PackedInt32Array = [i]
			_cells[c] = seed
	_min_cell = Vector3i(min_x, min_y, min_z)
	_max_cell = Vector3i(max_x, max_y, max_z)
	_count = n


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
		_min_cell = Vector3i(mini(_min_cell.x, c.x), mini(_min_cell.y, c.y), mini(_min_cell.z, c.z))
		_max_cell = Vector3i(maxi(_max_cell.x, c.x), maxi(_max_cell.y, c.y), maxi(_max_cell.z, c.z))
	# A packed array reached through the Dictionary IS the stored one: Variant holds
	# it behind a shared refcounted handle (`PackedArrayRefBase *`), so appending
	# through the subscript writes the Dictionary's array — no copy, no write-back.
	# Verified on 4.7 and 4.8.dev; the store-it-back form measured 1.13x slower.
	# Split the miss path so the hit path never builds a throwaway default array.
	if _cells.has(c):
		_cells[c].append(index)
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
	# Swap-back removal: order within a cell is irrelevant, so this is O(1) rather
	# than the O(k) shift a front-pop costs. Last element overwrites the hole, then
	# the tail is dropped.
	# `bucket` aliases the stored array (see `_insert`), so this edits it in place.
	var last: int = bucket.size() - 1
	bucket[at] = bucket[last]
	bucket.resize(last)
	if bucket.is_empty():
		_cells.erase(c)
	_count -= 1


# Largest ring the walk may reach before sweeping every occupied cell becomes the
# cheaper option: the largest R with (2R+1)^3 <= 4 * occupied + 64. Integer-only
# and cached against the occupied-cell count.
#
# Integer rather than a float root on purpose. `pow(x, 1.0/3.0)` is not correctly
# rounded — it is libm, and libm differs between platforms and versions — so a
# one-ulp difference could flip this truncation, change which path a query takes,
# and hand two machines different (equally valid) answers on exact ties. Control
# flow stays in integers so the choice is identical everywhere.
func _ring_walk_limit() -> int:
	var cells: int = _cells.size()
	if cells == _walk_limit_cells:
		return _walk_limit
	var budget: int = 4 * cells + 64
	var r: int = 0
	# Explicitly bounded: (2R+1)^3 outgrows any reachable budget far below this.
	for _step: int in MAX_WALK_LIMIT:
		var side: int = 2 * (r + 1) + 1
		if side * side * side > budget:
			break
		r += 1
	_walk_limit = r
	_walk_limit_cells = cells
	return r

# --- queries ----------------------------------------------------------------


## Append to `out` the indices of agents within `radius` of `center`. Returns the
## number of CELLS examined — the "do less" number, ~constant regardless of N.
## `positions` MUST be the array whose indices were inserted (the SoA join key).
## `out` is appended to, not cleared — the caller clears and reuses one buffer.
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
## loop always terminates. Heavier than `query_radius` — this is a
## convenience query, not the per-frame hot path.
func query_nearest(positions: PackedVector3Array, center: Vector3, k: int, out: PackedInt32Array) -> int:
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
	# Running k best, kept sorted nearest-first as cells are scanned. Locals, not
	# fields: a query never writes to the grid, so concurrent queries stay safe.
	# A candidate that cannot beat the current k-th costs one compare, and the
	# k-th best is read straight off the tail — no per-shell sort, no candidate
	# list. Measured 1.7x (k=1) to 2.9x (k=32) over collect-then-select.
	var best_d2: PackedFloat32Array = []
	var best_i: PackedInt32Array = []
	# Shell expansion is output-sensitive, which degenerates when the grid is sparse
	# relative to its span (a cell_size far below the typical gap between points):
	# reaching the first occupied cell costs O(ring^3) probes of empty space — worse
	# in 3D than in 2D. Cap the probing at roughly what sweeping every occupied cell
	# would cost, then do exactly that. The fallback restarts the top-k from empty,
	# so no index can be offered twice and the answer matches the shell walk's.
	# Walking out to ring R probes (2R+1)^3 cells, so the budget collapses to a ring
	# limit — cached, so it costs one int compare per query.
	var walk_limit: int = _ring_walk_limit()
	for ring: int in max_ring + 1:
		if ring > walk_limit:
			best_d2.clear()
			best_i.clear()
			_scan_all_cells(positions, center, k, best_d2, best_i)
			break
		_scan_shell(positions, center, c0, ring, k, best_d2, best_i)
		if best_d2.size() >= k:
			# After fully scanning shell R, any unexamined point sits in a cell at
			# Chebyshev distance >= R+1, hence Euclidean distance >= R * cell_size
			# from `center` (center may sit at c0's far edge). Stop once the k-th
			# best is within that guaranteed-clear band.
			var band: float = ring * _cell_size
			# `<=` is the conservative side: a point in an unexamined shell sits
			# strictly beyond `band`, so stopping on equality can never miss one.
			if best_d2[k - 1] <= band * band:
				break
	out.append_array(best_i)
	return best_i.size()


# Scan every cell at exactly Chebyshev distance `ring` from c0 — the surface of
# the (2*ring+1)^3 cube. Walks that surface directly (the two z faces, then the
# y edges and x edges of each slab between them) instead of sweeping the whole
# cube and discarding the interior: ring 3 visits 218 cells, not 343.
func _scan_shell(
	positions: PackedVector3Array,
	center: Vector3,
	c0: Vector3i,
	ring: int,
	k: int,
	best_d2: PackedFloat32Array,
	best_i: PackedInt32Array,
) -> void:
	if ring == 0:
		_scan_cell(positions, center, c0, k, best_d2, best_i)
		return
	for dx: int in range(-ring, ring + 1):
		for dy: int in range(-ring, ring + 1):
			var lo: Vector3i = Vector3i(c0.x + dx, c0.y + dy, c0.z - ring)
			var hi: Vector3i = Vector3i(c0.x + dx, c0.y + dy, c0.z + ring)
			_scan_cell(positions, center, lo, k, best_d2, best_i)
			_scan_cell(positions, center, hi, k, best_d2, best_i)
	for dz: int in range(-ring + 1, ring):
		var z: int = c0.z + dz
		for dx: int in range(-ring, ring + 1):
			_scan_cell(positions, center, Vector3i(c0.x + dx, c0.y - ring, z), k, best_d2, best_i)
			_scan_cell(positions, center, Vector3i(c0.x + dx, c0.y + ring, z), k, best_d2, best_i)
		for dy: int in range(-ring + 1, ring):
			_scan_cell(positions, center, Vector3i(c0.x - ring, c0.y + dy, z), k, best_d2, best_i)
			_scan_cell(positions, center, Vector3i(c0.x + ring, c0.y + dy, z), k, best_d2, best_i)


# Offer every occupied cell to the running top-k, ignoring geometry — the sparse
# fallback. Costs one pass over the occupied cells and the indices in them, with no
# shell expansion, so it bounds a query that would otherwise walk empty space.
func _scan_all_cells(
	positions: PackedVector3Array,
	center: Vector3,
	k: int,
	best_d2: PackedFloat32Array,
	best_i: PackedInt32Array,
) -> void:
	for key: Vector3i in _cells:
		_scan_cell(positions, center, key, k, best_d2, best_i)


# Offer one cell's indices to the running top-k. `best_d2` stays sorted ascending
# and never exceeds k entries; `best_i` shadows it index-for-index. Caller
# guarantees k > 0.
#
# Candidates are ordered by (distance, THEN index) — a total order over distinct
# indices. Breaking ties by arrival instead would make the answer depend on bucket
# order, which follows insertion history, so two grids holding identical points
# could return identical distances and disjoint identities. Ordering by index makes
# the result a pure function of the point set and the query: independent of
# insertion order, of removals, and of whether the query took the ring walk or the
# sparse sweep. Costs under 10% here and buys a result you can hash across
# machines (lockstep, replays).
#
# The bucket loop is inline rather than split into a takes-a-bucket helper: this
# runs once per probed cell on the hot path, and the extra call measured 1.15x.
func _scan_cell(
	positions: PackedVector3Array,
	center: Vector3,
	key: Vector3i,
	k: int,
	best_d2: PackedFloat32Array,
	best_i: PackedInt32Array,
) -> void:
	if not _cells.has(key):
		return
	var full: bool = best_d2.size() >= k
	# Only read when `full`, so the not-full values are never consulted.
	var worst: float = best_d2[best_d2.size() - 1] if full else 0.0
	var worst_i: int = best_i[best_i.size() - 1] if full else 0
	for idx: int in _cells[key]:
		var d2: float = positions[idx].distance_squared_to(center)
		if full:
			# Strictly farther is the overwhelmingly common rejection, so it is
			# tested alone — one compare and out. Only an exact tie consults the
			# index, and a tie with a smaller index must displace the tail.
			if d2 > worst:
				continue
			# `>=`, not `>`: an entry equal on BOTH distance and index is the tail
			# itself, so it is already in the set and must not be inserted again.
			if d2 == worst and idx >= worst_i:
				continue
		var at: int = best_d2.size()
		if full:
			at -= 1 # the tail is about to fall off the end
		else:
			best_d2.resize(at + 1)
			best_i.resize(at + 1)
		while at > 0 and (best_d2[at - 1] > d2 or (best_d2[at - 1] == d2 and best_i[at - 1] > idx)):
			best_d2[at] = best_d2[at - 1]
			best_i[at] = best_i[at - 1]
			at -= 1
		best_d2[at] = d2
		best_i[at] = idx
		full = best_d2.size() >= k
		if full:
			worst = best_d2[best_d2.size() - 1]
			worst_i = best_i[best_i.size() - 1]
