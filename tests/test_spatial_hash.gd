extends SceneTree
## Headless correctness harness. Cross-checks SpatialHash2D / SpatialHash3D
## against brute-force scans over the same random point clouds, plus incremental
## edit and edge-case coverage. Run:
##   godot --headless --script tests/test_spatial_hash.gd
## Exits 0 on all-pass, 1 on any failure (CI gate).

const SEED: int = 0xC0FFEE
const N: int = 500
const WORLD: float = 200.0
const CELL: float = 8.0
const RADIUS: float = 12.0
const TRIALS: int = 40

var _failures: int = 0
var _checks: int = 0


func _initialize() -> void:
	_test_2d_radius()
	_test_2d_nearest()
	_test_2d_incremental()
	_test_2d_edges()
	_test_3d_radius()
	_test_3d_nearest()
	_test_3d_incremental()
	_test_sparse_nearest()
	_test_degenerate_cell_size()
	_test_deterministic_variant()
	_test_packed_bucket_aliasing()
	_test_tied_distances()
	_test_build_matches_incremental()
	if _failures == 0:
		print("[test_spatial_hash] ALL PASS — %d checks" % _checks)
		quit(0)
	else:
		printerr("[test_spatial_hash] %d/%d checks FAILED" % [_failures, _checks])
		quit(1)


func _check(cond: bool, msg: String) -> void:
	_checks += 1
	if not cond:
		_failures += 1
		printerr("  FAIL: %s" % msg)

# --- 2D ----------------------------------------------------------------------


func _test_2d_radius() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED
	var pos: PackedVector2Array = _random_2d(rng, N)
	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	grid.build(pos)
	_check(grid.size() == N, "2D size after build == N")
	var out: PackedInt32Array = []
	for trial: int in TRIALS:
		var center: Vector2 = Vector2(rng.randf_range(0.0, WORLD), rng.randf_range(0.0, WORLD))
		out.clear()
		grid.query_radius(pos, center, RADIUS, out)
		var got: PackedInt32Array = _sorted(out)
		var want: PackedInt32Array = _brute_2d_radius(pos, center, RADIUS)
		_check(
			_eq_int(got, want),
			"2D radius trial matches brute (got %d want %d)" % [got.size(), want.size()],
		)


func _test_2d_nearest() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x1111
	var pos: PackedVector2Array = _random_2d(rng, N)
	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	grid.build(pos)
	var out: PackedInt32Array = []
	for trial: int in TRIALS:
		var center: Vector2 = Vector2(rng.randf_range(0.0, WORLD), rng.randf_range(0.0, WORLD))
		var k: int = rng.randi_range(1, 10)
		out.clear()
		var n: int = grid.query_nearest(pos, center, k, out)
		_check(n == out.size(), "2D nearest returned count == out size")
		_check(n == mini(k, N), "2D nearest count == min(k, N)")
		# Compare the sorted distance profile — indices can differ on exact ties,
		# distances cannot.
		var got_d: PackedFloat32Array = _dists_2d(pos, out, center)
		var want_d: PackedFloat32Array = _brute_2d_nearest_dists(pos, center, k)
		_check(_eq_float(got_d, want_d), "2D nearest distance profile matches brute (k=%d)" % k)


func _test_2d_incremental() -> void:
	var pos: PackedVector2Array = []
	pos.resize(4)
	pos[0] = Vector2(1, 1)
	pos[1] = Vector2(50, 50)
	pos[2] = Vector2(51, 51)
	pos[3] = Vector2(100, 3)
	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	for i: int in pos.size():
		grid.add(i, pos[i])
	_check(grid.size() == 4, "2D incremental size after 4 adds")
	var out: PackedInt32Array = []
	grid.query_radius(pos, Vector2(50, 50), 5.0, out)
	_check(_has(out, 1) and _has(out, 2), "2D add: cluster found")

	# move index 3 next to the cluster; old spot must no longer report it.
	var old3: Vector2 = pos[3]
	pos[3] = Vector2(52, 50)
	grid.move(3, old3, pos[3])
	_check(grid.size() == 4, "2D size unchanged after move")
	out.clear()
	grid.query_radius(pos, Vector2(50, 50), 5.0, out)
	_check(_has(out, 3), "2D move: index reachable at new pos")
	out.clear()
	grid.query_radius(pos, Vector2(100, 3), 5.0, out)
	_check(not _has(out, 3), "2D move: index gone from old pos")

	# remove it; size drops, no longer found.
	grid.remove(3, pos[3])
	_check(grid.size() == 3, "2D size after remove")
	out.clear()
	grid.query_radius(pos, Vector2(50, 50), 5.0, out)
	_check(not _has(out, 3), "2D remove: index gone")

	# move within the same cell is a structural no-op but must not corrupt.
	var old0: Vector2 = pos[0]
	pos[0] = old0 + Vector2(0.1, 0.1)
	grid.move(0, old0, pos[0])
	_check(grid.size() == 3, "2D same-cell move keeps size")


func _test_2d_edges() -> void:
	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	var pos: PackedVector2Array = []
	var out: PackedInt32Array = []
	_check(grid.query_nearest(pos, Vector2.ZERO, 5, out) == 0, "2D nearest on empty == 0")
	_check(
		grid.query_radius(pos, Vector2.ZERO, RADIUS, out) == 0,
		"2D radius on empty examines 0 cells",
	)
	# negative coordinates (floor division must land in negative cells).
	pos.resize(2)
	pos[0] = Vector2(-30, -30)
	pos[1] = Vector2(-31, -29)
	grid.build(pos)
	out.clear()
	grid.query_radius(pos, Vector2(-30, -30), 5.0, out)
	_check(_has(out, 0) and _has(out, 1), "2D negative-coord cells resolve")
	# k larger than population clamps.
	out.clear()
	_check(grid.query_nearest(pos, Vector2(-30, -30), 99, out) == 2, "2D nearest k>N clamps to N")

# --- 3D ----------------------------------------------------------------------


func _test_3d_radius() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x2222
	var pos: PackedVector3Array = _random_3d(rng, N)
	var grid: SpatialHash3D = SpatialHash3D.new(CELL)
	grid.build(pos)
	_check(grid.size() == N, "3D size after build == N")
	var out: PackedInt32Array = []
	for trial: int in TRIALS:
		var center: Vector3 = Vector3(
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
		)
		out.clear()
		grid.query_radius(pos, center, RADIUS, out)
		var got: PackedInt32Array = _sorted(out)
		var want: PackedInt32Array = _brute_3d_radius(pos, center, RADIUS)
		_check(
			_eq_int(got, want),
			"3D radius trial matches brute (got %d want %d)" % [got.size(), want.size()],
		)


func _test_3d_nearest() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x3333
	var pos: PackedVector3Array = _random_3d(rng, N)
	var grid: SpatialHash3D = SpatialHash3D.new(CELL)
	grid.build(pos)
	var out: PackedInt32Array = []
	for trial: int in TRIALS:
		var center: Vector3 = Vector3(
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
		)
		var k: int = rng.randi_range(1, 10)
		out.clear()
		var n: int = grid.query_nearest(pos, center, k, out)
		_check(n == mini(k, N), "3D nearest count == min(k, N)")
		var got_d: PackedFloat32Array = _dists_3d(pos, out, center)
		var want_d: PackedFloat32Array = _brute_3d_nearest_dists(pos, center, k)
		_check(_eq_float(got_d, want_d), "3D nearest distance profile matches brute (k=%d)" % k)


func _test_3d_incremental() -> void:
	var pos: PackedVector3Array = []
	pos.resize(3)
	pos[0] = Vector3(1, 1, 1)
	pos[1] = Vector3(50, 50, 50)
	pos[2] = Vector3(90, 5, 5)
	var grid: SpatialHash3D = SpatialHash3D.new(CELL)
	for i: int in pos.size():
		grid.add(i, pos[i])
	var old2: Vector3 = pos[2]
	pos[2] = Vector3(51, 50, 50)
	grid.move(2, old2, pos[2])
	var out: PackedInt32Array = []
	grid.query_radius(pos, Vector3(50, 50, 50), 5.0, out)
	_check(_has(out, 1) and _has(out, 2), "3D move: reachable at new pos")
	grid.remove(2, pos[2])
	out.clear()
	grid.query_radius(pos, Vector3(50, 50, 50), 5.0, out)
	_check(not _has(out, 2) and grid.size() == 2, "3D remove works")

# --- sparse clouds -----------------------------------------------------------


# The dense trials above never push nearest-K past a ring or two. A handful of
# points spread over a wide grid forces deep ring expansion, which is where a
# gap in the shell walk (a cell at Chebyshev distance R never visited) would show
# up as a silently wrong neighbour set. Brute force is the oracle.
func _test_sparse_nearest() -> void:
	for trial: int in 24:
		var rng: RandomNumberGenerator = RandomNumberGenerator.new()
		rng.seed = SEED ^ (0x5A5A + trial)
		var n: int = rng.randi_range(1, 40)
		var cell: float = [4.0, 12.0, 30.0][trial % 3]
		var spread: float = 400.0

		var pos: PackedVector2Array = []
		pos.resize(n)
		for i: int in n:
			pos[i] = Vector2(rng.randf_range(-spread, spread), rng.randf_range(-spread, spread))
		var grid: SpatialHash2D = SpatialHash2D.new(cell)
		grid.build(pos)
		for q: int in 6:
			var c: Vector2 = Vector2(
				rng.randf_range(-spread, spread),
				rng.randf_range(-spread, spread),
			)
			var k: int = rng.randi_range(1, n + 3)
			var out: PackedInt32Array = []
			grid.query_nearest(pos, c, k, out)
			_check(out.size() == mini(k, n), "2D sparse nearest count (cell=%.0f k=%d)" % [cell, k])
			_check(
				_eq_float(_dists_2d(pos, out, c), _brute_2d_nearest_dists(pos, c, k)),
				"2D sparse nearest profile (cell=%.0f n=%d k=%d)" % [cell, n, k],
			)

		# Tighter span in 3D: the shell is a surface, so a wide sparse cube would
		# spend the whole test walking empty cells.
		var span3: float = 60.0
		var pos3: PackedVector3Array = []
		pos3.resize(n)
		for i: int in n:
			pos3[i] = Vector3(
				rng.randf_range(-span3, span3),
				rng.randf_range(-span3, span3),
				rng.randf_range(-span3, span3),
			)
		var grid3: SpatialHash3D = SpatialHash3D.new(cell)
		grid3.build(pos3)
		for q: int in 6:
			var c3: Vector3 = Vector3(
				rng.randf_range(-span3, span3),
				rng.randf_range(-span3, span3),
				rng.randf_range(-span3, span3),
			)
			var k: int = rng.randi_range(1, n + 3)
			var out3: PackedInt32Array = []
			grid3.query_nearest(pos3, c3, k, out3)
			_check(
				out3.size() == mini(k, n),
				"3D sparse nearest count (cell=%.0f k=%d)" % [cell, k],
			)
			_check(
				_eq_float(_dists_3d(pos3, out3, c3), _brute_3d_nearest_dists(pos3, c3, k)),
				"3D sparse nearest profile (cell=%.0f n=%d k=%d)" % [cell, n, k],
			)


# `_insert` and `_erase` edit a bucket through the Dictionary and never store it
# back, which is only correct because Variant holds a packed array behind a shared
# refcounted handle — the bucket reached through the Dictionary IS the stored one.
# Verified on 4.4.1 / 4.6 / 4.7 / 4.8.dev. If an engine version ever copy-on-write
# detaches instead, every bucket edit would silently vanish; assert the engine
# behaviour directly so the failure names its own cause instead of surfacing as a
# baffling lost-index bug somewhere in `remove()`.
func _test_packed_bucket_aliasing() -> void:
	var cells: Dictionary[Vector2i, PackedInt32Array] = { }
	var key: Vector2i = Vector2i(3, -4)
	var seed: PackedInt32Array = [10, 20, 30]
	cells[key] = seed
	cells[key].append(40)
	_check(cells[key].size() == 4, "engine: subscript append lands in the Dictionary")
	var bucket: PackedInt32Array = cells[key]
	bucket[0] = 99
	_check(cells[key][0] == 99, "engine: element write via a local lands in the Dictionary")
	bucket.resize(2)
	_check(cells[key].size() == 2, "engine: resize via a local lands in the Dictionary")


# A cell_size far below the typical gap between points is a misconfiguration, but
# it must stay bounded rather than melting: ring expansion would otherwise probe
# O(ring^2) / O(ring^3) empty cells before reaching the first occupied one. Before
# the sweep fallback, the 2D case below took ~25 s for these 200 queries and the 3D
# case did not finish. Correctness is still checked against brute force — the
# fallback restarts the top-k, so it must produce the same answer, not just fast.
func _test_degenerate_cell_size() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x9999
	var n: int = 40
	var spread: float = 500.0
	var pos: PackedVector2Array = []
	pos.resize(n)
	for i: int in n:
		pos[i] = Vector2(rng.randf_range(-spread, spread), rng.randf_range(-spread, spread))
	var pos3: PackedVector3Array = []
	pos3.resize(n)
	for i: int in n:
		pos3[i] = Vector3(
			rng.randf_range(-spread, spread),
			rng.randf_range(-spread, spread),
			rng.randf_range(-spread, spread),
		)
	# cell_size 0.5 over a 1000-unit spread: ~2000 cells across, 40 points in them.
	var grid: SpatialHash2D = SpatialHash2D.new(0.5)
	grid.build(pos)
	var grid3: SpatialHash3D = SpatialHash3D.new(0.5)
	grid3.build(pos3)
	var t0: int = Time.get_ticks_usec()
	for trial: int in 20:
		var c: Vector2 = Vector2(rng.randf_range(-spread, spread), rng.randf_range(-spread, spread))
		var out: PackedInt32Array = []
		grid.query_nearest(pos, c, 5, out)
		_check(
			_eq_float(_dists_2d(pos, out, c), _brute_2d_nearest_dists(pos, c, 5)),
			"2D degenerate cell_size still exact",
		)
		var c3: Vector3 = Vector3(
			rng.randf_range(-spread, spread),
			rng.randf_range(-spread, spread),
			rng.randf_range(-spread, spread),
		)
		var out3: PackedInt32Array = []
		grid3.query_nearest(pos3, c3, 5, out3)
		_check(
			_eq_float(_dists_3d(pos3, out3, c3), _brute_3d_nearest_dists(pos3, c3, 5)),
			"3D degenerate cell_size still exact",
		)
	# Generous bound — the point is that it is bounded at all, not the exact figure.
	var elapsed_ms: int = (Time.get_ticks_usec() - t0) / 1000
	_check(
		elapsed_ms < 2000,
		"degenerate cell_size stays bounded (%d ms for 40 queries)" % elapsed_ms,
	)


# The deterministic subclasses must return the same INDICES for the same point set
# regardless of how the grid was filled. The base classes deliberately do not — they
# break ties by arrival, and arrival follows insertion history — so this also pins
# the difference between the two, and fails if the subclass ever stops overriding.
func _test_deterministic_variant() -> void:
	# Half the points sit on one spot, half on another, both equidistant from the
	# query — so every comparison is a tie and tie-breaking decides the whole answer.
	var tied: PackedVector2Array = []
	tied.resize(12)
	for i: int in 12:
		tied[i] = Vector2(10.0, 10.0) if i % 2 == 0 else Vector2(10.0, 12.0)
	var center: Vector2 = Vector2(10.0, 11.0)

	var forward: SpatialHash2DDeterministic = SpatialHash2DDeterministic.new(CELL)
	forward.build(tied)
	var reverse: SpatialHash2DDeterministic = SpatialHash2DDeterministic.new(CELL)
	for i: int in 12:
		reverse.add(11 - i, tied[11 - i])
	var a: PackedInt32Array = []
	var b: PackedInt32Array = []
	forward.query_nearest(tied, center, 5, a)
	reverse.query_nearest(tied, center, 5, b)
	_check(_eq_int(a, b), "2D deterministic: insertion order does not change indices")
	_check(
		_eq_float(_dists_2d(tied, a, center), _brute_2d_nearest_dists(tied, center, 5)),
		"2D deterministic: still a correct nearest set",
	)
	# Removing and re-adding a point moves its key to the end of the Dictionary's
	# iteration order — the subclass must be immune to that too.
	reverse.remove(0, tied[0])
	reverse.add(0, tied[0])
	var c: PackedInt32Array = []
	reverse.query_nearest(tied, center, 5, c)
	_check(_eq_int(a, c), "2D deterministic: churn does not change indices")

	var tied3: PackedVector3Array = []
	tied3.resize(12)
	for i: int in 12:
		tied3[i] = Vector3(10.0, 10.0, 0.0) if i % 2 == 0 else Vector3(10.0, 12.0, 0.0)
	var center3: Vector3 = Vector3(10.0, 11.0, 0.0)
	var forward3: SpatialHash3DDeterministic = SpatialHash3DDeterministic.new(CELL)
	forward3.build(tied3)
	var reverse3: SpatialHash3DDeterministic = SpatialHash3DDeterministic.new(CELL)
	for i: int in 12:
		reverse3.add(11 - i, tied3[11 - i])
	var a3: PackedInt32Array = []
	var b3: PackedInt32Array = []
	forward3.query_nearest(tied3, center3, 5, a3)
	reverse3.query_nearest(tied3, center3, 5, b3)
	_check(_eq_int(a3, b3), "3D deterministic: insertion order does not change indices")
	_check(
		_eq_float(_dists_3d(tied3, a3, center3), _brute_3d_nearest_dists(tied3, center3, 5)),
		"3D deterministic: still a correct nearest set",
	)

	# The base class is expected to diverge here. If this ever stops being true the
	# subclass has become redundant — worth knowing either way.
	var base_fwd: SpatialHash2D = SpatialHash2D.new(CELL)
	base_fwd.build(tied)
	var base_rev: SpatialHash2D = SpatialHash2D.new(CELL)
	for i: int in 12:
		base_rev.add(11 - i, tied[11 - i])
	var d: PackedInt32Array = []
	var e: PackedInt32Array = []
	base_fwd.query_nearest(tied, center, 5, d)
	base_rev.query_nearest(tied, center, 5, e)
	_check(
		not _eq_int(d, e),
		"base class ties still follow insertion order (subclass earns its keep)",
	)

	# The cases above tie WITHIN one cell and terminate at ring 0, so they never
	# reach the sparse-sweep fallback. The subclass claims its answer is independent
	# of which internal path ran, so pin that: points tied ACROSS distant cells with
	# a cell_size small enough that the ring walk gives up and sweeps instead.
	var far: PackedVector2Array = []
	far.resize(12)
	for i: int in 12:
		far[i] = Vector2(100.0, 0.0) if i % 2 == 0 else Vector2(-100.0, 0.0)
	var far_fwd: SpatialHash2DDeterministic = SpatialHash2DDeterministic.new(0.5)
	far_fwd.build(far)
	var far_rev: SpatialHash2DDeterministic = SpatialHash2DDeterministic.new(0.5)
	for i: int in 12:
		far_rev.add(11 - i, far[11 - i])
	var f: PackedInt32Array = []
	var g: PackedInt32Array = []
	far_fwd.query_nearest(far, Vector2.ZERO, 5, f)
	far_rev.query_nearest(far, Vector2.ZERO, 5, g)
	_check(_eq_int(f, g), "2D deterministic: cross-cell ties agree via the sweep fallback")
	_check(
		_eq_float(_dists_2d(far, f, Vector2.ZERO), _brute_2d_nearest_dists(far, Vector2.ZERO, 5)),
		"2D deterministic: sweep fallback still a correct nearest set",
	)

	var far3: PackedVector3Array = []
	far3.resize(12)
	for i: int in 12:
		far3[i] = Vector3(100.0, 0.0, 0.0) if i % 2 == 0 else Vector3(-100.0, 0.0, 0.0)
	var far3_fwd: SpatialHash3DDeterministic = SpatialHash3DDeterministic.new(0.5)
	far3_fwd.build(far3)
	var far3_rev: SpatialHash3DDeterministic = SpatialHash3DDeterministic.new(0.5)
	for i: int in 12:
		far3_rev.add(11 - i, far3[11 - i])
	var f3: PackedInt32Array = []
	var g3: PackedInt32Array = []
	far3_fwd.query_nearest(far3, Vector3.ZERO, 5, f3)
	far3_rev.query_nearest(far3, Vector3.ZERO, 5, g3)
	_check(_eq_int(f3, g3), "3D deterministic: cross-cell ties agree via the sweep fallback")
	_check(
		_eq_float(_dists_3d(far3, f3, Vector3.ZERO), _brute_3d_nearest_dists(far3, Vector3.ZERO, 5)),
		"3D deterministic: sweep fallback still a correct nearest set",
	)

	# Over a random cloud with no ties, both classes must agree exactly.
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0xBEEF
	var pos: PackedVector2Array = _random_2d(rng, N)
	var plain: SpatialHash2D = SpatialHash2D.new(CELL)
	var det: SpatialHash2DDeterministic = SpatialHash2DDeterministic.new(CELL)
	plain.build(pos)
	det.build(pos)
	for trial: int in TRIALS:
		var c2: Vector2 = Vector2(rng.randf_range(0.0, WORLD), rng.randf_range(0.0, WORLD))
		var k: int = rng.randi_range(1, 10)
		var p_out: PackedInt32Array = []
		var d_out: PackedInt32Array = []
		plain.query_nearest(pos, c2, k, p_out)
		det.query_nearest(pos, c2, k, d_out)
		_check(_eq_int(p_out, d_out), "untied cloud: deterministic matches base exactly (k=%d)" % k)


# Every distance ties, so the k-th cut is decided entirely by tie-breaking.
func _test_tied_distances() -> void:
	var dup: PackedVector2Array = []
	dup.resize(20)
	for i: int in 20:
		dup[i] = Vector2(5.0, 5.0)
	var grid: SpatialHash2D = SpatialHash2D.new(4.0)
	grid.build(dup)
	var out: PackedInt32Array = []
	_check(grid.query_nearest(dup, Vector2(5.0, 5.0), 7, out) == 7, "tied nearest honours k")
	_check(out.size() == 7, "tied nearest appends exactly k")


# build() and a run of add() calls must produce the same grid.
func _test_build_matches_incremental() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x7777
	var pos: PackedVector2Array = _random_2d(rng, N)
	var built: SpatialHash2D = SpatialHash2D.new(CELL)
	built.build(pos)
	var added: SpatialHash2D = SpatialHash2D.new(CELL)
	for i: int in pos.size():
		added.add(i, pos[i])
	_check(built.size() == added.size(), "build vs add: same size")
	_check(built.cell_count() == added.cell_count(), "build vs add: same occupied cells")
	for trial: int in TRIALS:
		var c: Vector2 = Vector2(rng.randf_range(0.0, WORLD), rng.randf_range(0.0, WORLD))
		var a: PackedInt32Array = []
		var b: PackedInt32Array = []
		built.query_radius(pos, c, RADIUS, a)
		added.query_radius(pos, c, RADIUS, b)
		_check(_eq_int(_sorted(a), _sorted(b)), "build vs add: same radius result")

# --- brute-force references --------------------------------------------------


func _brute_2d_radius(pos: PackedVector2Array, center: Vector2, radius: float) -> PackedInt32Array:
	var r2: float = radius * radius
	var out: PackedInt32Array = []
	for i: int in pos.size():
		if pos[i].distance_squared_to(center) <= r2:
			out.append(i)
	return _sorted(out)


func _brute_3d_radius(pos: PackedVector3Array, center: Vector3, radius: float) -> PackedInt32Array:
	var r2: float = radius * radius
	var out: PackedInt32Array = []
	for i: int in pos.size():
		if pos[i].distance_squared_to(center) <= r2:
			out.append(i)
	return _sorted(out)


func _brute_2d_nearest_dists(pos: PackedVector2Array, center: Vector2, k: int) -> PackedFloat32Array:
	var d2: PackedFloat32Array = []
	d2.resize(pos.size())
	for i: int in pos.size():
		d2[i] = pos[i].distance_squared_to(center)
	d2.sort()
	d2.resize(mini(k, d2.size()))
	return d2


func _brute_3d_nearest_dists(pos: PackedVector3Array, center: Vector3, k: int) -> PackedFloat32Array:
	var d2: PackedFloat32Array = []
	d2.resize(pos.size())
	for i: int in pos.size():
		d2[i] = pos[i].distance_squared_to(center)
	d2.sort()
	d2.resize(mini(k, d2.size()))
	return d2

# --- helpers -----------------------------------------------------------------


func _random_2d(rng: RandomNumberGenerator, n: int) -> PackedVector2Array:
	var pos: PackedVector2Array = []
	pos.resize(n)
	for i: int in n:
		pos[i] = Vector2(rng.randf_range(0.0, WORLD), rng.randf_range(0.0, WORLD))
	return pos


func _random_3d(rng: RandomNumberGenerator, n: int) -> PackedVector3Array:
	var pos: PackedVector3Array = []
	pos.resize(n)
	for i: int in n:
		pos[i] = Vector3(
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
		)
	return pos


func _dists_2d(pos: PackedVector2Array, idxs: PackedInt32Array, center: Vector2) -> PackedFloat32Array:
	var d2: PackedFloat32Array = []
	d2.resize(idxs.size())
	for i: int in idxs.size():
		d2[i] = pos[idxs[i]].distance_squared_to(center)
	d2.sort()
	return d2


func _dists_3d(pos: PackedVector3Array, idxs: PackedInt32Array, center: Vector3) -> PackedFloat32Array:
	var d2: PackedFloat32Array = []
	d2.resize(idxs.size())
	for i: int in idxs.size():
		d2[i] = pos[idxs[i]].distance_squared_to(center)
	d2.sort()
	return d2


func _sorted(a: PackedInt32Array) -> PackedInt32Array:
	var b: PackedInt32Array = a.duplicate()
	b.sort()
	return b


func _eq_int(a: PackedInt32Array, b: PackedInt32Array) -> bool:
	if a.size() != b.size():
		return false
	for i: int in a.size():
		if a[i] != b[i]:
			return false
	return true


func _eq_float(a: PackedFloat32Array, b: PackedFloat32Array) -> bool:
	if a.size() != b.size():
		return false
	for i: int in a.size():
		if absf(a[i] - b[i]) > 0.001:
			return false
	return true


func _has(a: PackedInt32Array, v: int) -> bool:
	return a.find(v) != -1
