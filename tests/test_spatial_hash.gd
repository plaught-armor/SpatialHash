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
		var center: Vector2 = Vector2(
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
		)
		out.clear()
		grid.query_radius(pos, center, RADIUS, out)
		var got: PackedInt32Array = _sorted(out)
		var want: PackedInt32Array = _brute_2d_radius(pos, center, RADIUS)
		_check(_eq_int(got, want), "2D radius trial matches brute (got %d want %d)" % [got.size(), want.size()])


func _test_2d_nearest() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = SEED ^ 0x1111
	var pos: PackedVector2Array = _random_2d(rng, N)
	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	grid.build(pos)
	var out: PackedInt32Array = []
	for trial: int in TRIALS:
		var center: Vector2 = Vector2(
			rng.randf_range(0.0, WORLD),
			rng.randf_range(0.0, WORLD),
		)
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
	_check(grid.query_radius(pos, Vector2.ZERO, RADIUS, out) == 0, "2D radius on empty examines 0 cells")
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
		_check(_eq_int(got, want), "3D radius trial matches brute (got %d want %d)" % [got.size(), want.size()])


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
