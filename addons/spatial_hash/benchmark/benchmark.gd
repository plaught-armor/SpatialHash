extends SceneTree
## Measures SpatialHash2D / SpatialHash3D radius queries against a brute-force
## O(N) scan over the same point cloud. Prints throughput and the speedup at a
## few population sizes. Run:
##   godot --headless --script addons/spatial_hash/benchmark/benchmark.gd
##
## The win grows with N: brute force is O(N) per query, the grid touches a fixed
## ~3x3 (2D) / ~3x3x3 (3D) box of cells regardless of N. Absolute numbers drift
## with build/hardware; the RATIO and its growth with N are the durable result.

const CELL: float = 8.0
const RADIUS: float = 10.0
const WORLD: float = 400.0
const QUERIES: int = 2000
var _sizes: PackedInt32Array = [1000, 5000, 20000]


func _initialize() -> void:
	print("=== SpatialHash2D — radius query vs brute force ===")
	for n: int in _sizes:
		_bench_2d(n)
	print("\n=== SpatialHash3D — radius query vs brute force ===")
	for n: int in _sizes:
		_bench_3d(n)
	quit(0)


func _bench_2d(n: int) -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = 99
	var pos: PackedVector2Array = []
	pos.resize(n)
	for i: int in n:
		pos[i] = Vector2(rng.randf() * WORLD, rng.randf() * WORLD)
	var centers: PackedVector2Array = []
	centers.resize(QUERIES)
	for q: int in QUERIES:
		centers[q] = Vector2(rng.randf() * WORLD, rng.randf() * WORLD)

	var grid: SpatialHash2D = SpatialHash2D.new(CELL)
	var out: PackedInt32Array = []

	var t0: int = Time.get_ticks_usec()
	grid.build(pos) # one rebuild per frame; the query loop below is that frame
	for q: int in QUERIES:
		out.clear()
		grid.query_radius(pos, centers[q], RADIUS, out)
	var grid_us: int = Time.get_ticks_usec() - t0

	var r2: float = RADIUS * RADIUS
	t0 = Time.get_ticks_usec()
	for q: int in QUERIES:
		out.clear()
		for i: int in n:
			if pos[i].distance_squared_to(centers[q]) <= r2:
				out.append(i)
	var brute_us: int = Time.get_ticks_usec() - t0
	_report(n, grid_us, brute_us)


func _bench_3d(n: int) -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = 99
	var pos: PackedVector3Array = []
	pos.resize(n)
	for i: int in n:
		pos[i] = Vector3(rng.randf() * WORLD, rng.randf() * WORLD, rng.randf() * WORLD)
	var centers: PackedVector3Array = []
	centers.resize(QUERIES)
	for q: int in QUERIES:
		centers[q] = Vector3(rng.randf() * WORLD, rng.randf() * WORLD, rng.randf() * WORLD)

	var grid: SpatialHash3D = SpatialHash3D.new(CELL)
	var out: PackedInt32Array = []

	var t0: int = Time.get_ticks_usec()
	grid.build(pos) # one rebuild per frame; the query loop below is that frame
	for q: int in QUERIES:
		out.clear()
		grid.query_radius(pos, centers[q], RADIUS, out)
	var grid_us: int = Time.get_ticks_usec() - t0

	var r2: float = RADIUS * RADIUS
	t0 = Time.get_ticks_usec()
	for q: int in QUERIES:
		out.clear()
		for i: int in n:
			if pos[i].distance_squared_to(centers[q]) <= r2:
				out.append(i)
	var brute_us: int = Time.get_ticks_usec() - t0
	_report(n, grid_us, brute_us)


func _report(n: int, grid_us: int, brute_us: int) -> void:
	var speedup: float = float(brute_us) / maxf(1.0, float(grid_us))
	print(
		(
				"N=%6d | grid(build+query) %7d us | brute %7d us | %5.1fx  (%d queries)"
				% [n, grid_us, brute_us, speedup, QUERIES]
		),
	)
