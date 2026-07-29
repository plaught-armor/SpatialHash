extends Node2D
## Visual demo of SpatialHash2D. A cloud of points drifts each frame; the grid is
## rebuilt (the canonical per-frame mode) and every point within QUERY_RADIUS of
## the mouse is highlighted. Move the mouse; watch only the local neighborhood
## light up while the rest stay dim — that is the "do less" win, drawn.
##
## Run this scene (it is the project's main scene) with the mouse over the window.

const COUNT: int = 400
const CELL: float = 40.0
const QUERY_RADIUS: float = 90.0
const DRIFT: float = 20.0 # world units / second

var _pos: PackedVector2Array = []
var _vel: PackedVector2Array = []
var _hash: SpatialHash2D = SpatialHash2D.new(CELL)
var _near: PackedInt32Array = [] # reused query buffer, never reallocated
var _bounds: Vector2 = Vector2(960, 640)
var _mouse: Vector2 = Vector2.ZERO # sampled once per frame, read by _draw


func _ready() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = 12345
	_pos.resize(COUNT)
	_vel.resize(COUNT)
	for i: int in COUNT:
		_pos[i] = Vector2(rng.randf() * _bounds.x, rng.randf() * _bounds.y)
		_vel[i] = Vector2(rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0)) * DRIFT


func _process(delta: float) -> void:
	for i: int in COUNT: # drift + wrap at the window edges
		var p: Vector2 = _pos[i] + _vel[i] * delta
		p.x = wrapf(p.x, 0.0, _bounds.x)
		p.y = wrapf(p.y, 0.0, _bounds.y)
		_pos[i] = p
	_mouse = get_global_mouse_position()
	_hash.build(_pos) # rebuild-per-frame: most points moved this frame
	_near.clear()
	_hash.query_radius(_pos, _mouse, QUERY_RADIUS, _near)
	queue_redraw()


func _draw() -> void:
	for i: int in COUNT:
		draw_circle(_pos[i], 2.0, Color(0.3, 0.3, 0.4))
	draw_arc(_mouse, QUERY_RADIUS, 0.0, TAU, 48, Color(0.4, 0.8, 1.0, 0.6), 1.5)
	for idx: int in _near:
		draw_circle(_pos[idx], 3.5, Color(0.4, 1.0, 0.6))
	draw_string(
		ThemeDB.fallback_font,
		Vector2(12, 24),
		"points: %d   in radius: %d   cells: %d" % [COUNT, _near.size(), _hash.cell_count()],
	)
