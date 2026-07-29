class_name SpatialHash3DDeterministic
extends SpatialHash3D
## `SpatialHash3D` whose nearest-K answer depends only on WHAT is in the grid, not
## on HOW it got there. For lockstep netcode and replay verification — anywhere two
## machines hash the returned INDICES and must agree.
##
## The base class resolves ties in arbitrary order: among points at exactly equal
## distance, whichever the scan reached first wins. That order follows bucket order,
## which follows insertion history — so a grid filled by `build()` and a grid filled
## by `add()` in another order can return disjoint (equally correct) index sets for
## the same query. Distances match; identities do not.
##
## This subclass orders candidates by (distance, then index), a total order over
## distinct indices. The k returned are then a pure function of the point set and
## the query, independent of insertion order, of removals, and of whether the query
## took the shell walk or the sparse-sweep fallback.
##
## Costs 14-18% on `query_nearest` versus the base class (measured through the
## public API at N=20000, k=1/8/32) — the tie test sits in the rejection branch,
## which is the hot one. Use the base class unless you actually need cross-machine
## agreement on identities.
##
## What this does NOT give you:
##  - `query_radius` order. Its output follows bucket order, so it is a SET, not a
##    sequence. Sort it before hashing. Membership is already deterministic.
##  - A deterministic simulation. Positions must already be bit-identical on every
##    machine; that is the caller's problem and the harder half.
##  - Agreement across mismatched engine builds. `Vector3` is `real_t`, so a
##    double-precision build computes different distances than a single-precision
##    one. Clients must run matching builds — a lockstep constraint that predates
##    this addon.


# Total-order variant of the base scan: (distance, then index). Same structure as
# `SpatialHash3D._scan_cell` — see it for the invariants — with equal distances
# broken by the smaller index instead of by arrival.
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
	var worst: float = best_d2[best_d2.size() - 1] if full else 0.0
	var worst_i: int = best_i[best_i.size() - 1] if full else 0
	for idx: int in _cells[key]:
		var d2: float = positions[idx].distance_squared_to(center)
		if full and d2 >= worst:
			# Equal distance still loses unless the index is smaller — that is the
			# whole difference from the base class.
			if d2 > worst or idx > worst_i:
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
