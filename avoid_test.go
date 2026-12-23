package nav

import (
	"math"
	"math/rand/v2"
	"testing"
)

// The tests check the velocity solver against brute force: a grid of
// candidate velocities over the reachable set.

const avoidEps = 1e-9

func randPoint(r *rand.Rand, size float64) Point {
	return Point{(r.Float64()*2 - 1) * size, (r.Float64()*2 - 1) * size}
}

// inReach reports whether v is reachable, with rounding allowed.
func (r *reach) inReach(v Point) bool {
	return v.len() <= r.top+1e-9 && v.sub(r.now).len() <= r.change+1e-9
}

// samples calls f for a grid of reachable velocities, step apart.
func (r *reach) samples(step float64, f func(Point)) {
	n := int(math.Ceil(r.top / step))
	for i := -n; i <= n; i++ {
		for j := -n; j <= n; j++ {
			v := Point{float64(i) * step, float64(j) * step}
			if r.inReach(v) {
				f(v)
			}
		}
	}
}

func worstExcess(planes []halfPlane, v Point) float64 {
	w := math.Inf(-1)
	for _, h := range planes {
		w = max(w, h.excess(v))
	}
	return w
}

func finitePoint(p Point) bool {
	return !math.IsNaN(p.X) && !math.IsNaN(p.Z) && !math.IsInf(p.X, 0) && !math.IsInf(p.Z, 0)
}

// randomReach is a top speed with a velocity within it and an acceleration
// that may or may not reach past it.
func randomReach(r *rand.Rand) reach {
	top := .5 + r.Float64()*1.5
	now := randPoint(r, top)
	if l := now.len(); l > top {
		now = now.times(top * r.Float64() / l)
	}
	if r.IntN(8) == 0 {
		now = Point{}
	}
	return reach{top: top, now: now, change: .05 + r.Float64()*2*top}
}

// randomPlane is a half-plane with a unit direction whose line passes
// within size of the origin.
func randomPlane(r *rand.Rand, size float64) halfPlane {
	a := r.Float64() * 2 * math.Pi
	return halfPlane{at: randPoint(r, size), dir: Point{math.Cos(a), math.Sin(a)}}
}

func TestHalfPlaneExcess(t *testing.T) {
	h := halfPlane{at: Point{0, 1}, dir: Point{1, 0}}
	// The allowed side of a line along +X is +Z.
	for _, c := range []struct {
		v    Point
		want float64
	}{{Point{5, 3}, -2}, {Point{-5, 1}, 0}, {Point{0, -1}, 2}} {
		if got := h.excess(c.v); got != c.want {
			t.Errorf("excess(%v) = %v, want %v", c.v, got, c.want)
		}
	}
}

func TestReachToward(t *testing.T) {
	r := reach{top: 2, now: Point{1, 0}, change: .5}
	if got := r.toward(Point{1.2, .1}); got != (Point{1.2, .1}) {
		t.Errorf("a velocity within one step: %v", got)
	}
	if got := r.toward(Point{-1, 0}); got != (Point{.5, 0}) {
		t.Errorf("a velocity two steps back: %v", got)
	}
	// Whatever is asked within the top speed, the answer is reachable and
	// the closest reachable velocity.
	rng := rand.New(rand.NewPCG(1, 2))
	for range 200 {
		r := randomReach(rng)
		goal := randPoint(rng, r.top)
		if goal.len() > r.top {
			continue
		}
		got := r.toward(goal)
		if !r.inReach(got) {
			t.Fatalf("%+v toward %v = %v: out of reach", r, goal, got)
		}
		best := math.Inf(1)
		r.samples(r.top/60, func(v Point) { best = min(best, v.sub(goal).len()) })
		if d := got.sub(goal).len(); d > best+avoidEps {
			t.Fatalf("%+v toward %v = %v at %v; a sample is at %v", r, goal, got, d, best)
		}
	}
}

func TestReachExtreme(t *testing.T) {
	rng := rand.New(rand.NewPCG(3, 4))
	for range 400 {
		r := randomReach(rng)
		a := rng.Float64() * 2 * math.Pi
		d := Point{math.Cos(a), math.Sin(a)}
		got := r.extreme(d)
		if !finitePoint(got) || !r.inReach(got) {
			t.Fatalf("%+v extreme %v = %v: out of reach", r, d, got)
		}
		best := math.Inf(-1)
		step := r.top / 80
		r.samples(step, func(v Point) { best = max(best, v.dot(d)) })
		if got.dot(d) < best-avoidEps {
			t.Fatalf("%+v extreme %v = %v reaches %v; a sample reaches %v", r, d, got, got.dot(d), best)
		}
		if got.dot(d) > best+2*step {
			t.Fatalf("%+v extreme %v = %v reaches %v, past every sample (%v)", r, d, got, got.dot(d), best)
		}
	}
	// Standing still, the extreme is the smaller of a step and the top speed.
	if got := (&reach{top: 2, change: .5}).extreme(Point{0, 1}); got != (Point{0, .5}) {
		t.Errorf("standing still: %v", got)
	}
	if got := (&reach{top: .3, change: .5}).extreme(Point{0, -1}); got != (Point{0, -.3}) {
		t.Errorf("standing still, slow: %v", got)
	}
}

func TestSpan(t *testing.T) {
	h := halfPlane{at: Point{-5, 1}, dir: Point{1, 0}}
	lo, hi, ok := span(h, Point{}, 2)
	s3 := math.Sqrt(3)
	if !ok || math.Abs(lo-(5-s3)) > avoidEps || math.Abs(hi-(5+s3)) > avoidEps {
		t.Errorf("span = %v %v %v, want %v %v", lo, hi, ok, 5-s3, 5+s3)
	}
	if _, _, ok := span(h, Point{}, .99); ok {
		t.Error("a line that misses the circle has a span")
	}
	lo, hi, ok = span(h, Point{3, 1}, 0)
	if !ok || lo != 8 || hi != 8 {
		t.Errorf("a line through a point circle: %v %v %v", lo, hi, ok)
	}
}

// solve returns the reachable velocity closest to the goal within all the
// planes, or names a plane past which there is none.
func TestSolveMatchesBruteForce(t *testing.T) {
	rng := rand.New(rand.NewPCG(5, 6))
	solved, failed := 0, 0
	for range 300 {
		r := randomReach(rng)
		planes := make([]halfPlane, 1+rng.IntN(6))
		for i := range planes {
			planes[i] = randomPlane(rng, r.top)
		}
		goal := randPoint(rng, r.top)
		if goal.len() > r.top {
			goal = goal.times(r.top / goal.len())
		}
		v, n := solve(planes, &r, goal, false)
		if !finitePoint(v) {
			t.Fatalf("solve gave %v", v)
		}
		step := r.top / 100
		if n == len(planes) {
			solved++
			if !r.inReach(v) || worstExcess(planes, v) > avoidEps {
				t.Fatalf("solve gave %v: out of reach or outside a plane (%v)", v, worstExcess(planes, v))
			}
			best := math.Inf(1)
			r.samples(step, func(s Point) {
				if worstExcess(planes, s) <= 0 {
					best = min(best, s.sub(goal).len())
				}
			})
			if d := v.sub(goal).len(); d > best+avoidEps {
				t.Fatalf("solve gave %v at %v from the goal; a sample is at %v", v, d, best)
			}
			continue
		}
		failed++
		// The planes up to the one it failed at leave nothing reachable,
		// with margin for the sampling.
		r.samples(step, func(s Point) {
			if worstExcess(planes[:n+1], s) < -step {
				t.Fatalf("solve failed at plane %d of %d, but %v is clear of them all", n, len(planes), s)
			}
		})
		if n > 0 && worstExcess(planes[:n], v) > avoidEps {
			t.Fatalf("the best before the failure, %v, is outside a plane before it", v)
		}
	}
	if solved < 50 || failed < 50 {
		t.Fatalf("%d solved, %d failed: the cases do not cover both", solved, failed)
	}
}

// solve towards a direction returns the reachable velocity farthest along
// it.
func TestSolveFar(t *testing.T) {
	rng := rand.New(rand.NewPCG(7, 8))
	for range 200 {
		r := randomReach(rng)
		planes := make([]halfPlane, 1+rng.IntN(4))
		for i := range planes {
			planes[i] = randomPlane(rng, r.top/2)
		}
		a := rng.Float64() * 2 * math.Pi
		d := Point{math.Cos(a), math.Sin(a)}
		v, n := solve(planes, &r, d, true)
		if n < len(planes) {
			continue
		}
		if !r.inReach(v) || worstExcess(planes, v) > avoidEps {
			t.Fatalf("solve far gave %v outside", v)
		}
		best := math.Inf(-1)
		r.samples(r.top/100, func(s Point) {
			if worstExcess(planes, s) <= 0 {
				best = max(best, s.dot(d))
			}
		})
		if v.dot(d) < best-avoidEps {
			t.Fatalf("solve far gave %v, %v along; a sample reaches %v", v, v.dot(d), best)
		}
	}
}

// Parallel planes facing each other leave a band, or nothing.
func TestSolveParallelPlanes(t *testing.T) {
	r := reach{top: 2, change: 4}
	band := []halfPlane{
		{at: Point{0, -.5}, dir: Point{1, 0}}, // z >= -.5
		{at: Point{0, .5}, dir: Point{-1, 0}}, // z <= .5
	}
	if v, n := solve(band, &r, Point{0, 1.5}, false); n != 2 || math.Abs(v.Z-.5) > avoidEps || math.Abs(v.X) > avoidEps {
		t.Errorf("band: %v at %d", v, n)
	}
	none := []halfPlane{
		{at: Point{0, .5}, dir: Point{1, 0}},   // z >= .5
		{at: Point{0, -.5}, dir: Point{-1, 0}}, // z <= -.5
	}
	if _, n := solve(none, &r, Point{0, 1}, false); n != 1 {
		t.Errorf("disjoint planes failed at %d, want 1", n)
	}
	same := []halfPlane{
		{at: Point{0, .5}, dir: Point{1, 0}},
		{at: Point{3, .7}, dir: Point{1, 0}},
	}
	if v, n := solve(same, &r, Point{}, false); n != 2 || math.Abs(v.Z-.7) > avoidEps {
		t.Errorf("same-facing planes: %v at %d", v, n)
	}
}

// settle keeps the hard planes and spreads the excess over the others as
// evenly as any reachable velocity can.
func TestSettleMinimisesWorstExcess(t *testing.T) {
	rng := rand.New(rand.NewPCG(9, 10))
	settled := 0
	var work []halfPlane
	for range 400 {
		r := randomReach(rng)
		var planes []halfPlane
		// Hard planes that the current velocity keeps to.
		for range rng.IntN(3) {
			h := randomPlane(rng, r.top)
			if h.excess(r.now) > -.05 {
				continue
			}
			planes = append(planes, h)
		}
		hard := len(planes)
		// A crowd all around, some behind others in the same direction.
		for k := range 3 + rng.IntN(6) {
			if k > 0 && rng.IntN(4) == 0 {
				h := planes[len(planes)-1]
				h.at = h.at.plus(rng.Float64()*.3, Point{-h.dir.Z, h.dir.X})
				planes = append(planes, h)
				continue
			}
			a := rng.Float64() * 2 * math.Pi
			dir := Point{math.Cos(a), math.Sin(a)}
			planes = append(planes, halfPlane{at: Point{-dir.Z, dir.X}.times(.2 + rng.Float64()*r.top), dir: dir})
		}
		goal := randPoint(rng, r.top/2)
		v, failed := solve(planes, &r, goal, false)
		if failed == len(planes) || failed < hard {
			continue
		}
		settled++
		v, work = settle(planes, hard, failed, &r, v, work)
		if !finitePoint(v) || !r.inReach(v) {
			t.Fatalf("settle gave %v, out of reach", v)
		}
		if hard > 0 && worstExcess(planes[:hard], v) > 1e-7 {
			t.Fatalf("settle broke a hard plane by %v", worstExcess(planes[:hard], v))
		}
		step := r.top / 120
		best := math.Inf(1)
		r.samples(step, func(s Point) {
			if hard == 0 || worstExcess(planes[:hard], s) <= 0 {
				best = min(best, worstExcess(planes[hard:], s))
			}
		})
		if got := worstExcess(planes[hard:], v); got > best+1e-7 {
			t.Fatalf("settle gave %v with worst excess %v; a sample has %v", v, got, best)
		}
	}
	if settled < 50 {
		t.Fatalf("only %d crowds needed settling", settled)
	}
}

// Parallel planes that leave no band: settle splits the difference between
// the tightest ones on either side.
func TestSettleParallelPlanes(t *testing.T) {
	r := reach{top: 2, change: 4}
	planes := []halfPlane{
		{at: Point{0, .5}, dir: Point{1, 0}},   // z >= .5
		{at: Point{0, .5}, dir: Point{-1, 0}},  // z <= .5
		{at: Point{0, -.5}, dir: Point{-1, 0}}, // z <= -.5
		{at: Point{0, .8}, dir: Point{1, 0}},   // z >= .8
	}
	v, failed := solve(planes, &r, Point{}, false)
	if failed != 2 {
		t.Fatalf("solve failed at %d, want 2", failed)
	}
	v, _ = settle(planes, 0, failed, &r, v, nil)
	if math.Abs(v.Z-.15) > 1e-9 || math.Abs(worstExcess(planes, v)-.65) > 1e-9 || !r.inReach(v) {
		t.Fatalf("settle gave %v, worst excess %v; want z = .15, .65", v, worstExcess(planes, v))
	}
	// A hard plane is kept even where the others would rather not.
	v, failed = solve(planes, &r, Point{}, false)
	v, _ = settle(planes, 1, failed, &r, v, nil)
	if v.Z < .5-1e-9 {
		t.Fatalf("settle broke the hard plane: %v", v)
	}
}

// closest is the least distance over [0, horizon] between two agents gap
// apart that move apart at rel.
func closest(gap, rel Point, horizon float64) float64 {
	t := 0.
	if l := rel.dot(rel); l > 0 {
		t = min(max(gap.dot(rel)/l*-1, 0), horizon)
	}
	return gap.plus(t, rel).len()
}

// Two agents that each keep to their own plane stay clear for the horizon,
// or part within a step if they already touch: the promise of ORCA.
func TestAvoidKeepsAgentsApart(t *testing.T) {
	rng := rand.New(rand.NewPCG(11, 12))
	const dt = 1. / 60
	tested := [2]int{}
	for range 2000 {
		a, b := randPoint(rng, 2), randPoint(rng, 2)
		va, vb := randPoint(rng, 1.5), randPoint(rng, 1.5)
		radius := .1 + rng.Float64()
		horizon := .5 + rng.Float64()*3
		ha := avoid(a, va, b, vb, radius, horizon, dt, .5, true)
		hb := avoid(b, vb, a, va, radius, horizon, dt, .5, false)
		for _, h := range []halfPlane{ha, hb} {
			if !finitePoint(h.at) || !finitePoint(h.dir) || math.Abs(h.dir.len()-1) > 1e-9 {
				t.Fatalf("plane %+v", h)
			}
		}
		// Each agent picks a velocity on its side: the nearest to its own,
		// or one at random.
		for k := range 2 {
			pick := func(h halfPlane, v Point) Point {
				if e := h.excess(v); e > 0 {
					v = v.plus(e+1e-12, Point{-h.dir.Z, h.dir.X})
				}
				for k == 1 {
					if w := v.add(randPoint(rng, 3)); h.excess(w) <= 0 {
						return w
					}
				}
				return v
			}
			na, nb := pick(ha, va), pick(hb, vb)
			gap, rel := b.sub(a), nb.sub(na)
			if gap.len() <= radius {
				tested[1]++
				if d := gap.plus(dt, rel).len(); d < radius-1e-9 {
					t.Fatalf("touching at %v: %v apart after a step, want %v", gap.len(), d, radius)
				}
				continue
			}
			tested[0]++
			if d := closest(gap, rel, horizon); d < radius-1e-9 {
				t.Fatalf("%v apart: %v at the closest within %v s, want %v", gap.len(), d, horizon, radius)
			}
		}
	}
	if tested[0] < 1000 || tested[1] < 100 {
		t.Fatalf("cases: %v clear, %v touching", tested[0], tested[1])
	}
}

// An agent keeps its velocity when that does not lead into the other within
// the horizon, and must change it when it does.
func TestAvoidAllowsSafeVelocity(t *testing.T) {
	rng := rand.New(rand.NewPCG(13, 14))
	for range 2000 {
		a, b := randPoint(rng, 3), randPoint(rng, 3)
		va, vb := randPoint(rng, 1.5), randPoint(rng, 1.5)
		radius, horizon := .2+rng.Float64(), .5+rng.Float64()*3
		gap := b.sub(a)
		if gap.len() <= radius {
			continue
		}
		h := avoid(a, va, b, vb, radius, horizon, 1./60, .5, true)
		d := closest(gap, vb.sub(va), horizon)
		switch e := h.excess(va); {
		case d > radius+1e-6 && e > avoidEps:
			t.Fatalf("no collision (closest %v > %v), but its velocity is outside by %v", d, radius, e)
		case d < radius-1e-6 && e <= 0:
			t.Fatalf("collision (closest %v < %v), but its velocity is allowed (%v)", d, radius, e)
		}
	}
}

// Both agents see the same plane from either side, so they turn the same
// way around each other.
func TestAvoidIsReciprocal(t *testing.T) {
	rng := rand.New(rand.NewPCG(15, 16))
	for range 1000 {
		a, b := randPoint(rng, 2), randPoint(rng, 2)
		va, vb := randPoint(rng, 1.5), randPoint(rng, 1.5)
		radius, horizon := .1+rng.Float64(), .5+rng.Float64()*3
		ha := avoid(a, va, b, vb, radius, horizon, 1./60, .5, true)
		hb := avoid(b, vb, a, va, radius, horizon, 1./60, .5, false)
		if hb.dir != ha.dir.times(-1) {
			t.Fatalf("directions %v and %v are not opposite", ha.dir, hb.dir)
		}
		ua, ub := ha.at.sub(va), hb.at.sub(vb)
		if ua.add(ub).len() > 1e-12 {
			t.Fatalf("shares %v and %v are not opposite", ua, ub)
		}
	}
}

// Two agents on one spot with one velocity part opposite ways, as first
// says, and a zero radius is no special case.
func TestAvoidDegenerate(t *testing.T) {
	at, v := Point{1, 1}, Point{.3, 0}
	ha := avoid(at, v, at, v, .5, 2, .1, .5, true)
	hb := avoid(at, v, at, v, .5, 2, .1, .5, false)
	if ha.dir != hb.dir.times(-1) || ha.at.sub(v) != hb.at.sub(v).times(-1) {
		t.Fatalf("twins do not part: %+v and %+v", ha, hb)
	}
	// Either keeping to its plane, they are a radius apart after a step.
	na := ha.at
	nb := hb.at
	if d := nb.sub(na).times(.1).len(); math.Abs(d-.5) > 1e-9 {
		t.Fatalf("twins %v apart after a step, want .5", d)
	}
	for _, c := range []struct{ at, other Point }{{Point{}, Point{}}, {Point{}, Point{1, 0}}} {
		h := avoid(c.at, v, c.other, Point{}, 0, 2, .1, .5, true)
		if !finitePoint(h.at) || !finitePoint(h.dir) {
			t.Fatalf("zero radius at %v: %+v", c, h)
		}
	}
	// With share 1 one agent does all of it: the other keeps its velocity.
	rng := rand.New(rand.NewPCG(17, 18))
	for range 500 {
		a, b := randPoint(rng, 2), randPoint(rng, 2)
		va, vb := randPoint(rng, 1.5), randPoint(rng, 1.5)
		radius, horizon := .1+rng.Float64(), .5+rng.Float64()*3
		gap := b.sub(a)
		if gap.len() <= radius {
			continue
		}
		h := avoid(a, va, b, vb, radius, horizon, 1./60, 1, true)
		na := va
		if e := h.excess(va); e > 0 {
			na = va.plus(e+1e-12, Point{-h.dir.Z, h.dir.X})
		}
		if d := closest(gap, vb.sub(na), horizon); d < radius-1e-9 {
			t.Fatalf("share 1: %v at the closest, want %v", d, radius)
		}
	}
}

// BenchmarkAvoid is one agent's plan among 12 neighbours: their planes, the
// solve and, when too dense, the settle.
func BenchmarkAvoid(b *testing.B) {
	rng := rand.New(rand.NewPCG(19, 20))
	type agent struct{ at, v Point }
	var crowds [64][13]agent
	for i := range crowds {
		for j := range crowds[i] {
			crowds[i][j] = agent{randPoint(rng, 1.5), randPoint(rng, 1.4)}
		}
	}
	planes := make([]halfPlane, 0, 16)
	var work []halfPlane
	b.ReportAllocs()
	for i := 0; b.Loop(); i++ {
		c := &crowds[i%len(crowds)]
		me := c[0]
		planes = planes[:0]
		for _, o := range c[1:] {
			planes = append(planes, avoid(me.at, me.v, o.at, o.v, .6, 2, 1./60, .5, true))
		}
		r := reach{top: 1.4, now: me.v, change: .2}
		v, failed := solve(planes, &r, Point{1.4, 0}, false)
		if failed < len(planes) {
			_, work = settle(planes, 0, failed, &r, v, work)
		}
	}
}
