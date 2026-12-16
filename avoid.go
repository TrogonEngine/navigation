//god3:sim

package nav

import "math"

// halfPlane allows the velocities to the left of a directed line.
type halfPlane struct{ at, dir Point }

// excess is how far v lies on the wrong side.
func (h halfPlane) excess(v Point) float64 { return h.dir.det(h.at.sub(v)) }

// reach is the set of velocities an agent can have next: within its top
// speed and within one step of acceleration from now.
type reach struct {
	top    float64
	now    Point
	change float64
}

// toward returns the reachable velocity closest to v, if v is within the
// top speed. The way from now to v stays within it too.
func (r *reach) toward(v Point) Point {
	d := v.sub(r.now)
	if l := d.len(); l > r.change {
		return r.now.plus(r.change/l, d)
	}
	return v
}

// extreme returns the reachable velocity farthest along the unit vector d.
func (r *reach) extreme(d Point) Point {
	l := r.now.len()
	if l < parallel {
		return d.times(min(r.top, r.change))
	}
	if v := r.now.plus(r.change, d); v.len() <= r.top {
		return v
	}
	if v := d.times(r.top); v.sub(r.now).len() <= r.change {
		return v
	}
	// Where the two circles cross. They do, as neither disc's own extreme
	// lies in the other.
	u := r.now.times(1 / l)
	a := (float64(r.top*r.top) - float64(r.change*r.change) + float64(l*l)) / (2 * l)
	h := math.Sqrt(max(0, float64(r.top*r.top)-float64(a*a)))
	side := Point{-u.Z, u.X}
	if side.dot(d) < 0 {
		h = -h
	}
	return u.times(a).plus(h, side)
}

// span cuts a line to the part within a circle, as distances along it.
func span(h halfPlane, center Point, radius float64) (float64, float64, bool) {
	rel := h.at.sub(center)
	b := rel.dot(h.dir)
	q := float64(b*b) + float64(radius*radius) - rel.dot(rel)
	if q < 0 {
		return 0, 0, false
	}
	q = math.Sqrt(q)
	return -b - q, -b + q, true
}

const parallel = 1e-9

// onLine finds the best reachable velocity on line i within the planes
// before it: the closest to goal, or the farthest along it if far.
func onLine(planes []halfPlane, i int, r *reach, goal Point, far bool) (Point, bool) {
	h := planes[i]
	lo, hi, ok := span(h, Point{}, r.top)
	lo2, hi2, ok2 := span(h, r.now, r.change)
	if !ok || !ok2 {
		return Point{}, false
	}
	lo, hi = max(lo, lo2), min(hi, hi2)
	for _, o := range planes[:i] {
		denom := h.dir.det(o.dir)
		over := o.dir.det(h.at.sub(o.at))
		if math.Abs(denom) <= parallel {
			if over < 0 {
				return Point{}, false
			}
			continue
		}
		if t := over / denom; denom > 0 {
			hi = min(hi, t)
		} else {
			lo = max(lo, t)
		}
	}
	if lo > hi {
		return Point{}, false
	}
	var t float64
	if far {
		if t = lo; goal.dot(h.dir) > 0 {
			t = hi
		}
	} else {
		t = min(max(h.dir.dot(goal.sub(h.at)), lo), hi)
	}
	return h.at.plus(t, h.dir), true
}

// solve finds the best reachable velocity within all planes. It returns
// the index of the plane it failed at, with the best one before that.
func solve(planes []halfPlane, r *reach, goal Point, far bool) (Point, int) {
	v := r.toward(goal)
	if far {
		v = r.extreme(goal)
	}
	for i, h := range planes {
		if h.excess(v) <= 0 {
			continue
		}
		w, ok := onLine(planes, i, r, goal, far)
		if !ok {
			return v, i
		}
		v = w
	}
	return v, len(planes)
}

// settle handles a crowd too dense to satisfy. It keeps the first hard
// planes, the walls, and shares the least excess among the others.
func settle(planes []halfPlane, hard, failed int, r *reach, v Point, work []halfPlane) (Point, []halfPlane) {
	worst := 0.
	for i := failed; i < len(planes); i++ {
		h := planes[i]
		if h.excess(v) <= worst {
			continue
		}
		work = append(work[:0], planes[:min(hard, i)]...)
		for j := hard; j < i; j++ {
			o := planes[j]
			var m halfPlane
			if det := h.dir.det(o.dir); math.Abs(det) <= parallel {
				if h.dir.dot(o.dir) > 0 {
					continue
				}
				m.at = h.at.add(o.at).times(.5)
			} else {
				m.at = h.at.plus(o.dir.det(h.at.sub(o.at))/det, h.dir)
			}
			m.dir = o.dir.sub(h.dir)
			m.dir = m.dir.times(1 / m.dir.len())
			work = append(work, m)
		}
		if w, n := solve(work, r, Point{-h.dir.Z, h.dir.X}, true); n == len(work) {
			v = w
		}
		worst = h.excess(v)
	}
	return v, work
}

// avoid returns the velocities that keep one agent clear of another for
// horizon seconds, if the agent makes its share of the change. Both sides
// pick the same way around, and first breaks the tie of two agents on one
// spot (optimal reciprocal collision avoidance, van den Berg et al. 2011).
func avoid(at, v, otherAt, otherV Point, radius, horizon, dt, share float64, first bool) halfPlane {
	gap, rel := otherAt.sub(at), v.sub(otherV)
	var h halfPlane
	var u Point
	from, cap := rel.sub(gap.times(1/horizon)), radius/horizon
	dist2, radius2 := gap.dot(gap), float64(radius*radius)
	along := from.dot(gap)
	touching := dist2 <= radius2
	if touching {
		// Already touching: part within one step.
		from, cap = rel.sub(gap.times(1/dt)), radius/dt
	}
	if touching || along < 0 && float64(along*along) > float64(radius2*from.dot(from)) {
		l := from.len()
		n := Point{1, 0}
		if l > parallel {
			n = from.times(1 / l)
		} else if !first {
			n = Point{-1, 0}
		}
		h.dir = Point{n.Z, -n.X}
		u = n.times(cap - l)
	} else {
		leg := math.Sqrt(dist2 - radius2)
		if gap.det(from) > 0 {
			h.dir = Point{float64(gap.X*leg) - float64(gap.Z*radius), float64(gap.X*radius) + float64(gap.Z*leg)}
		} else {
			h.dir = Point{-float64(gap.X*leg) - float64(gap.Z*radius), float64(gap.X*radius) - float64(gap.Z*leg)}
		}
		h.dir = h.dir.times(1 / dist2)
		u = h.dir.times(rel.dot(h.dir)).sub(rel)
	}
	h.at = v.plus(share, u)
	return h
}
