//god3:sim

package nav

import (
	"fmt"
	"math"
)

// PedestrianTrail plans a walk on plain ground. A straight, one-cell-wide
// section between wider rooms gets a waiting point on each approach, off
// the centre line so an agent coming out can pass the queue. Other stretches
// use Smooth. The grid should already include clearance for ordinary walks.
// Use Smooth directly for links and weighted area profiles.
func (g Grid) PedestrianTrail(path Path, from, to Point, radius float64) (Trail, error) {
	if !(radius > 0 && radius <= .5-gateTolerance) || len(path.Hops) != 0 || path.Partial {
		return Trail{}, fmt.Errorf("pedestrian trail needs a complete walking path and a radius in (0, 0.45]")
	}
	cells := path.Cells
	if len(cells) == 0 || !from.valid() || !to.valid() || from.Cell() != cells[0] || to.Cell() != cells[len(cells)-1] {
		return Trail{}, fmt.Errorf("pedestrian trail has invalid endpoints")
	}
	// Find has already removed most waypoints, including the mouths.
	if !g.Open(cells[0]) {
		return Trail{}, fmt.Errorf("blocked start")
	}
	cells = []Cell{cells[0]}
	for i, next := range path.Cells[1:] {
		if !g.Open(next) || !g.traceCells(path.Cells[i], next, &cells) {
			return Trail{}, fmt.Errorf("blocked walk to %v", next)
		}
	}
	var route Trail
	start := 0
	connect := func(end int, destination Point) ([]Point, error) {
		a := from
		if start > 0 {
			a = cells[start].Center()
		}
		part, err := g.Smooth(Path{Cells: cells[start : end+1]}, Profile{}, a, destination)
		if err != nil {
			return nil, err
		}
		if start == 0 {
			return part.Points, nil
		}
		if len(part.Points) > 1 && g.ClearLine(from, part.Points[1]) {
			part.Points[0] = from
			return part.Points, nil
		}
		return append([]Point{from}, part.Points...), nil
	}
	// Each crossing replaces the straight segment between the two mouth
	// cells. Preserve the connecting route even when it turns in the room.
	for i := 1; i+1 < len(cells); i++ {
		entry := cells[i-1]
		d := Cell{cells[i].X - entry.X, cells[i].Z - entry.Z}
		if abs(d.X)+abs(d.Z) != 1 {
			continue
		}
		shift := func(p Cell, forward, side int) Cell {
			return Cell{p.X + forward*d.X - side*d.Z, p.Z + forward*d.Z + side*d.X}
		}
		narrow := func(p Cell) bool { return !g.Open(shift(p, 0, 1)) && !g.Open(shift(p, 0, -1)) }
		if !narrow(cells[i]) || narrow(entry) {
			continue
		}
		j := i
		for j < len(cells) && cells[j] == shift(entry, j-i+1, 0) && narrow(cells[j]) {
			if !g.Open(cells[j]) {
				return Trail{}, fmt.Errorf("closed passage at %v", cells[j])
			}
			j++
		}
		if j == len(cells) || cells[j] != shift(entry, j-i+1, 0) || narrow(cells[j]) {
			continue
		}
		exit := cells[j]
		// Berths are diagonal to the centre of each mouth. Check all
		// four cells of the turn, in both travel directions.
		room := func(p Cell, sign int) bool {
			for _, k := range []int{0, sign} {
				for side := -1; side <= 1; side++ {
					if !g.Open(shift(p, k, side)) {
						return false
					}
				}
			}
			return true
		}
		if i-1 <= start || j >= len(cells)-1 || !room(entry, -1) || !room(exit, 1) {
			continue
		}
		wait, leave := shift(entry, -1, 1).Center(), shift(exit, 1, 1).Center()
		// Stop smoothing at the waiting bay. A direct approach avoids
		// walking into the exit lane just to double back to the queue.
		part, err := connect(i-1, entry.Center())
		if err != nil {
			return Trail{}, err
		}
		for len(part) > 1 && g.ClearLine(part[len(part)-2], wait) {
			part = part[:len(part)-1]
		}
		route.Points = append(route.Points, part...)
		route.SingleFile = append(route.SingleFile, len(route.Points))
		route.Points = append(route.Points, wait, entry.Center(), exit.Center())
		from, start = leave, j
		i = j
	}
	if start == 0 {
		return g.Smooth(path, Profile{}, from, to)
	}
	tail, err := connect(len(cells)-1, to)
	if err != nil {
		return Trail{}, err
	}
	route.Points = append(route.Points, tail...)
	return route, nil
}

// A gate is scratch space for one step. Previous steps are represented by
// Agent.Next and Waiting alone, so a restore or input permutation is safe.
type gate struct {
	lo, hi  Point
	blocked bool
	flow    int
	batch   uint8
	last    int
	heads   [2]int
	waits   [2]float64
}

// A group already crossing may take another follower. At handover an
// opposing queue takes its turn. Otherwise admit the longest wait and
// resolve equal waits by stable ID (the index in Crowd.bodies).
func (q gate) direction() int {
	switch {
	case q.batch > 0:
		return q.flow
	case q.heads[0] < 0:
		return 1
	case q.heads[1] < 0:
		return 0
	case q.last >= 0:
		return 1 - q.last
	case q.waits[1] > q.waits[0] || q.waits[1] == q.waits[0] && q.heads[1] < q.heads[0]:
		return 1
	default:
		return 0
	}
}

func (c *Crowd) admit(g *Grid, agents []Agent) {
	c.gates = c.gates[:0]
	for i, k := range c.order {
		a, b := &agents[k], &c.bodies[i]
		b.gate = -1
		if a.State != Moving && a.State != Stuck {
			continue
		}
		for _, q := range a.Route.SingleFile {
			if a.Next > q+2 {
				continue
			}
			b.gate = q
			if a.Next < q {
				break
			}
			row := a.Route.Points[q : q+4]
			lo, hi := row[1], row[2]
			side := 0
			if lo.X > hi.X || lo.Z > hi.Z {
				lo, hi, side = hi, lo, 1
			}
			n := 0
			for n < len(c.gates) && (c.gates[n].lo != lo || c.gates[n].hi != hi) {
				n++
			}
			if n == len(c.gates) {
				c.gates = append(c.gates, gate{lo: lo, hi: hi, last: -1, heads: [2]int{-1, -1}})
			}
			line := &c.gates[n]
			if a.Next > q {
				// Keep the current direction until the tail clears the mouth.
				b.batch = max(1, a.Batch)
				if a.Next == q+2 && b.at.sub(row[2]).len() <= gateTolerance && g.ClearLine(b.at, row[3]) {
					line.last = side
				} else {
					line.flow = side
					line.batch = max(line.batch, b.batch)
					if a.Next == q+1 || b.at.sub(row[1]).len() < 1 {
						line.blocked = true
					}
				}
			} else if b.at.sub(row[0]).len() <= .28 && b.speed > 0 && (line.heads[side] < 0 || a.Waiting > line.waits[side]) {
				line.heads[side], line.waits[side] = i, a.Waiting
			}
			break
		}
	}
	for _, q := range c.gates {
		if q.blocked || q.batch >= batchLimit || !g.ClearLine(q.lo, q.hi) {
			continue
		}
		side := q.direction()
		if i := q.heads[side]; i >= 0 {
			// A fixed or unqueued body may already occupy the throat.
			clear := true
			for j, o := range c.bodies {
				if i == j {
					continue
				}
				nearest := Point{min(max(o.at.X, q.lo.X), q.hi.X), min(max(o.at.Z, q.lo.Z), q.hi.Z)}
				if nearest.sub(o.at).len() < o.radius+c.bodies[i].radius && (o.fixed || o.gate < 0) {
					clear = false
					break
				}
			}
			c.bodies[i].admit = clear
			c.bodies[i].batch = q.batch + 1
		}
	}
}

// behind chooses a local holding point without cutting across a wall.
func (c *Crowd) behind(g *Grid, i int32, a *Agent) (Point, bool) {
	b := &c.bodies[i]
	q := b.gate
	wait := a.Route.Points[q]
	along := a.Route.Points[q+2].sub(a.Route.Points[q+1])
	along = along.times(1 / along.len())
	here := wait.sub(b.at).dot(along)
	var back float64
	for _, n := range c.near {
		o := &c.bodies[n.body]
		// A person just admitted is still in the queue until clear
		// of the bay. Advancing the line too soon boxes them in.
		if o.gate < 0 || (o.ahead != wait && o.ahead != a.Route.Points[q+1]) {
			continue
		}
		gap := wait.sub(o.at).dot(along)
		if gap < here || gap == here && n.body < i {
			back = max(back, gap+o.radius+b.radius+.12)
		}
	}
	if back <= 0 {
		return Point{}, false
	}
	target := wait.plus(-back, along)
	if !g.ClearLine(b.at, target) {
		return Point{}, false
	}
	return target, true
}

const (
	gateTolerance = .05 // leave space for turning inside a one-cell opening
	batchLimit    = 4
)

func (b *body) crossing(next int) bool {
	return b.gate >= 0 && next > b.gate && next <= b.gate+2
}

func (a *Agent) checkGates() error {
	if !(a.Waiting >= 0 && a.Waiting <= math.MaxFloat64) || a.Batch > batchLimit {
		return fmt.Errorf("invalid queue state")
	}
	prev := -4
	for _, q := range a.Route.SingleFile {
		if q < prev+4 || q > len(a.Route.Points)-4 || a.Radius > .5-gateTolerance || a.Radius <= 0 {
			return fmt.Errorf("invalid single-file passage at %d", q)
		}
		for _, p := range a.Route.Points[q : q+4] {
			if !p.valid() {
				return fmt.Errorf("invalid passage point")
			}
		}
		lo, hi := a.Route.Points[q+1], a.Route.Points[q+2]
		if (lo.X == hi.X) == (lo.Z == hi.Z) || lo.Cell().Center() != lo || hi.Cell().Center() != hi || len(a.Route.Hops) > 0 {
			return fmt.Errorf("invalid passage axis at %d", q)
		}
		prev = q
	}
	return nil
}
