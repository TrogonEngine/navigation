//god3:sim

package nav

import (
	"bytes"
	"fmt"
	"math"
	"math/bits"
	"slices"
	"uuid"
)

// AgentState is what an agent was doing after the last step.
type AgentState uint8

const (
	Idle    AgentState = iota // no route; gives way to others
	Moving                    // following its route
	Arrived                   // at the end, or packed around others who are
	AtLink                    // waits at a Hop for gameplay; see Agent.Resume
	Stuck                     // still trying, without progress for StuckAfter
)

// Agent is one member of a Crowd. The caller owns it, so saving and
// restoring agents saves and restores the whole simulation. Step writes
// Velocity, State, Next, Nearest and Stalled. Distances are in cells and
// times in seconds.
type Agent struct {
	ID       uuid.UUID // stable: it orders the agents and breaks ties
	Position Point     // the caller moves it, by Advance or by physics
	Velocity Point
	Radius   float64 // towards other agents only; walls carry the clearance of Bake
	MaxSpeed float64
	// Acceleration bounds braking too, so a low value means a long stop.
	Acceleration float64

	Route   Trail   // shared, never written
	Profile Profile // prices the way back when others push the agent off its route
	Next    int     // the waypoint ahead
	State   AgentState
	// Nearest is the least distance to the waypoint ahead so far, and
	// Stalled the time since it last improved.
	Nearest, Stalled float64
}

// unknown is Nearest before the first look. Unlike infinity it fits in JSON.
const unknown = math.MaxFloat64

// Follow starts a route from its first point.
func (a *Agent) Follow(t Trail) {
	a.Route, a.Next, a.Nearest, a.Stalled = t, 0, unknown, 0
	if a.State = Moving; len(t.Points) == 0 {
		a.State = Idle
	}
}

// Link returns the hop that an agent AtLink waits to take.
func (a *Agent) Link() (Hop, bool) {
	if a.State == AtLink {
		for _, h := range a.Route.Hops {
			if h.Step == a.Next {
				return h, true
			}
		}
	}
	return Hop{}, false
}

// Resume continues beyond a link, once gameplay has played its action and
// placed the agent at Route.Points[Next+1]. Otherwise it does nothing.
func (a *Agent) Resume() {
	if a.State == AtLink {
		a.State, a.Nearest, a.Stalled = Moving, unknown, 0
		a.Next++
	}
}

// Advance moves the agent along its velocity, for callers without physics.
func (a *Agent) Advance(dt float64) { a.Position = a.Position.plus(dt, a.Velocity) }

func (a *Agent) check() error {
	finite := func(v, least float64) bool { return v >= least && v <= 1e4 }
	switch {
	case !a.Position.valid():
		return fmt.Errorf("invalid position %v", a.Position)
	case !a.Velocity.valid():
		return fmt.Errorf("invalid velocity %v", a.Velocity)
	case !finite(a.Radius, 0):
		return fmt.Errorf("invalid radius %v", a.Radius)
	case !finite(a.MaxSpeed, 0):
		return fmt.Errorf("invalid max speed %v", a.MaxSpeed)
	case !finite(a.Acceleration, 1e-3):
		return fmt.Errorf("invalid acceleration %v", a.Acceleration)
	case a.State > Stuck:
		return fmt.Errorf("invalid state %d", a.State)
	case a.State != Idle && (a.Next < 0 || a.Next >= len(a.Route.Points)):
		return fmt.Errorf("waypoint %d of %d", a.Next, len(a.Route.Points))
	case math.IsNaN(a.Nearest) || math.IsNaN(a.Stalled):
		return fmt.Errorf("invalid progress %v, %v", a.Nearest, a.Stalled)
	}
	if a.State != Idle {
		for _, i := range [2]int{a.Next, len(a.Route.Points) - 1} {
			if p := a.Route.Points[i]; !p.valid() {
				return fmt.Errorf("invalid waypoint %d at %v", i, p)
			}
		}
	}
	return nil
}

// CrowdConfig tunes a Crowd. Zero fields take the defaults in brackets.
type CrowdConfig struct {
	Horizon    float64 // how far ahead agents avoid each other, in seconds [1.5]
	Neighbors  int     // how many of the nearest agents each one avoids [12]
	Tolerance  float64 // how near the last waypoint counts as there, in cells [0.05]
	StuckAfter float64 // seconds without progress before an agent is Stuck [2]
}

// Crowd steers agents along their routes around each other. It holds only
// scratch memory, so one Crowd may serve any set of agents in turn, but
// not from several goroutines at once.
type Crowd struct {
	cfg    CrowdConfig
	bodies []body
	order  []int32 // agent index of each body
	plans  []plan
	table  []int32 // spans of cells by hash
	cells  []int32
	size   float64 // of a hash cell
	reach  float64 // the largest radius and speed in the crowd
	speed  float64

	near         []neighbour
	planes, work []halfPlane
	way          search
}

// body is the part of an agent that others see, from before the step.
type body struct {
	at, v, goal           Point
	radius, speed, change float64
	left                  float64 // to the goal, as the crow flies
	key                   [2]int32
	arrived, fixed, bound bool // bound has a goal
}

type plan struct {
	v       Point
	next    int
	state   AgentState
	nearest float64
	stalled float64
}

type neighbour struct {
	dist2 float64
	body  int32
}

// NewCrowd returns a crowd ready to step.
func NewCrowd(cfg CrowdConfig) (*Crowd, error) {
	for _, f := range []struct {
		name  string
		value *float64
		def   float64
	}{{"horizon", &cfg.Horizon, 1.5}, {"tolerance", &cfg.Tolerance, .05}, {"stuck time", &cfg.StuckAfter, 2}} {
		if !(*f.value >= 0 && *f.value <= 1e3) {
			return nil, fmt.Errorf("crowd: invalid %s %v", f.name, *f.value)
		}
		if *f.value == 0 {
			*f.value = f.def
		}
	}
	if cfg.Neighbors < 0 || cfg.Neighbors > 1024 {
		return nil, fmt.Errorf("crowd: invalid neighbour count %d", cfg.Neighbors)
	}
	if cfg.Neighbors == 0 {
		cfg.Neighbors = 12
	}
	return &Crowd{cfg: cfg}, nil
}

// Step picks the velocity of every agent for the next dt seconds. The
// outcome for an agent depends on the set of agents, not on their order.
// Moving by that velocity never enters a blocked cell of the grid. An agent
// that stands in one, say under a closed door, heads for open ground.
// Nothing changes when Step returns an error.
func (c *Crowd) Step(g Grid, dt float64, agents []Agent) error {
	if !(dt >= 1e-6 && dt <= 1) {
		return fmt.Errorf("crowd: invalid step of %v seconds", dt)
	}
	for i := range agents {
		if err := agents[i].check(); err != nil {
			return fmt.Errorf("crowd: agent %v: %w", agents[i].ID, err)
		}
	}
	c.order = c.order[:0]
	for i := range agents {
		c.order = append(c.order, int32(i))
	}
	slices.SortFunc(c.order, func(a, b int32) int { return bytes.Compare(agents[a].ID[:], agents[b].ID[:]) })
	for i := 1; i < len(c.order); i++ {
		if id := agents[c.order[i]].ID; id == agents[c.order[i-1]].ID {
			return fmt.Errorf("crowd: two agents with ID %v", id)
		}
	}
	c.gather(dt, agents)
	c.plans = c.plans[:0]
	for i, k := range c.order {
		c.plans = append(c.plans, c.plan(&g, dt, int32(i), &agents[k]))
	}
	for i, k := range c.order {
		a, p := &agents[k], &c.plans[i]
		a.Velocity, a.Next, a.State, a.Nearest, a.Stalled = p.v, p.next, p.state, p.nearest, p.stalled
	}
	return nil
}

// gather copies the agents in ID order and files them by hash cell.
func (c *Crowd) gather(dt float64, agents []Agent) {
	c.bodies, c.reach, c.speed = c.bodies[:0], 0, 0
	for _, k := range c.order {
		a := &agents[k]
		b := body{
			at: a.Position, v: a.Velocity, radius: a.Radius, speed: a.MaxSpeed, change: float64(a.Acceleration * dt),
			arrived: a.State == Arrived, fixed: a.State == AtLink,
		}
		if l := b.v.len(); l > b.speed {
			b.v = b.v.times(b.speed / l)
		}
		if b.bound = a.State != Idle; b.bound {
			b.goal = a.Route.Points[len(a.Route.Points)-1]
			b.left = b.goal.sub(b.at).len()
		}
		c.reach, c.speed = max(c.reach, b.radius), max(c.speed, b.speed)
		c.bodies = append(c.bodies, b)
	}
	n := len(c.bodies)
	c.size = max(1, c.reach+float64(c.cfg.Horizon*c.speed))
	slots := 1 << bits.Len(uint(2*n))
	c.table = slices.Grow(c.table[:0], slots+1)[:slots+1]
	clear(c.table)
	c.cells = slices.Grow(c.cells[:0], n)[:n]
	for i := range c.bodies {
		b := &c.bodies[i]
		b.key = c.key(b.at)
		c.table[c.slot(b.key)]++
	}
	for i := 1; i <= slots; i++ {
		c.table[i] += c.table[i-1]
	}
	// Filling from the back leaves every span in ID order and its start in
	// the table.
	for i := n - 1; i >= 0; i-- {
		s := c.slot(c.bodies[i].key)
		c.table[s]--
		c.cells[c.table[s]] = int32(i)
	}
}

func (c *Crowd) key(p Point) [2]int32 {
	return [2]int32{int32(math.Floor(p.X / c.size)), int32(math.Floor(p.Z / c.size))}
}

func (c *Crowd) slot(k [2]int32) int {
	h := uint32(k[0])*0x9e3779b1 ^ uint32(k[1])*0x85ebca77
	h ^= h >> 15
	return int(h) & (len(c.table) - 2)
}

// plan decides the next step of one agent from what all others did last.
func (c *Crowd) plan(g *Grid, dt float64, i int32, a *Agent) plan {
	b := &c.bodies[i]
	p := plan{next: a.Next, state: a.State, nearest: a.Nearest, stalled: a.Stalled}
	if b.fixed {
		return p
	}
	c.meet(g, i)
	want := c.follow(g, dt, i, a, &p)
	if p.state == AtLink {
		return p
	}
	trapped := !g.Open(b.at.Cell())
	if trapped {
		want = Point{}
		if out, ok := g.nearestOpen(b.at); ok {
			d := out.sub(b.at)
			want = d.times(b.speed / max(d.len(), parallel))
		}
	}
	c.planes = c.planes[:0]
	if !trapped {
		c.walls(g, dt, b, want)
	}
	hard := len(c.planes)
	crowded := false
	for _, n := range c.near {
		o := &c.bodies[n.body]
		share := .5
		switch {
		case o.fixed || o.joins(b) && o.leads(b, n.body, i):
			share = 1
		case o.joins(b) && n.dist2 > float64((b.radius+o.radius)*(b.radius+o.radius)):
			continue // the other makes way
		}
		crowded = crowded || o.at.sub(b.at).dot(want) > 0 && !o.joins(b)
		c.planes = append(c.planes, avoid(b.at, b.v, o.at, o.v, b.radius+o.radius, c.cfg.Horizon, dt, share, i < n.body))
	}
	if crowded {
		want = sidestep(want, a.ID, b.speed)
	}
	r := reach{top: b.speed, now: b.v, change: b.change}
	v, failed := solve(c.planes, &r, want, false)
	if failed < len(c.planes) {
		v, c.work = settle(c.planes, hard, failed, &r, v, c.work)
	}
	// Planes far from the origin round coarsely, so check the limits again.
	p.v = r.toward(v)
	if l := p.v.len(); l > b.speed {
		p.v = p.v.times(b.speed / l)
	}
	if !trapped {
		p.v = g.slide(b.at, p.v, dt)
	}
	return p
}

// sidestep leans a little to one side, always the same, so that agents who
// meet head-on do not stop and stare. The ID decides how much, which also
// parts those who arrive in perfect symmetry.
func sidestep(v Point, id uuid.UUID, top float64) Point {
	h := uint32(2166136261)
	for _, b := range id {
		h = (h ^ uint32(b)) * 16777619
	}
	lean := .05 + float64(.05*float64(h>>16)/65536)
	v = v.plus(lean, Point{-v.Z, v.X})
	if l := v.len(); l > top {
		v = v.times(top / l)
	}
	return v
}

// meet lists the nearest agents in sight, by distance and then ID.
func (c *Crowd) meet(g *Grid, i int32) {
	b := &c.bodies[i]
	c.near = c.near[:0]
	far := b.radius + c.reach + float64(c.cfg.Horizon*(b.speed+c.speed))
	lo, hi := c.key(b.at.sub(Point{far, far})), c.key(b.at.add(Point{far, far}))
	for z := lo[1]; z <= hi[1]; z++ {
		for x := lo[0]; x <= hi[0]; x++ {
			key := [2]int32{x, z}
			s := c.slot(key)
			for _, j := range c.cells[c.table[s]:c.table[s+1]] {
				o := &c.bodies[j]
				if j == i || o.key != key {
					continue
				}
				gap := o.at.sub(b.at)
				if d := gap.dot(gap); d < float64(far*far) {
					c.near = append(c.near, neighbour{d, j})
				}
			}
		}
	}
	// Sight costs more than distance, so test it from the nearest one on.
	n := 0
	for k := 0; k < len(c.near) && n < c.cfg.Neighbors; k++ {
		least := k
		for j := k + 1; j < len(c.near); j++ {
			if c.near[j].before(c.near[least]) {
				least = j
			}
		}
		c.near[k], c.near[least] = c.near[least], c.near[k]
		if o := c.near[k]; g.ClearLine(b.at, c.bodies[o.body].at) {
			c.near[n] = o
			n++
		}
	}
	c.near = c.near[:n]
}

// Bodies are in ID order, so their index breaks ties by ID.
func (n neighbour) before(o neighbour) bool {
	return n.dist2 < o.dist2 || n.dist2 == o.dist2 && n.body < o.body
}

// Waypoints are centres, so turning this close to one never clips the
// corner of a cell the route goes around.
const turnIn = .5

// follow tracks the route and returns the velocity towards it.
func (c *Crowd) follow(g *Grid, dt float64, i int32, a *Agent, p *plan) Point {
	if p.state != Moving && p.state != Stuck {
		return Point{}
	}
	b, points := &c.bodies[i], a.Route.Points
	last := len(points) - 1
	hop := func() bool {
		for _, h := range a.Route.Hops {
			if h.Step == p.next {
				return true
			}
		}
		return false
	}
	for p.next < last && !hop() {
		at, after := points[p.next], points[p.next+1]
		away := b.at.sub(at)
		if !after.valid() || away.len() > turnIn && away.dot(after.sub(at)) <= 0 || !g.ClearLine(b.at, after) {
			break
		}
		p.next++
		p.nearest, p.stalled = unknown, 0
	}
	target := points[p.next]
	d := target.sub(b.at)
	l := d.len()
	stop := p.next == last || hop()
	room, there := 0., false
	if p.next == last {
		room, there = c.queue(i, b, l)
	}
	if stop && (l <= c.cfg.Tolerance || there) {
		p.nearest, p.stalled = l, 0
		if p.state = Arrived; p.next < last {
			p.state = AtLink
		}
		return Point{}
	}
	left := l
	if !g.ClearLine(b.at, target) {
		// Others pushed it off the route, around a corner.
		if via, rest, ok := c.detour(g, b.at, target, a.Profile); ok {
			d = via.sub(b.at)
			l = max(d.len(), parallel)
			left, stop = l+rest, false
		}
	}
	if left < p.nearest-min(.1, p.nearest/4) {
		p.nearest, p.stalled = left, 0
	} else {
		p.stalled += dt
	}
	if p.state = Moving; p.stalled >= c.cfg.StuckAfter {
		p.state = Stuck
	}
	if l < parallel {
		return Point{}
	}
	speed := b.speed
	if stop {
		speed = min(speed, brake(l-room, b.change, dt))
	}
	return d.times(speed / l)
}

// detour finds the way back to a waypoint out of sight, on foot: the first
// bend and what remains from there. It only looks nearby. Beyond that the
// agent gets Stuck, and the caller had better search again.
func (c *Crowd) detour(g *Grid, at, target Point, p Profile) (Point, float64, bool) {
	s := &c.way
	defer func() { s.g, s.q = Grid{}, Query{} }()
	s.begin(*g, Query{Start: at.Cell(), Goal: target.Cell(), Profile: p, Limit: 256}, true)
	for !s.over {
		s.run(math.MaxInt)
	}
	if s.path.Partial {
		return Point{}, 0, false
	}
	bend := len(s.route) - 1
	for bend > 0 && g.ClearLine(at, g.cell(s.route[bend-1]).Center()) {
		bend--
	}
	v, _ := s.get(s.route[bend])
	return g.cell(s.route[bend]).Center(), s.path.Cost - float64(v.cost)/stepUnit, true
}

// queue looks at the agents in sight with the same goal. Those closer to
// it, or as close with a lower ID, come first and fill a disc around it, so
// room is how far from the goal the next one fits. Pushing on would only
// circle it. There reports that this is as far as the agent gets, as
// others have arrived.
func (c *Crowd) queue(i int32, b *body, left float64) (room float64, there bool) {
	area := 0.
	some, touching := false, false
	for _, n := range c.near {
		o := &c.bodies[n.body]
		if !o.joins(b) {
			continue
		}
		if o.leads(b, n.body, i) {
			area += float64(o.radius * o.radius)
		}
		some = some || o.arrived
		touching = touching || o.arrived && math.Sqrt(n.dist2) < float64(1.2*(b.radius+o.radius))
	}
	if area > 0 {
		room = b.radius + math.Sqrt(area/packing)
	}
	return room, touching || some && left <= room+c.cfg.Tolerance
}

// joins reports whether two agents cannot both stand on their goals.
func (b *body) joins(o *body) bool {
	return b.bound && o.bound && b.goal.sub(o.goal).len() < b.radius+o.radius
}

// leads reports whether body i comes before body j at a shared goal.
func (b *body) leads(o *body, i, j int32) bool {
	return b.left < o.left || b.left == o.left && i < j
}

// packing is the share of the ground that agents cover in a tight pack.
const packing = .8

// brake returns the highest speed that still stops within a distance, with
// change the most that speed can drop per step.
func brake(dist, change, dt float64) float64 {
	a := change / dt
	return float64(a * (math.Sqrt(float64(dt*dt)+float64(2*max(dist, 0))/a) - dt))
}

// skin is the distance agents keep from blocked cells, so that rounding
// cannot carry them in.
const skin = .01

// walls bounds the velocity so that the agent can still stop before every
// blocked cell nearby. Each bound is along one axis, which keeps the speed
// along a wall free.
func (c *Crowd) walls(g *Grid, dt float64, b *body, want Point) {
	// Braking on both axes at once shares the acceleration.
	change := b.change * .7
	fast := min(b.speed, b.v.len()+b.change)
	far := min(skin+float64(fast*dt)+float64(fast*fast)*dt/(2*change), 16)
	lo := Point{b.at.X - far, b.at.Z - far}.Cell()
	hi := Point{b.at.X + far, b.at.Z + far}.Cell()
	own := b.at.Cell()
	const none = math.MaxFloat64
	limit := [4]float64{none, none, none, none} // towards +X, -X, +Z, -Z
	for z := lo.Z; z <= hi.Z; z++ {
		for x := lo.X; x <= hi.X; x++ {
			if g.Open(Cell{x, z}) {
				continue
			}
			// Per axis: the side the cell is on, the speed allowed and how
			// far the current and the wanted velocity exceed it.
			var allow, now, next [2]float64
			var side [2]int
			for k, axis := range [2]struct {
				cell, own    int
				at, v, wants float64
			}{{x, own.X, b.at.X, b.v.X, want.X}, {z, own.Z, b.at.Z, b.v.Z, want.Z}} {
				side[k] = sign(axis.cell - axis.own)
				s := float64(side[k])
				gap := float64((float64(axis.cell)-axis.at)*s) - .5 - skin
				allow[k] = brake(gap, change, dt)
				now[k] = max(0, float64(axis.v*s)-allow[k])
				next[k] = max(0, float64(axis.wants*s)-allow[k])
			}
			k := 0
			if side[0] == 0 {
				k = 1
			} else if side[1] != 0 {
				// A corner. The cells beside it bound it already if blocked.
				if !g.Open(Cell{x - side[0], z}) || !g.Open(Cell{x, z - side[1]}) {
					continue
				}
				// Staying clear on either axis will do: take the easier one.
				if now[1] < now[0] || now[1] == now[0] && (next[1] < next[0] || next[1] == next[0] && allow[1] > allow[0]) {
					k = 1
				}
			}
			j := 2 * k
			if side[k] < 0 {
				j++
			}
			limit[j] = min(limit[j], allow[k])
		}
	}
	for j, h := range [4]halfPlane{{dir: Point{0, 1}}, {dir: Point{0, -1}}, {dir: Point{-1, 0}}, {dir: Point{1, 0}}} {
		if limit[j] < b.speed {
			h.at = [4]Point{{limit[j], 0}, {-limit[j], 0}, {0, limit[j]}, {0, -limit[j]}}[j]
			c.planes = append(c.planes, h)
		}
	}
}

func sign(n int) int { return min(max(n, -1), 1) }

// slide is the last word on walls: it drops the part of a move that would
// enter a blocked cell after all.
func (g *Grid) slide(at, v Point, dt float64) Point {
	if g.ClearLine(at, at.plus(dt, v)) {
		return v
	}
	x, z := Point{X: v.X}, Point{Z: v.Z}
	if math.Abs(v.Z) > math.Abs(v.X) {
		x, z = z, x
	}
	if g.ClearLine(at, at.plus(dt, x)) {
		return x
	}
	if g.ClearLine(at, at.plus(dt, z)) {
		return z
	}
	return Point{}
}

// nearestOpen finds open ground within a few cells of a blocked one.
func (g *Grid) nearestOpen(p Point) (Point, bool) {
	const rings = 8
	own := p.Cell()
	best, found := Point{}, false
	least := math.Inf(1)
	for z := own.Z - rings; z <= own.Z+rings; z++ {
		for x := own.X - rings; x <= own.X+rings; x++ {
			c := Cell{x, z}
			if !g.Open(c) {
				continue
			}
			d := c.Center().sub(p)
			if l := d.dot(d); l < least {
				best, least, found = c.Center(), l, true
			}
		}
	}
	return best, found
}
