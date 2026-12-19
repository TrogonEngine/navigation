//god3:sim

package nav

import (
	"fmt"
	"slices"
)

// LevelID identifies a walkable surface within a streamed region.
type LevelID struct{ Region, Level string }

// LevelPoint locates a cell on a particular surface in world coordinates.
type LevelPoint struct {
	Surface LevelID
	Cell    Cell
}

// Access joins surfaces, even at identical horizontal cells. ClearanceCM
// is the least available headroom. StepCM is the largest individual step
// along the connection, not the total change in elevation. A lift has zero
// step. Cost is measured in plain ground steps, as for Link.
type Access struct {
	From, To            LevelPoint
	Kind                string
	Cost                float64
	ClearanceCM, StepCM int32
	TwoWay, Disabled    bool
}

// LevelQuery fixes the endpoints and walking profile for a plan. Use
// BakeTerrain with the same MaxStepCM for the grids on each surface.
type LevelQuery struct {
	Start, Goal         LevelPoint
	Profile             Profile
	HeightCM, MaxStepCM int32
	Limit               int // total new grid expansions per Find, default MaxExpansions
}

// LevelLeg walks a single surface, then takes the indexed access. The
// final leg always has Exit -1, including at an unloaded frontier.
type LevelLeg struct {
	Surface LevelID
	Path    Path
	Exit    int
}

// LevelRoute holds only reachable legs. Missing identifies the next
// surface to load when Reason is Unloaded.
type LevelRoute struct {
	Legs                       []LevelLeg
	Reason                     Reason
	Missing                    LevelID
	Cost                       float64
	Expanded, Searches, Reused int
}

type walkKey struct{ from, to LevelPoint }

// LevelPlan retains grid searches for one trip as rooms stream and doors
// change. Use from one goroutine. Routes are independent snapshots.
type LevelPlan struct {
	q     LevelQuery
	links []Access
	rooms map[LevelID]Room
	cache map[walkKey]Path
}

func (id LevelID) valid() bool { return id.Region != "" && id.Level != "" }

// NewLevelPlan copies the connections in tie-break order. All rooms
// initially count as unloaded.
func NewLevelPlan(q LevelQuery, links []Access) (*LevelPlan, error) {
	if !q.Start.Surface.valid() || !q.Goal.Surface.valid() || q.HeightCM <= 0 || q.MaxStepCM < 0 {
		return nil, fmt.Errorf("invalid levels or agent dimensions")
	}
	if q.Limit <= 0 {
		q.Limit = MaxExpansions
	}
	for i, l := range links {
		if !l.From.Surface.valid() || !l.To.Surface.valid() || l.From.Surface == l.To.Surface ||
			l.Kind == "" || !(l.Cost > 0 && l.Cost <= 1e6) || l.StepCM < 0 || l.ClearanceCM <= 0 {
			return nil, fmt.Errorf("invalid level access %d", i)
		}
	}
	return &LevelPlan{q, slices.Clone(links), make(map[LevelID]Room), make(map[walkKey]Path)}, nil
}

// SetRoom installs a new immutable grid, or unloads it for a zero Room.
// Only walks on this surface need to be recomputed.
func (p *LevelPlan) SetRoom(id LevelID, room Room) error {
	if !id.valid() || room.Grid.width != 0 && !room.contains(room.Origin) {
		return fmt.Errorf("invalid navigation room %v", id)
	}
	if room.Grid.width == 0 {
		delete(p.rooms, id)
	} else {
		p.rooms[id] = room
	}
	for k := range p.cache {
		if k.from.Surface == id {
			delete(p.cache, k)
		}
	}
	return nil
}

// SetAccess opens or closes a connection without changing its room paths.
func (p *LevelPlan) SetAccess(index int, open bool) error {
	if index < 0 || index >= len(p.links) {
		return fmt.Errorf("invalid access index %d", index)
	}
	p.links[index].Disabled = !open
	return nil
}

func (p *LevelPlan) usable(l Access) bool {
	return !l.Disabled && l.StepCM <= p.q.MaxStepCM && l.ClearanceCM >= p.q.HeightCM && p.q.Profile.takes(l.Kind)
}

// Work backwards through allowed connections. An unloaded dead end is
// not a useful frontier even when its door is nearest to the start.
func (p *LevelPlan) reachesGoal() map[LevelID]bool {
	reaches := map[LevelID]bool{p.q.Goal.Surface: true}
	for changed := true; changed; {
		changed = false
		for _, l := range p.links {
			if !p.usable(l) {
				continue
			}
			a, b := l.From.Surface, l.To.Surface
			if reaches[b] && !reaches[a] {
				reaches[a], changed = true, true
			}
			if l.TwoWay && reaches[a] && !reaches[b] {
				reaches[b], changed = true, true
			}
		}
	}
	return reaches
}

func (p *LevelPlan) walk(r *LevelRoute, from, to LevelPoint) Path {
	key := walkKey{from, to}
	if path, ok := p.cache[key]; ok {
		r.Reused++
		return path
	}
	room := p.rooms[from.Surface]
	if !room.contains(from.Cell) || !room.contains(to.Cell) {
		return Path{Partial: true, Failure: Failure{Reason: Unreachable}}
	}
	if r.Expanded >= p.q.Limit {
		return Path{Partial: true, Failure: Failure{Reason: Exhausted}}
	}
	path := room.world(room.Grid.Query(Query{
		Start: room.local(from.Cell), Goal: room.local(to.Cell), Profile: p.q.Profile, Limit: p.q.Limit - r.Expanded,
	}))
	r.Searches++
	r.Expanded += path.Expanded
	if path.Failure.Reason != Exhausted {
		p.cache[key] = path
	}
	return path
}

type arrival struct {
	at   LevelPoint
	cost float64
	prev int
	leg  LevelLeg
	done bool
}

// Find runs Dijkstra over the start and reachable landings. Each edge
// includes a grid walk and a crossing. A complete path takes precedence
// over a cheaper partial one ending before an unloaded surface.
func (p *LevelPlan) Find() LevelRoute {
	q := p.q
	if _, ok := p.rooms[q.Start.Surface]; !ok {
		return LevelRoute{Reason: Unloaded, Missing: q.Start.Surface}
	}
	reaches := p.reachesGoal()
	nodes := []arrival{{at: q.Start, prev: -1}}
	seen := map[LevelPoint]int{q.Start: 0}
	end := arrival{prev: -1}
	r := LevelRoute{Reason: Unreachable}
	consider := func(i int, path Path, missing LevelID) {
		n := nodes[i]
		cost := n.cost + path.Cost
		full := missing == (LevelID{})
		if end.prev >= 0 {
			previousFull := r.Reason == Complete
			if previousFull && !full || previousFull == full && cost >= end.cost {
				return
			}
		}
		end = arrival{prev: i, cost: cost, leg: LevelLeg{n.at.Surface, path, -1}}
		r.Reason, r.Missing = Unloaded, missing
		if full {
			r.Reason = Complete
		}
	}
	for {
		i := -1
		for j, n := range nodes {
			if !n.done && (i < 0 || n.cost < nodes[i].cost) {
				i = j
			}
		}
		if i < 0 || r.Reason == Complete && nodes[i].cost >= end.cost {
			break
		}
		nodes[i].done = true
		n := nodes[i]
		if n.at.Surface == q.Goal.Surface {
			path := p.walk(&r, n.at, q.Goal)
			if path.Failure.Reason == Exhausted {
				r.Reason, r.Missing = Exhausted, LevelID{}
				return r
			}
			if !path.Partial {
				consider(i, path, LevelID{})
				if path.Cost == 0 {
					break
				}
			}
		}
		for index, l := range p.links {
			if !p.usable(l) {
				continue
			}
			a, b := l.From, l.To
			if l.TwoWay && b.Surface == n.at.Surface {
				a, b = b, a
			}
			if a.Surface != n.at.Surface || !reaches[b.Surface] {
				continue
			}
			if j, ok := seen[b]; ok && nodes[j].done {
				continue
			}
			path := p.walk(&r, n.at, a)
			if path.Failure.Reason == Exhausted {
				r.Reason, r.Missing = Exhausted, LevelID{}
				return r
			}
			if path.Partial {
				continue
			}
			room, ok := p.rooms[b.Surface]
			if !ok {
				consider(i, path, b.Surface)
				continue
			}
			if !room.contains(b.Cell) || !room.Grid.Open(room.local(b.Cell)) {
				continue
			}
			cost := n.cost + path.Cost + float64(float64(Link{Cost: l.Cost}.fixed())/stepUnit)
			next := arrival{at: b, cost: cost, prev: i, leg: LevelLeg{a.Surface, path, index}}
			if j, ok := seen[b]; !ok {
				seen[b] = len(nodes)
				nodes = append(nodes, next)
			} else if cost < nodes[j].cost {
				nodes[j] = next
			}
		}
	}
	r.Cost = end.cost
	for n := end; n.prev >= 0; n = nodes[n.prev] {
		leg := n.leg
		leg.Path.Cells = slices.Clone(leg.Path.Cells)
		leg.Path.Hops = slices.Clone(leg.Path.Hops)
		r.Legs = append(r.Legs, leg)
	}
	slices.Reverse(r.Legs)
	return r
}
