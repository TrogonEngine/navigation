package nav_test

import (
	"fmt"
	"math"
	"math/rand/v2"
	"slices"
	"strings"
	"testing"
	"uuid"

	"github.com/trogonengine/core"
	nav "github.com/trogonengine/navigation"
)

const tick = 1. / 60

func id(n int) uuid.UUID { return uuid.UUID{0: byte(n >> 8), 15: byte(n)} }

func walker(n int, from nav.Point, to ...nav.Point) nav.Agent {
	a := nav.Agent{ID: id(n), Position: from, Radius: .4, MaxSpeed: 3, Acceleration: 12}
	a.Follow(nav.Trail{Points: to})
	return a
}

func newCrowd(t testing.TB, cfg nav.CrowdConfig) *nav.Crowd {
	t.Helper()
	c, err := nav.NewCrowd(cfg)
	if err != nil {
		t.Fatal(err)
	}
	return c
}

func gap(a, b nav.Point) float64 { return math.Hypot(a.X-b.X, a.Z-b.Z) }

// overlap is the deepest two agents reach into each other.
func overlap(agents []nav.Agent) float64 {
	worst := 0.
	for i := range agents {
		for j := range i {
			worst = max(worst, agents[i].Radius+agents[j].Radius-gap(agents[i].Position, agents[j].Position))
		}
	}
	return worst
}

func circle(n int, center, radius float64) []nav.Agent {
	var out []nav.Agent
	for i := range n {
		s, c := math.Sincos(2 * math.Pi * float64(i) / float64(n))
		at, to := nav.Point{X: center + radius*c, Z: center + radius*s}, nav.Point{X: center - radius*c, Z: center - radius*s}
		out = append(out, walker(i+1, at, to))
	}
	return out
}

// run steps until every agent arrives, and returns the steps taken and
// the deepest overlap. It checks the promises that hold on every step.
func run(t testing.TB, c *nav.Crowd, g nav.Grid, agents []nav.Agent, limit int) (int, float64) {
	t.Helper()
	worst := 0.
	for step := range limit {
		before := slices.Clone(agents)
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		for i := range agents {
			a := &agents[i]
			if v := gap(a.Velocity, nav.Point{}); !(v <= a.MaxSpeed+1e-9) {
				t.Fatalf("step %d: agent %v at speed %v", step, a.ID, v)
			}
			if dv := gap(a.Velocity, before[i].Velocity); dv > a.Acceleration*tick+1e-9 && a.State != nav.AtLink {
				t.Fatalf("step %d: agent %v changed its velocity by %v", step, a.ID, dv)
			}
			a.Advance(tick)
			if !g.Open(a.Position.Cell()) {
				t.Fatalf("step %d: agent %v entered a wall at %v", step, a.ID, a.Position)
			}
		}
		worst = max(worst, overlap(agents))
		if !slices.ContainsFunc(agents, func(a nav.Agent) bool { return a.State != nav.Arrived }) {
			return step + 1, worst
		}
	}
	return limit, worst
}

// tolerated is how far agents may reach into each other, in cells, as
// limited acceleration can ask for more room than there is.
const tolerated = .01

func TestHeadOn(t *testing.T) {
	// Centres keep to the open cells, so one cell is room enough for two
	// agents of radius 0.4 to pass.
	for _, width := range []int{1, 2, 5} {
		g := must(nav.Bake(40, width, 0, nil))
		z := float64(width-1) / 2
		agents := []nav.Agent{
			walker(1, nav.Point{X: 2, Z: z}, nav.Point{X: 36, Z: z}),
			walker(2, nav.Point{X: 36, Z: z}, nav.Point{X: 2, Z: z}),
		}
		steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 1200)
		// 34 cells take 680 steps alone.
		if steps > 800 || worst > tolerated {
			t.Errorf("width %d: %d steps, overlap %v", width, steps, worst)
		}
	}
}

func TestCircleSwap(t *testing.T) {
	g := must(nav.Bake(64, 64, 0, nil))
	agents := circle(32, 32, 12)
	steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 1500)
	t.Logf("%d steps, overlap %v", steps, worst)
	if steps >= 1500 || worst > tolerated {
		t.Fatalf("%d steps, overlap %v", steps, worst)
	}
	for i := range agents {
		if d := gap(agents[i].Position, agents[i].Route.Points[0]); d > .1 {
			t.Errorf("agent %d stopped %v from its goal", i, d)
		}
	}
}

func hashAgents(h *core.StateHasher, agents []nav.Agent) {
	byID := slices.Clone(agents)
	slices.SortFunc(byID, func(a, b nav.Agent) int { return strings.Compare(string(a.ID[:]), string(b.ID[:])) })
	for _, a := range byID {
		h.UUID(a.ID)
		for _, v := range []float64{a.Position.X, a.Position.Z, a.Velocity.X, a.Velocity.Z, a.Nearest, a.Stalled} {
			h.Uint64(math.Float64bits(v))
		}
		h.Int64(int64(a.Next))
		h.Int64(int64(a.State))
	}
}

// scene sends agents across a room with pillars, along searched paths.
func scene(t testing.TB, n int) (nav.Grid, []nav.Agent) {
	t.Helper()
	const size = 48
	var pillars []nav.Rect
	for z := 6; z < size; z += 9 {
		for x := 6; x < size; x += 9 {
			pillars = append(pillars, nav.Rect{Min: cell{X: x, Z: z}, Max: cell{X: x + 2, Z: z + 2}})
		}
	}
	g := must(nav.Bake(size, size, 0, pillars))
	r := rand.New(rand.NewPCG(4, 2))
	taken := map[cell]bool{}
	pick := func() cell {
		for {
			c := cell{X: r.IntN(size), Z: r.IntN(size)}
			if g.Open(c) && !taken[c] {
				taken[c] = true
				return c
			}
		}
	}
	var agents []nav.Agent
	for i := range n {
		from, to := pick(), pick()
		a := walker(i+1, from.Center(), to.Center())
		a.Follow(must(g.Smooth(g.Find(from, to), nav.Profile{}, from.Center(), to.Center())))
		agents = append(agents, a)
	}
	return g, agents
}

// The same agents in another order, stepped by another crowd and restored
// halfway from a copy, end up the same to the last bit.
func TestCrowdReplay(t *testing.T) {
	g, agents := scene(t, 60)
	play := func(agents []nav.Agent, restore bool) uint64 {
		c := newCrowd(t, nav.CrowdConfig{})
		h := core.NewStateHasher(0)
		saved, r := []nav.Agent(nil), rand.New(rand.NewPCG(1, 1))
		for step := 0; step < 400; step++ {
			if restore && step == 200 && saved == nil {
				saved = slices.Clone(agents)
				for range 50 {
					if err := c.Step(g, tick, agents); err != nil {
						t.Fatal(err)
					}
				}
				agents = saved
				r.Shuffle(len(agents), func(i, j int) { agents[i], agents[j] = agents[j], agents[i] })
				c = newCrowd(t, nav.CrowdConfig{})
			}
			if err := c.Step(g, tick, agents); err != nil {
				t.Fatal(err)
			}
			for i := range agents {
				agents[i].Advance(tick)
			}
			hashAgents(&h, agents)
		}
		return h.Sum64()
	}
	reversed := slices.Clone(agents)
	slices.Reverse(reversed)
	want := play(slices.Clone(agents), false)
	if play(reversed, false) != want || play(slices.Clone(agents), true) != want {
		t.Fatal("order or restore changed the outcome")
	}
}

func TestCrowdArrives(t *testing.T) {
	g, agents := scene(t, 60)
	steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 3600)
	t.Logf("%d steps, overlap %v", steps, worst)
	if steps == 3600 || worst > tolerated {
		for _, a := range agents {
			if a.State != nav.Arrived {
				t.Logf("agent %v: state %d at %v, waypoint %d of %v", a.ID, a.State, a.Position, a.Next, a.Route.Points)
			}
		}
		t.Fatalf("%d steps, overlap %v", steps, worst)
	}
}

// A single agent walks a straight line and stops on the spot, however
// long it takes to brake.
func TestArrival(t *testing.T) {
	g := must(nav.Bake(40, 5, 0, nil))
	for _, accel := range []float64{.5, 2, 12, 200} {
		goal := nav.Point{X: 30.3, Z: 2.2}
		a := walker(1, nav.Point{X: 2, Z: 2.2}, goal)
		a.Acceleration = accel
		c, agents, last := newCrowd(t, nav.CrowdConfig{}), []nav.Agent{a}, math.Inf(1)
		for range 3000 {
			if err := c.Step(g, tick, agents); err != nil {
				t.Fatal(err)
			}
			agents[0].Advance(tick)
			d := gap(agents[0].Position, goal)
			if d > last+1e-9 || agents[0].Position.X > goal.X+1e-9 {
				t.Fatalf("acceleration %v: turned back at %v", accel, agents[0].Position)
			}
			last = d
		}
		if a := agents[0]; a.State != nav.Arrived || last > .05 || a.Velocity != (nav.Point{}) {
			t.Errorf("acceleration %v: %v cells off, %+v", accel, last, a)
		}
	}
}

// Agents who share a goal pack around it and stay there.
func TestSharedGoal(t *testing.T) {
	g := must(nav.Bake(40, 40, 0, nil))
	goal := nav.Point{X: 20, Z: 20}
	var agents []nav.Agent
	for i := range 24 {
		s, c := math.Sincos(float64(i) * 2.4)
		r := 6 + float64(i)/3
		agents = append(agents, walker(i+1, nav.Point{X: 20 + r*c, Z: 20 + r*s}, goal))
	}
	start, walked := slices.Clone(agents), make([]float64, len(agents))
	c := newCrowd(t, nav.CrowdConfig{})
	for range 900 {
		before := slices.Clone(agents)
		if steps, worst := run(t, c, g, agents, 1); steps != 1 || worst > tolerated {
			t.Fatal(worst)
		}
		for i := range agents {
			walked[i] += gap(before[i].Position, agents[i].Position)
		}
	}
	if d := gap(agents[0].Position, goal); d > .06 {
		t.Errorf("the first to come stopped %v short", d)
	}
	for i, a := range agents {
		if d := gap(start[i].Position, goal); a.State != nav.Arrived || walked[i] > 1.3*d || gap(a.Velocity, nav.Point{}) > .02 {
			t.Errorf("agent %d: state %d, walked %v for %v, still at %v", i, a.State, walked[i], d, a.Velocity)
		}
		if d := gap(a.Position, goal); d > 4 {
			t.Errorf("agent %d settled %v away", i, d)
		}
	}
}

func TestCrowdLink(t *testing.T) {
	g, _ := ledge(t)
	from, to := cell{X: 0, Z: 1}, cell{X: 8, Z: 1}
	trail := must(g.Smooth(g.Find(from, to), nav.Profile{}, from.Center(), to.Center()))
	a := walker(1, from.Center())
	a.Follow(trail)
	if _, ok := a.Link(); ok {
		t.Fatal("at a link from the start")
	}
	a.Resume()
	agents := []nav.Agent{a}
	c := newCrowd(t, nav.CrowdConfig{})
	if steps, _ := run(t, c, g, agents, 300); steps != 300 {
		t.Fatal("walked through the wall")
	}
	hop, ok := agents[0].Link()
	if !ok || hop.Kind != "jump" || agents[0].Velocity != (nav.Point{}) || gap(agents[0].Position, nav.Point{X: 3, Z: 1}) > .05 {
		t.Fatalf("not waiting at the ledge: %+v", agents[0])
	}
	agents[0].Position = agents[0].Route.Points[hop.Step+1]
	agents[0].Resume()
	if steps, _ := run(t, c, g, agents, 300); steps == 300 || gap(agents[0].Position, to.Center()) > .1 {
		t.Fatalf("did not walk on: %+v", agents[0])
	}
}

func TestStuck(t *testing.T) {
	open := must(nav.Bake(21, 3, 0, nil))
	door := []cell{{X: 10}, {X: 10, Z: 1}, {X: 10, Z: 2}}
	shut := must(open.WithDoor(1, door, false))
	agents := []nav.Agent{walker(1, nav.Point{X: 2, Z: 1}, nav.Point{X: 18, Z: 1}), walker(2, nav.Point{X: 13, Z: 2}, nav.Point{X: 18, Z: 2})}
	c := newCrowd(t, nav.CrowdConfig{StuckAfter: 1})
	at := 0
	for i := range 600 {
		run(t, c, shut, agents, 1)
		if agents[0].State == nav.Stuck && at == 0 {
			at = i
		}
	}
	// It reaches the door after about 2.5 seconds.
	if at < 180 || at > 260 || agents[0].State != nav.Stuck || agents[0].Stalled < 5 || agents[1].State != nav.Arrived {
		t.Fatalf("stuck at step %d: %+v", at, agents)
	}
	if steps, _ := run(t, c, open, agents, 400); steps == 400 {
		t.Fatalf("stayed stuck: %+v", agents[0])
	}
}

// A door that closes on an agent lets it out to the nearest side.
func TestTrapped(t *testing.T) {
	g := must(nav.Bake(21, 21, 0, []nav.Rect{{Min: cell{X: 9, Z: 0}, Max: cell{X: 10, Z: 20}}}))
	agents := []nav.Agent{walker(1, nav.Point{X: 10.3, Z: 10}, nav.Point{X: 18, Z: 10})}
	c := newCrowd(t, nav.CrowdConfig{})
	for range 300 {
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		agents[0].Advance(tick)
	}
	if agents[0].State != nav.Arrived {
		t.Fatalf("%+v", agents[0])
	}
	// With no open ground at hand it stays, and says so.
	solid := must(nav.Bake(21, 21, 0, []nav.Rect{{Max: cell{X: 20, Z: 20}}}))
	agents[0].Follow(nav.Trail{Points: []nav.Point{{X: 1, Z: 1}}})
	for range 300 {
		if err := c.Step(solid, tick, agents); err != nil {
			t.Fatal(err)
		}
	}
	if agents[0].State != nav.Stuck || agents[0].Velocity != (nav.Point{}) {
		t.Fatalf("%+v", agents[0])
	}
}

// Gameplay may throw an agent at a wall faster than it can brake. It loses
// the speed into the wall and keeps the rest.
func TestThrownAtWall(t *testing.T) {
	g := must(nav.Bake(21, 21, 0, []nav.Rect{{Min: cell{X: 10}, Max: cell{X: 10, Z: 20}}, {Min: cell{Z: 15}, Max: cell{X: 20, Z: 15}}}))
	for _, c := range []struct{ at, v, want nav.Point }{
		{nav.Point{X: 9.45, Z: 5}, nav.Point{X: 20, Z: 2}, nav.Point{Z: 2}},
		{nav.Point{X: 5, Z: 14.45}, nav.Point{X: -2, Z: 20}, nav.Point{X: -2}},
		{nav.Point{X: 9.45, Z: 14.45}, nav.Point{X: 20, Z: 20}, nav.Point{}},
	} {
		agents := []nav.Agent{{ID: id(1), Position: c.at, Velocity: c.v, Radius: .4, MaxSpeed: 30, Acceleration: .5}}
		if err := newCrowd(t, nav.CrowdConfig{}).Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		if v := agents[0].Velocity; gap(v, c.want) > .05 {
			t.Errorf("%v at %v became %v, want %v", c.v, c.at, v, c.want)
		}
		agents[0].Advance(tick)
		if !g.Open(agents[0].Position.Cell()) {
			t.Errorf("thrown into the wall at %v", agents[0].Position)
		}
	}
}

// Two agents on one spot part along X, the lower ID first.
func TestSameSpot(t *testing.T) {
	g := must(nav.Bake(9, 9, 0, nil))
	for _, flip := range []bool{false, true} {
		agents := []nav.Agent{{ID: id(1)}, {ID: id(2)}}
		for i := range agents {
			agents[i].Position, agents[i].Radius, agents[i].MaxSpeed, agents[i].Acceleration = nav.Point{X: 4, Z: 4}, .3, 2, 10
		}
		if flip {
			slices.Reverse(agents)
		}
		c := newCrowd(t, nav.CrowdConfig{})
		for range 120 {
			if err := c.Step(g, tick, agents); err != nil {
				t.Fatal(err)
			}
			agents[0].Advance(tick)
			agents[1].Advance(tick)
		}
		if flip {
			slices.Reverse(agents)
		}
		if d := agents[0].Position.X - agents[1].Position.X; d < .59 || overlap(agents) > tolerated {
			t.Fatalf("flip %t: apart by %v", flip, d)
		}
	}
}

// Nobody makes way for an agent behind a wall.
func TestWallsHideAgents(t *testing.T) {
	g := must(nav.Bake(30, 3, 0, []nav.Rect{{Min: cell{Z: 1}, Max: cell{X: 29, Z: 1}}}))
	alone := []nav.Agent{walker(1, nav.Point{X: 2, Z: .49}, nav.Point{X: 27, Z: .49})}
	pair := append(slices.Clone(alone), walker(2, nav.Point{X: 27, Z: 1.51}, nav.Point{X: 2, Z: 1.51}))
	pair[0].Radius, pair[1].Radius, alone[0].Radius = .6, .6, .6
	a, b := newCrowd(t, nav.CrowdConfig{}), newCrowd(t, nav.CrowdConfig{})
	for range 600 {
		if a.Step(g, tick, alone) != nil || b.Step(g, tick, pair) != nil {
			t.Fatal("step failed")
		}
		alone[0].Advance(tick)
		pair[0].Advance(tick)
		pair[1].Advance(tick)
		if alone[0].Position != pair[0].Position {
			t.Fatal("swerved at", pair[0].Position)
		}
	}
}

func checkCrowd(t *testing.T, seed uint64) {
	r := rand.New(rand.NewPCG(seed, 11))
	w, h := 4+r.IntN(20), 4+r.IntN(20)
	g := must(nav.Bake(w, h, 0, randomRects(r, w, h, r.IntN(w*h/10+1), 3)))
	var agents []nav.Agent
	for i := range 1 + r.IntN(30) {
		from, to := cell{X: r.IntN(w), Z: r.IntN(h)}, cell{X: r.IntN(w), Z: r.IntN(h)}
		p := g.Find(from, to)
		if len(p.Cells) == 0 {
			continue
		}
		jitter := func(c cell) nav.Point {
			return nav.Point{X: float64(c.X) + r.Float64() - .5, Z: float64(c.Z) + r.Float64() - .5}
		}
		a := walker(i, jitter(from))
		a.Radius, a.MaxSpeed, a.Acceleration = r.Float64(), 6*r.Float64(), .5+30*r.Float64()
		a.Follow(must(g.Smooth(p, nav.Profile{}, a.Position, jitter(p.Cells[len(p.Cells)-1]))))
		agents = append(agents, a)
	}
	c := newCrowd(t, nav.CrowdConfig{})
	for range 200 {
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatalf("seed %d: %v", seed, err)
		}
		for i := range agents {
			a := &agents[i]
			a.Advance(tick)
			if !g.Open(a.Position.Cell()) || !(gap(a.Velocity, nav.Point{}) <= a.MaxSpeed+1e-9) {
				t.Fatalf("seed %d: %+v", seed, *a)
			}
		}
	}
}

func TestRandomCrowds(t *testing.T) {
	for seed := range uint64(60) {
		checkCrowd(t, seed)
	}
}

func FuzzCrowd(f *testing.F) {
	f.Add(uint64(1))
	f.Fuzz(checkCrowd)
}

func TestCrowdInvalid(t *testing.T) {
	for _, cfg := range []nav.CrowdConfig{{Horizon: -1}, {Tolerance: math.NaN()}, {StuckAfter: math.Inf(1)}, {Neighbors: -1}} {
		if _, err := nav.NewCrowd(cfg); err == nil {
			t.Errorf("accepted %+v", cfg)
		}
	}
	g := must(nav.Bake(9, 9, 0, nil))
	c := newCrowd(t, nav.CrowdConfig{})
	if c.Step(g, 0, nil) == nil || c.Step(g, math.NaN(), nil) == nil {
		t.Error("accepted a broken time step")
	}
	for want, spoil := range map[string]func(*nav.Agent){
		"two agents with ID": func(a *nav.Agent) { a.ID = id(1) },
		"position":           func(a *nav.Agent) { a.Position.X = math.NaN() },
		"velocity":           func(a *nav.Agent) { a.Velocity.Z = math.Inf(1) },
		"radius":             func(a *nav.Agent) { a.Radius = -1 },
		"max speed":          func(a *nav.Agent) { a.MaxSpeed = math.NaN() },
		"acceleration":       func(a *nav.Agent) { a.Acceleration = 0 },
		"state 9":            func(a *nav.Agent) { a.State = 9 },
		"waypoint 4 of 1":    func(a *nav.Agent) { a.Next = 4 },
		"waypoint 0 at":      func(a *nav.Agent) { a.Route.Points = []nav.Point{{X: math.NaN()}} },
		"progress":           func(a *nav.Agent) { a.Stalled = math.NaN() },
	} {
		agents := []nav.Agent{walker(1, nav.Point{}, nav.Point{X: 5}), walker(2, nav.Point{X: 3}, nav.Point{X: 5})}
		spoil(&agents[1])
		err := c.Step(g, tick, agents)
		if err == nil || !strings.Contains(err.Error(), want) || !strings.Contains(err.Error(), fmt.Sprint(agents[1].ID)) {
			t.Errorf("got %v, want %q", err, want)
		}
		if agents[0].Velocity != (nav.Point{}) {
			t.Errorf("%s: moved an agent despite the error", want)
		}
	}
	var lost nav.Agent
	lost.Follow(nav.Trail{})
	if lost.State != nav.Idle {
		t.Error("follows an empty trail")
	}
}

func TestCrowdAllocs(t *testing.T) {
	g, agents := scene(t, 200)
	c := newCrowd(t, nav.CrowdConfig{})
	step := func() {
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		for i := range agents {
			agents[i].Advance(tick)
		}
	}
	for range 120 {
		step()
	}
	if n := testing.AllocsPerRun(200, step); n != 0 {
		t.Fatalf("%v allocations per step", n)
	}
}

func BenchmarkCrowd200(b *testing.B) {
	g, start := scene(b, 200)
	c := newCrowd(b, nav.CrowdConfig{})
	agents := slices.Clone(start)
	b.ReportAllocs()
	for i := 0; b.Loop(); i++ {
		if i%600 == 0 {
			copy(agents, start)
		}
		if err := c.Step(g, tick, agents); err != nil {
			b.Fatal(err)
		}
		for i := range agents {
			agents[i].Advance(tick)
		}
	}
}

// Agents are saved between any two steps, so no field may be infinite.
func TestAgentStaysFinite(t *testing.T) {
	var a nav.Agent
	a.Follow(nav.Trail{Points: []nav.Point{{X: 1}}})
	if math.IsInf(a.Nearest, 0) || math.IsNaN(a.Nearest) {
		t.Fatalf("nearest is %v", a.Nearest)
	}
}
