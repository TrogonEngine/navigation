package nav_test

import (
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	"github.com/trogonengine/core"
	nav "github.com/trogonengine/navigation"
)

// jostled is how far agents on a crowded road may reach into each other, in
// cells. Each goes by where the others were a step ago, and two who meet at
// walking speed close in by .047 in one step.
const jostled = .047

// network is a map of roads three cells wide, or less, that others join.
type network struct {
	size int
	open []bool
}

func newNetwork(size int) *network { return &network{size, make([]bool, size*size)} }

// road opens every cell within reach cells of the line between two others.
func (n *network) road(a, b cell, reach int) {
	steps := 2 * max(abs(a.X-b.X), abs(a.Z-b.Z), 1)
	for i := range steps + 1 {
		t := float64(i) / float64(steps)
		x := int(math.Round(float64(a.X) + t*float64(b.X-a.X)))
		z := int(math.Round(float64(a.Z) + t*float64(b.Z-a.Z)))
		for dz := -reach; dz <= reach; dz++ {
			for dx := -reach; dx <= reach; dx++ {
				n.open[(z+dz)*n.size+x+dx] = true
			}
		}
	}
}

func abs(n int) int { return max(n, -n) }

func (n *network) bake(t testing.TB) nav.Grid {
	t.Helper()
	b := nav.Terrain{Width: n.size, Height: n.size, MaxStep: 1, Elevation: make([]int32, n.size*n.size)}
	for _, open := range n.open {
		b.Solid = append(b.Solid, !open)
	}
	return must(nav.BakeTerrain(b))
}

// pedestrian walks from one cell to another at the pace of a person, in
// cells of a metre.
func pedestrian(t testing.TB, g nav.Grid, n int, from, to cell) nav.Agent {
	t.Helper()
	p := g.Find(from, to)
	if p.Partial {
		t.Fatalf("no way from %v to %v", from, to)
	}
	a := nav.Agent{ID: id(n), Position: from.Center(), Radius: .3, MaxSpeed: 1.4, Acceleration: 6}
	a.Follow(must(g.Smooth(p, nav.Profile{}, from.Center(), to.Center())))
	return a
}

// town joins five landmarks, most of them at dead ends, by crooked roads and
// sends n agents from all over the roads to them.
func town(t testing.TB, seed uint64, n int) (nav.Grid, []nav.Agent) {
	t.Helper()
	const size = 80
	r := rand.New(rand.NewPCG(seed, 9))
	m := newNetwork(size)
	pick := func(x, z int) cell { return cell{X: x + r.IntN(16), Z: z + r.IntN(16)} }
	hubs := []cell{pick(22, 22), pick(42, 42)}
	marks := []cell{pick(5, 5), pick(58, 5), pick(5, 58), pick(58, 58), pick(32, 58)}
	m.road(hubs[0], hubs[1], 1)
	var starts []cell
	for i, to := range marks {
		hub, bend := hubs[i%2], pick(32, 32)
		m.road(hub, bend, 1)
		// The last stretch turns, so most agents queue out of sight of it.
		turn := cell{X: to.X, Z: to.Z + 3 - 6*r.IntN(2)}
		m.road(bend, turn, 1)
		m.road(turn, to, 1)
		for k := range 40 {
			at := func(a, b int) int { return a + (b-a)*k/40 }
			starts = append(starts, cell{X: at(bend.X, turn.X), Z: at(bend.Z, turn.Z)})
		}
	}
	// Nobody starts on top of another.
	slices.SortFunc(starts, func(a, b cell) int { return (a.Z-b.Z)*size + a.X - b.X })
	starts = slices.Compact(starts)
	r.Shuffle(len(starts), func(i, j int) { starts[i], starts[j] = starts[j], starts[i] })
	g := m.bake(t)
	var agents []nav.Agent
	for i, from := range starts[:n] {
		agents = append(agents, pedestrian(t, g, i+1, from, marks[i%len(marks)]))
	}
	return g, agents
}

// shared checks a road after everyone arrived: who shares a goal stands in
// one pack that reaches it, no longer than a file of agents would be.
func shared(t *testing.T, agents []nav.Agent) {
	t.Helper()
	count, nearest := map[nav.Point]int{}, map[nav.Point]float64{}
	goal := func(a nav.Agent) nav.Point { return a.Route.Points[len(a.Route.Points)-1] }
	for _, a := range agents {
		d := gap(a.Position, goal(a))
		if count[goal(a)]++; count[goal(a)] == 1 || d < nearest[goal(a)] {
			nearest[goal(a)] = d
		}
	}
	for _, a := range agents {
		n := count[goal(a)]
		if d := gap(a.Position, goal(a)); d > 2.4*a.Radius*float64(n) {
			t.Errorf("agent %v of %d settled %v from its goal", a.ID, n, d)
		}
	}
	for at, d := range nearest {
		if d > 1.2 {
			t.Errorf("nobody is closer than %v to the goal at %v", d, at)
		}
	}
}

func TestTown(t *testing.T) {
	for seed := range uint64(4) {
		g, agents := town(t, seed, 100)
		steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 120*60)
		t.Logf("seed %d: %d steps, overlap %v", seed, steps, worst)
		if steps == 120*60 || worst > jostled {
			t.Errorf("seed %d: %d steps, overlap %v", seed, steps, worst)
		}
		shared(t, agents)
	}
}

// Two streams meet on one road, and each then shares the dead end that the
// other came from.
func TestStreams(t *testing.T) {
	for _, width := range []int{2, 3, 5} {
		g := must(nav.Bake(70, width, 0, nil))
		var agents []nav.Agent
		for i := range 25 {
			x, z := 2+i/2, i%2*(width-1)
			agents = append(agents,
				pedestrian(t, g, 2*i+1, cell{X: x, Z: z}, cell{X: 68, Z: width / 2}),
				pedestrian(t, g, 2*i+2, cell{X: 67 - x, Z: z}, cell{X: 1, Z: width / 2}))
		}
		steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 120*60)
		t.Logf("width %d: %d steps, overlap %v", width, steps, worst)
		if steps == 120*60 || worst > jostled {
			t.Errorf("width %d: %d steps, overlap %v", width, steps, worst)
		}
		shared(t, agents)
	}
}

// Forty agents share the end of a blind alley around a corner.
func TestDeadEnd(t *testing.T) {
	for reach := range 2 {
		m := newNetwork(50)
		m.road(cell{X: 3, Z: 40}, cell{X: 3, Z: 4}, reach)
		m.road(cell{X: 3, Z: 4}, cell{X: 45, Z: 4}, reach)
		m.road(cell{X: 45, Z: 4}, cell{X: 45, Z: 7}, reach)
		g := m.bake(t)
		var agents []nav.Agent
		for i := range 40 {
			at := nav.Point{X: 3, Z: 40 - .75*float64(i)}
			agents = append(agents, pedestrian(t, g, i+1, at.Cell(), cell{X: 45, Z: 7}))
			agents[i].Position = at
		}
		steps, worst := run(t, newCrowd(t, nav.CrowdConfig{}), g, agents, 120*60)
		t.Logf("reach %d: %d steps, overlap %v", reach, steps, worst)
		if steps == 120*60 || worst > jostled {
			t.Errorf("reach %d: %d steps, overlap %v", reach, steps, worst)
		}
		shared(t, agents)
	}
}

// A jam plays out the same to the last bit for agents in any order, and for
// copies restored halfway.
func TestTownReplay(t *testing.T) {
	g, start := town(t, 1, 100)
	const steps, half = 4000, 2000
	play := func(agents []nav.Agent, restore bool) uint64 {
		c, h := newCrowd(t, nav.CrowdConfig{}), core.NewStateHasher(0)
		for step := range steps {
			if restore && step == half {
				saved := slices.Clone(agents)
				for range 30 {
					if err := c.Step(g, tick, agents); err != nil {
						t.Fatal(err)
					}
				}
				r := rand.New(rand.NewPCG(3, 3))
				r.Shuffle(len(saved), func(i, j int) { saved[i], saved[j] = saved[j], saved[i] })
				agents, c = saved, newCrowd(t, nav.CrowdConfig{})
			}
			if err := c.Step(g, tick, agents); err != nil {
				t.Fatal(err)
			}
			for i := range agents {
				agents[i].Advance(tick)
			}
			if step%10 == 0 || step > steps-10 {
				hashAgents(&h, agents)
			}
		}
		return h.Sum64()
	}
	reversed := slices.Clone(start)
	slices.Reverse(reversed)
	want := play(slices.Clone(start), false)
	if play(reversed, false) != want {
		t.Error("order changed the outcome")
	}
	if play(slices.Clone(start), true) != want {
		t.Error("restoring changed the outcome")
	}
}

func TestTownAllocs(t *testing.T) {
	g, agents := town(t, 2, 100)
	c := newCrowd(t, nav.CrowdConfig{})
	step := func() {
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		for i := range agents {
			agents[i].Advance(tick)
		}
	}
	for range 1500 {
		step()
	}
	if n := testing.AllocsPerRun(500, step); n != 0 {
		t.Fatalf("%v allocations per step", n)
	}
}

// BenchmarkTown steps roads from when everyone sets out until they queue.
func BenchmarkTown(b *testing.B) {
	g, start := town(b, 1, 100)
	c := newCrowd(b, nav.CrowdConfig{})
	agents := slices.Clone(start)
	b.ReportAllocs()
	for i := 0; b.Loop(); i++ {
		if i%3000 == 0 {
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

// Agents at rest across a road let others through, who would otherwise only
// ever wait.
func TestBlockade(t *testing.T) {
	g := must(nav.Bake(30, 3, 0, nil))
	for _, state := range []nav.AgentState{nav.Idle, nav.Arrived} {
		agents := []nav.Agent{pedestrian(t, g, 99, cell{X: 5, Z: 1}, cell{X: 25, Z: 1})}
		for i := range 20 {
			at := nav.Point{X: 12 + float64(i/5)*.61, Z: -.45 + float64(i%5)*.725}
			a := nav.Agent{ID: id(i + 1), Position: at, Radius: .3, MaxSpeed: 1.4, Acceleration: 6}
			if state == nav.Arrived {
				a.Follow(nav.Trail{Points: []nav.Point{at}})
				a.State, a.Nearest = state, 0
			}
			agents = append(agents, a)
		}
		worst := 0.
		c := newCrowd(t, nav.CrowdConfig{})
		for range 60 * 60 {
			_, w := run(t, c, g, agents, 1)
			worst = max(worst, w)
		}
		if a := agents[0]; a.State != nav.Arrived || worst > jostled {
			t.Errorf("past agents in state %d: %+v, overlap %v", state, a, worst)
		}
		if state == nav.Arrived {
			for _, a := range agents[1:] {
				if d := gap(a.Position, a.Route.Points[0]); a.State != nav.Arrived || d > 1.2+.05 {
					t.Errorf("agent %v ended in state %d, %v from its goal", a.ID, a.State, d)
				}
			}
		}
	}
}

// An agent carried away from its goal walks back.
func TestCarried(t *testing.T) {
	g := must(nav.Bake(30, 3, 0, nil))
	agents := []nav.Agent{pedestrian(t, g, 1, cell{X: 5, Z: 1}, cell{X: 8, Z: 1})}
	c := newCrowd(t, nav.CrowdConfig{})
	run(t, c, g, agents, 600)
	agents[0].Position.X += 1
	if run(t, c, g, agents, 1); agents[0].State != nav.Arrived {
		t.Fatalf("a nudge sent it off: %+v", agents[0])
	}
	agents[0].Position.X += 4
	if run(t, c, g, agents, 1); agents[0].State != nav.Moving {
		t.Fatalf("stays away: %+v", agents[0])
	}
	if steps, _ := run(t, c, g, agents, 600); steps == 600 || gap(agents[0].Position, nav.Point{X: 8, Z: 1}) > .06 {
		t.Fatalf("not back: %+v", agents[0])
	}
}

// An agent turns a blind corner that another stands right behind.
func TestBlindCorner(t *testing.T) {
	m := newNetwork(24)
	m.road(cell{X: 4, Z: 20}, cell{X: 4, Z: 4}, 1)
	m.road(cell{X: 4, Z: 4}, cell{X: 20, Z: 4}, 1)
	g := m.bake(t)
	for shift := range 8 {
		agents := []nav.Agent{
			pedestrian(t, g, 1, cell{X: 5, Z: 16}, cell{X: 16, Z: 5}),
			{ID: id(2), Position: nav.Point{X: 5.55 + float64(shift)/10, Z: 5.48}, Radius: .3, MaxSpeed: 1.4, Acceleration: 6},
		}
		agents[0].Position.X = 5.48
		c, worst := newCrowd(t, nav.CrowdConfig{}), 0.
		for range 1200 {
			_, w := run(t, c, g, agents, 1)
			worst = max(worst, w)
		}
		if agents[0].State != nav.Arrived || worst > tolerated {
			t.Errorf("shift %d: state %d, overlap %v", shift, agents[0].State, worst)
		}
	}
}

// An agent held up short of a link has not arrived, whoever stands there.
func TestHeldUpBeforeLink(t *testing.T) {
	g, _ := ledge(t)
	from, to := cell{X: 0, Z: 1}, cell{X: 8, Z: 1}
	a := walker(1, from.Center())
	a.Follow(must(g.Smooth(g.Find(from, to), nav.Profile{}, from.Center(), to.Center())))
	agents := []nav.Agent{a, walker(2, nav.Point{X: 3, Z: 1}), walker(3, nav.Point{X: 3, Z: 2})}
	c := newCrowd(t, nav.CrowdConfig{StuckAfter: .5})
	// The two who stand at the ledge share the goal and cannot leave.
	for i := range agents[1:] {
		b := &agents[i+1]
		b.Route, b.State, b.MaxSpeed = nav.Trail{Points: []nav.Point{to.Center()}}, nav.Arrived, 0
		b.Nearest = 5
	}
	for range 600 {
		run(t, c, g, agents, 1)
		if agents[0].State == nav.Arrived {
			t.Fatalf("arrived before the jump: %+v", agents[0])
		}
	}
}
