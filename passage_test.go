package nav_test

import (
	"fmt"
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	nav "github.com/trogonengine/navigation"
)

func passageGrid(n int) nav.Grid {
	const mid = 3
	first := n + 5
	last := first + 3
	return must(nav.Bake(first+last+1, 7, 0, []nav.Rect{
		{Min: cell{X: first}, Max: cell{X: last, Z: mid - 1}},
		{Min: cell{X: first, Z: mid + 1}, Max: cell{X: last, Z: 6}},
	}))
}

func entrant(t *testing.T, g nav.Grid, n int, a, b cell) nav.Agent {
	t.Helper()
	ag := pedestrian(t, g, n, a, b)
	ag.Follow(must(g.PedestrianTrail(g.Find(a, b), a.Center(), b.Center(), ag.Radius)))
	if len(ag.Route.SingleFile) != 1 {
		t.Fatalf("no passage on %v", ag.Route.Points)
	}
	return ag
}

// Follow two opposing streams from their starting cells to distinct goals.
// Reversing the input and discarding the solver mid-queue must reproduce
// every step, including internal queue state and the order of arrival.
func TestSingleFile(t *testing.T) {
	for _, seed := range []uint64{1, 7, 42} {
		t.Run(fmt.Sprint(seed), func(t *testing.T) {
			t.Parallel()
			const n = 50
			const mid = 3
			const first = n + 5
			const last = first + 3
			const right = last + first
			g := passageGrid(n)
			rng := rand.New(rand.NewPCG(seed, 5))
			ids := rng.Perm(n * 2)
			var agents []nav.Agent
			for i := range n {
				for _, dir := range []int{1, -1} {
					x, y := first-3-i, last+3+n-1-i
					if dir < 0 {
						x, y = right-x, right-y
					}
					a := entrant(t, g, ids[len(agents)]+1, cell{X: x, Z: mid + dir}, cell{X: y, Z: mid + dir})
					a.MaxSpeed = 1.15 + .25*rng.Float64()
					agents = append(agents, a)
				}
			}
			cfg := nav.CrowdConfig{Padding: .015}
			c, replay := newCrowd(t, cfg), newCrowd(t, cfg)
			other := slices.Clone(agents)
			slices.Reverse(other)
			var passed, arrived [2 * n]bool
			var order, through []int
			contacts, wall, opposite, back := 0, 0, 0, 0
			least, wait := math.Inf(1), 0.
			steps := 0
			for steps < 60*600 && len(order) < len(agents) {
				steps++
				if steps == 600 {
					saved := slices.Clone(other)
					if err := replay.Step(g, tick, other); err != nil {
						t.Fatal(err)
					}
					other, replay = saved, newCrowd(t, cfg)
				}
				if err := c.Step(g, tick, agents); err != nil {
					t.Fatal(err)
				}
				if err := replay.Step(g, tick, other); err != nil {
					t.Fatal(err)
				}
				side := 0
				for i := range agents {
					a, b := &agents[i], &other[len(other)-1-i]
					a.Advance(tick)
					b.Advance(tick)
					if a.Position != b.Position || a.Velocity != b.Velocity || a.State != b.State || a.Next != b.Next ||
						a.Batch != b.Batch || a.Waiting != b.Waiting || a.Nearest != b.Nearest || a.Stalled != b.Stalled {
						t.Fatalf("diverged at step %d, agent %d", steps, i)
					}
					dir := 1 - 2*(i%2)
					at := a.Position
					if !g.Open(at.Cell()) {
						t.Fatal("off road")
					}
					if at.X >= first-.5 && at.X <= last+.5 {
						if math.Abs(at.Z-mid)+a.Radius > .5 {
							wall++
						}
						if side != 0 && side != dir {
							opposite++
						}
						side = dir
					}
					if (at.X-(first+last)*.5)*float64(dir) > 0 {
						if !passed[i] {
							through = append(through, i)
							passed[i] = true
						}
					} else if passed[i] {
						back++
						passed[i] = false
					}
					if !arrived[i] && a.State == nav.Arrived {
						if gap(at, a.Route.Points[len(a.Route.Points)-1]) > .1 {
							t.Fatal("missed destination")
						}
						order = append(order, i)
						arrived[i] = true
					}
					wait = max(wait, a.Waiting)
					for j := range i {
						prev := &agents[j]
						dx, dz := at.X-prev.Position.X, at.Z-prev.Position.Z
						dist := dx*dx + dz*dz
						least = min(least, dist)
						if d := a.Radius + prev.Radius; dist < d*d {
							contacts++
						}
					}
				}
			}
			t.Logf("seed=%d arrivals=%d ticks=%d min=%.5f collisions=%d wall=%d opposing=%d returns=%d max_wait_s=%.3f", seed, len(order), steps, math.Sqrt(least), contacts, wall, opposite, back, wait)
			t.Logf("seed=%d through=%v order=%v", seed, through, order)
			if len(order) != len(agents) || len(through) != len(agents) || opposite+wall+contacts+back != 0 || wait == 0 {
				t.Fatal("unsafe or incomplete")
			}
			// With both approaches full, neither can monopolise the opening.
			run := 1
			for i := 1; i < len(through)-8; i++ {
				if through[i]%2 == through[i-1]%2 {
					run++
				} else {
					run = 1
				}
				if run > 4 {
					t.Fatalf("unbounded group at %d", i)
				}
			}
		})
	}
}

func TestPassagePriority(t *testing.T) {
	g := passageGrid(2)
	east := entrant(t, g, 1, cell{X: 1, Z: 4}, cell{X: 16, Z: 4})
	west := entrant(t, g, 2, cell{X: 16, Z: 2}, cell{X: 1, Z: 2})
	for _, a := range []*nav.Agent{&east, &west} {
		a.Next = a.Route.SingleFile[0]
		a.Position = a.Route.Points[a.Next]
	}
	c := newCrowd(t, nav.CrowdConfig{})
	run := func(g nav.Grid, set []nav.Agent, leader int) {
		t.Helper()
		if err := c.Step(g, tick, set); err != nil {
			t.Fatal(err)
		}
		for i, a := range set[:2] {
			if (a.Batch > 0) != (i == leader) {
				t.Fatalf("leader %d, want %d, agents %+v", i, leader, set)
			}
		}
	}
	run(g, []nav.Agent{west, east}, 1)
	west.Waiting = 2
	run(g, []nav.Agent{west, east}, 0)
	closed := must(g.WithDoor(1, []nav.Cell{{X: 8, Z: 3}}, false))
	run(closed, []nav.Agent{west, east}, -1)
	obstacle := pedestrian(t, g, 3, cell{X: 8, Z: 3}, cell{X: 9, Z: 3})
	obstacle.State = nav.AtLink
	run(g, []nav.Agent{west, east, obstacle}, -1)
	run(g, []nav.Agent{west, east}, 0)
	// A stopped person at the far mouth still needs room to leave.
	obstacle.Position = cell{X: 6, Z: 3}.Center()
	run(g, []nav.Agent{west, east, obstacle}, -1)
}

func TestPassageValidation(t *testing.T) {
	g := passageGrid(2)
	a := entrant(t, g, 1, cell{X: 1, Z: 4}, cell{X: 16, Z: 4})
	c := newCrowd(t, nav.CrowdConfig{})
	for _, idx := range [][]int{{-1}, {2, 1}, {math.MaxInt}, {1, 1}} {
		b := a
		b.Route.SingleFile = idx
		if err := c.Step(g, tick, []nav.Agent{b}); err == nil {
			t.Errorf("accepted %v", idx)
		}
	}
	if _, err := nav.NewCrowd(nav.CrowdConfig{Padding: -1}); err == nil {
		t.Error("accepted negative padding")
	}
	from, to := cell{X: 1, Z: 3}, cell{X: 16, Z: 3}
	path := g.Find(from, to)
	for _, r := range []float64{0, .6, math.NaN()} {
		if _, err := g.PedestrianTrail(path, from.Center(), to.Center(), r); err == nil {
			t.Errorf("accepted radius %v", r)
		}
	}
	closed := must(g.WithDoor(1, []nav.Cell{{X: 8, Z: 3}}, false))
	if _, err := closed.PedestrianTrail(path, from.Center(), to.Center(), .3); err == nil {
		t.Fatal("walk through a closed door")
	}
}

// Walk through two vertical passages with different body sizes. The second
// opening must have its own queue even when Find returns just two points.
func TestVerticalPassages(t *testing.T) {
	var solid []nav.Rect
	for _, z := range []int{7, 18} {
		solid = append(solid, nav.Rect{Min: cell{Z: z}, Max: cell{X: 2, Z: z + 2}}, nav.Rect{Min: cell{X: 4, Z: z}, Max: cell{X: 6, Z: z + 2}})
	}
	g := must(nav.Bake(7, 28, 0, solid))
	c := newCrowd(t, nav.CrowdConfig{Padding: .015})
	var agents []nav.Agent
	for i, r := range []float64{.42, .24, .28, .4} {
		a, b := cell{X: 2, Z: 3 - i}, cell{X: 2, Z: 26 - i}
		if i%2 != 0 {
			a, b = cell{X: 4, Z: 24 + i}, cell{X: 4, Z: 1 + i}
		}
		person := pedestrian(t, g, i+1, a, b)
		person.Radius = r
		person.Follow(must(g.PedestrianTrail(g.Find(a, b), a.Center(), b.Center(), r)))
		if len(person.Route.SingleFile) != 2 {
			t.Fatalf("missing second passage: %+v", person.Route)
		}
		agents = append(agents, person)
	}
	for range 60 * 90 {
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
		done := true
		for i := range agents {
			a := &agents[i]
			a.Advance(tick)
			done = done && a.State == nav.Arrived
			pos := a.Position
			for _, z := range []float64{7, 18} {
				if pos.Z >= z-.5 && pos.Z <= z+2.5 && math.Abs(pos.X-3)+a.Radius > .5 {
					t.Fatalf("radius %g clips the passage at %v", a.Radius, pos)
				}
			}
			for j := range i {
				b := &agents[j]
				if gap(pos, b.Position) < a.Radius+b.Radius {
					t.Fatalf("overlap at %v and %v", pos, b.Position)
				}
			}
		}
		if done {
			return
		}
	}
	t.Fatal("not all agents left both passages")
}

func TestPassageAllocs(t *testing.T) {
	g := passageGrid(2)
	c := newCrowd(t, nav.CrowdConfig{})
	a := entrant(t, g, 1, cell{X: 1, Z: 4}, cell{X: 16, Z: 4})
	a.Next = a.Route.SingleFile[0]
	a.Position = a.Route.Points[a.Next]
	agents := []nav.Agent{a}
	step := func() {
		agents[0] = a
		if err := c.Step(g, tick, agents); err != nil {
			t.Fatal(err)
		}
	}
	step()
	if n := testing.AllocsPerRun(100, step); n != 0 {
		t.Fatalf("allocated %v times per step", n)
	}
}
