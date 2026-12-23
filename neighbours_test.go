package nav

import (
	"cmp"
	"math"
	"math/rand/v2"
	"slices"
	"testing"
)

// Every agent meets those that a plain look at all bodies finds, in the same
// order: by distance and then ID.
func TestMeetMatchesPlainSearch(t *testing.T) {
	short, full := 0, 0
	for seed := range uint64(300) {
		r := rand.New(rand.NewPCG(seed, 11))
		// Some crowds stand far from the origin, where keys round coarsely.
		size, corner := 8+r.IntN(50), 0
		if seed%10 == 0 {
			corner = 4096 - size
		}
		var walls []Rect
		for range r.IntN(size * size / 20) {
			c := Cell{corner + r.IntN(size), corner + r.IntN(size)}
			walls = append(walls, Rect{c, c})
		}
		g, err := Bake(corner+size, corner+size, 0, walls)
		if err != nil {
			t.Fatal(err)
		}
		agents := make([]Agent, 1+r.IntN(300))
		scale := []float64{1, .05, 4}[seed%3]
		for i := range agents {
			a := &agents[i]
			a.ID[0], a.ID[1] = byte(i>>8), byte(i)
			a.Position = Point{float64(corner) + r.Float64()*float64(size) - .5, float64(corner) + r.Float64()*float64(size) - .5}
			if r.IntN(3) == 0 { // ties
				a.Position = a.Position.Cell().Center()
			}
			a.Radius, a.MaxSpeed, a.Acceleration = scale*r.Float64(), scale*r.Float64(), 1
		}
		c, err := NewCrowd(CrowdConfig{Neighbors: 1 + r.IntN(20)})
		if err != nil {
			t.Fatal(err)
		}
		if err := c.Step(g, 1./60, agents); err != nil { // files the bodies
			t.Fatal(err)
		}
		for i := range c.bodies {
			b := &c.bodies[i]
			far := b.radius + c.reach + float64(c.cfg.Horizon*(b.speed+c.speed))
			var want []neighbour
			for j := range c.bodies {
				gap := c.bodies[j].at.sub(b.at)
				if d := gap.dot(gap); j != i && d < far*far && g.sees(b.at, c.bodies[j].at) {
					want = append(want, neighbour{d, int32(j)})
				}
			}
			slices.SortFunc(want, func(a, b neighbour) int {
				return cmp.Or(cmp.Compare(a.dist2, b.dist2), cmp.Compare(a.body, b.body))
			})
			if len(want) >= c.cfg.Neighbors {
				want = want[:c.cfg.Neighbors]
				full++
			} else {
				short++
			}
			if c.meet(&g, int32(i)); !slices.Equal(c.near, want) {
				t.Fatalf("seed %d, body %d: got %v, want %v", seed, i, c.near, want)
			}
		}
	}
	if short < 1000 || full < 1000 {
		t.Fatalf("%d agents met few and %d met many: test is too one-sided", short, full)
	}
}

// ClearLine and the walk that adds up costs agree on what is clear, also
// through corners and just beside them.
func TestClearLineMatchesTrace(t *testing.T) {
	r := rand.New(rand.NewPCG(3, 8))
	clear := 0
	const lines = 200000
	var g Grid
	for i := range lines {
		if i%200 == 0 {
			var walls []Rect
			w, h := 1+r.IntN(30), 1+r.IntN(30)
			for range r.IntN(1 + w*h/12) {
				c := Cell{r.IntN(w), r.IntN(h)}
				walls = append(walls, Rect{c, c})
			}
			var err error
			if g, err = Bake(w, h, 0, walls); err != nil {
				t.Fatal(err)
			}
		}
		point := func() Point {
			p := Point{r.Float64()*float64(g.width+1) - 1, r.Float64()*float64(g.height+1) - 1}
			switch r.IntN(4) {
			case 0:
				p = Point{math.Round(p.X*2) / 2, math.Round(p.Z*2) / 2}
			case 1:
				p = Point{math.Round(p.X) + r.Float64()*1e-9, math.Round(p.Z) - r.Float64()*1e-9}
			}
			return p
		}
		a, b := point(), point()
		_, want := g.trace(a, b, nil)
		if got := g.ClearLine(a, b); got != want {
			t.Fatalf("%v to %v: got %v, want %v", a, b, got, want)
		}
		if want {
			clear++
		}
	}
	if clear < lines/10 || clear > lines*9/10 {
		t.Fatalf("%d of %d lines clear", clear, lines)
	}
}
