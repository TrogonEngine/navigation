//god3:sim

package nav

// Bake the connected component of every walkable cell on room-sized
// grids. A sealed door then needs no exhaustive A* search to discover
// which side is reachable. Larger maps retain the sparse search and
// expansion cap instead of allocating a second map-sized working set.
func (g *Grid) labelRegions() {
	g.region = nil
	if len(g.blocked) > 256*1024 {
		return
	}
	g.region = make([]uint32, len(g.blocked))
	var pending []int
	for i, solid := range g.blocked {
		if solid || g.region[i] != 0 {
			continue
		}
		id := uint32(i + 1)
		g.region[i] = id
		pending = append(pending, i)
		for len(pending) > 0 {
			k := pending[len(pending)-1]
			pending = pending[:len(pending)-1]
			visit := func(j int) {
				if !g.blocked[j] && g.region[j] == 0 {
					g.region[j] = id
					pending = append(pending, j)
				}
			}
			if k%g.width > 0 {
				visit(k - 1)
			}
			if k%g.width < g.width-1 {
				visit(k + 1)
			}
			if k >= g.width {
				visit(k - g.width)
			}
			if k+g.width < len(g.blocked) {
				visit(k + g.width)
			}
		}
	}
}

// Choose a reachable target by Manhattan distance, breaking ties by
// distance to the start and then row-major order.
func (g Grid) reachable(start, end Cell) Cell {
	if g.region == nil || g.region[g.index(start)] == g.region[g.index(end)] {
		return end
	}
	id := g.region[g.index(start)]
	best := start
	bestDist := distance(start, end)
	for i, r := range g.region {
		if r != id {
			continue
		}
		c := Cell{i % g.width, i / g.width}
		d := distance(c, end)
		if d < bestDist || d == bestDist && distance(c, start) < distance(best, start) {
			best, bestDist = c, d
		}
	}
	return best
}
