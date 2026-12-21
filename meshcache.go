//god3:sim

package nav

// PathCache remembers the corridors of recent searches on a mesh, by their
// start and goal polygons and the prices of the profile. An entry holds
// while every tile its search touched keeps its revision, so a cached
// corridor is the one a new search would find. Once full it forgets the
// entry used longest ago, reusing its memory: a warm cache allocates
// nothing. A cache serves one MeshQuery at a time.
type PathCache struct {
	entries []cacheEntry
	clock   uint64
	hits    int
	misses  int
}

type cacheKey struct {
	start, goal PolyRef
	filter      uint64
	limit       int
}

type tileStamp struct {
	tile int32
	rev  uint64
}

type cacheEntry struct {
	key      cacheKey
	line     *lineage
	used     uint64 // 0 when empty
	tiles    []tileStamp
	polys    []PolyRef
	cost     int64
	expanded int
	reason   Reason
}

// NewPathCache makes a cache of up to capacity corridors.
func NewPathCache(capacity int) *PathCache {
	return &PathCache{entries: make([]cacheEntry, max(capacity, 1))}
}

// Stats returns how many lookups found a corridor and how many did not.
func (c *PathCache) Stats() (hits, misses int) { return c.hits, c.misses }

// Clear forgets every corridor and keeps the memory.
func (c *PathCache) Clear() {
	for i := range c.entries {
		c.entries[i].used = 0
	}
}

func (e *cacheEntry) fresh(m *Mesh) bool {
	if e.line != m.line {
		return false
	}
	for _, t := range e.tiles {
		if int(t.tile) >= len(m.tiles) || m.tiles[t.tile].rev != t.rev {
			return false
		}
	}
	return true
}

func (c *PathCache) lookup(m *Mesh, k cacheKey) *cacheEntry {
	if c == nil {
		return nil
	}
	for i := range c.entries {
		e := &c.entries[i]
		if e.used == 0 || e.key != k {
			continue
		}
		if !e.fresh(m) {
			e.used = 0
			break
		}
		c.clock++
		e.used = c.clock
		c.hits++
		return e
	}
	c.misses++
	return nil
}

func (c *PathCache) store(m *Mesh, k cacheKey, q *MeshQuery, cost int64, expanded int, reason Reason) {
	if c == nil {
		return
	}
	victim := &c.entries[0]
	for i := range c.entries {
		e := &c.entries[i]
		if e.used < victim.used {
			victim = e
		}
	}
	c.clock++
	victim.key, victim.line, victim.used, victim.cost, victim.expanded, victim.reason = k, m.line, c.clock, cost, expanded, reason
	victim.polys = append(victim.polys[:0], q.corridor...)
	victim.tiles = victim.tiles[:0]
	for _, t := range q.touched {
		victim.tiles = append(victim.tiles, tileStamp{t, m.tiles[t].rev})
	}
}
