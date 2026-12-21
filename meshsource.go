//god3:sim

package nav

import (
	"fmt"
	"math"

	"github.com/trogonengine/core/exact"
)

// Vec3 is a place or a direction in the world, in metres. +Y is up.
type Vec3 struct{ X, Y, Z float64 }

// Products are converted before they meet a sum, as for Point.
func (a Vec3) add(b Vec3) Vec3 { return Vec3{a.X + b.X, a.Y + b.Y, a.Z + b.Z} }
func (a Vec3) sub(b Vec3) Vec3 { return Vec3{a.X - b.X, a.Y - b.Y, a.Z - b.Z} }
func (a Vec3) scale(k float64) Vec3 {
	return Vec3{float64(a.X * k), float64(a.Y * k), float64(a.Z * k)}
}
func (a Vec3) dot(b Vec3) float64 { return float64(a.X*b.X) + float64(a.Y*b.Y) + float64(a.Z*b.Z) }
func (a Vec3) finite() bool       { return finite(a.X) && finite(a.Y) && finite(a.Z) }
func finite(f float64) bool       { return !math.IsNaN(f) && !math.IsInf(f, 0) }
func (a Vec3) cross(b Vec3) Vec3 {
	return Vec3{float64(a.Y*b.Z) - float64(a.Z*b.Y), float64(a.Z*b.X) - float64(a.X*b.Z), float64(a.X*b.Y) - float64(a.Y*b.X)}
}

// Bounds is a box aligned with the axes.
type Bounds struct{ Min, Max Vec3 }

func (b Bounds) valid() bool {
	return b.Min.finite() && b.Max.finite() && b.Min.X < b.Max.X && b.Min.Y < b.Max.Y && b.Min.Z < b.Max.Z
}

// Transform places a solid in the world: the local point p lands on
// Origin + p.X·Axes[0] + p.Y·Axes[1] + p.Z·Axes[2]. The axes carry the
// rotation and any scale. Zero axes are those of the world, so a Transform
// with only an Origin moves a solid without turning it.
type Transform struct {
	Axes   [3]Vec3
	Origin Vec3
}

func (t Transform) apply(p Vec3) Vec3 {
	if t.Axes == [3]Vec3{} {
		return t.Origin.add(p)
	}
	return t.Origin.add(t.Axes[0].scale(p.X)).add(t.Axes[1].scale(p.Y)).add(t.Axes[2].scale(p.Z))
}

// SolidShape says which fields of a Solid describe it.
type SolidShape uint8

const (
	SolidBox     SolidShape = iota // HalfExtents
	SolidSphere                    // Radius
	SolidCapsule                   // Radius, Height: a segment along local Y, centred
	// SolidMesh is the triangles Indices of Vertices. Each is a surface
	// with no inside, walkable on the side from which its corners run
	// counter-clockwise, as in glTF.
	SolidMesh
	// SolidGround is a height field, solid from its surface down: sample
	// (i, j) is Heights[j*Width+i], at local (i·Spacing, height, j·Spacing).
	// Each cell is two triangles split from its lower X and Z corner to its
	// higher one, as the physics ground is.
	SolidGround
)

// Solid is static level geometry that a mesh is baked from, the shape of a
// static collider. Apply the collider's scale to the Transform or, for a
// sphere and a capsule, to Radius and Height.
type Solid struct {
	Shape     SolidShape
	Transform Transform

	HalfExtents    Vec3
	Radius, Height float64

	Vertices []Vec3
	Indices  []int32

	Spacing      float64
	Width, Depth int
	Heights      []float64

	// Area is the kind of ground on top, as in Grid areas; "" is plain.
	Area string
	// Unwalkable keeps agents off the top: a wall, a table.
	Unwalkable bool
}

// rasterMode says how a solid's triangles fill the height field.
type rasterMode uint8

const (
	rasterSurface rasterMode = iota // each triangle is a thin surface
	rasterConvex                    // the triangles bound one convex solid
	rasterGround                    // each triangle is solid down to the floor of the field
)

// vtri is a triangle in voxels: cells along X and Z, layers along Y, all
// counted from the minimum corner of the mesh bounds.
type vtri struct {
	v    [3]Vec3
	walk bool
}

type preparedSolid struct {
	mode     rasterMode
	area     uint8 // 1 plus the kind; 0 where nothing stands
	tris     []vtri
	min, max Vec3 // in voxels
}

// Sphere and capsule are cut into this many rings and segments. A cell of
// a sixth of the radius sees under 2 % of the radius lost on the equator.
const (
	sphereRings    = 8
	sphereSegments = 16
)

func (s *Solid) check() error {
	t := s.Transform
	if !t.Origin.finite() || !t.Axes[0].finite() || !t.Axes[1].finite() || !t.Axes[2].finite() {
		return fmt.Errorf("transform is not finite")
	}
	switch s.Shape {
	case SolidBox:
		h := s.HalfExtents
		if !h.finite() || h.X < 0 || h.Y < 0 || h.Z < 0 {
			return fmt.Errorf("invalid half extents %v", h)
		}
	case SolidSphere, SolidCapsule:
		if !finite(s.Radius) || !finite(s.Height) || s.Radius < 0 || s.Height < 0 {
			return fmt.Errorf("invalid radius %v or height %v", s.Radius, s.Height)
		}
	case SolidMesh:
		if len(s.Indices)%3 != 0 {
			return fmt.Errorf("%d indices do not make triangles", len(s.Indices))
		}
		for _, i := range s.Indices {
			if i < 0 || int(i) >= len(s.Vertices) {
				return fmt.Errorf("index %d outside %d vertices", i, len(s.Vertices))
			}
		}
		for _, v := range s.Vertices {
			if !v.finite() {
				return fmt.Errorf("vertex %v is not finite", v)
			}
		}
	case SolidGround:
		if s.Width < 2 || s.Depth < 2 || s.Width > 4097 || s.Depth > 4097 || len(s.Heights) != s.Width*s.Depth {
			return fmt.Errorf("ground of %d by %d samples has %d heights", s.Width, s.Depth, len(s.Heights))
		}
		if !finite(s.Spacing) || s.Spacing <= 0 {
			return fmt.Errorf("invalid ground spacing %v", s.Spacing)
		}
		for _, h := range s.Heights {
			if !finite(h) {
				return fmt.Errorf("ground height %v is not finite", h)
			}
		}
	default:
		return fmt.Errorf("unknown shape %d", s.Shape)
	}
	return nil
}

// triangles returns the solid's triangles in world space, and how they
// fill the field.
func (s *Solid) triangles() ([][3]Vec3, rasterMode) {
	var local [][3]Vec3
	mode := rasterConvex
	switch s.Shape {
	case SolidBox:
		h := s.HalfExtents
		var c [8]Vec3
		for i := range c {
			c[i] = Vec3{h.X, h.Y, h.Z}
			if i&1 == 0 {
				c[i].X = -h.X
			}
			if i&2 == 0 {
				c[i].Y = -h.Y
			}
			if i&4 == 0 {
				c[i].Z = -h.Z
			}
		}
		for _, f := range [6][4]int{{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}} {
			local = append(local, [3]Vec3{c[f[0]], c[f[1]], c[f[2]]}, [3]Vec3{c[f[0]], c[f[2]], c[f[3]]})
		}
	case SolidSphere, SolidCapsule:
		half := 0.0
		if s.Shape == SolidCapsule {
			half = float64(s.Height * 0.5)
		}
		// Rings from the top pole to the bottom one; a capsule repeats the
		// equator, once on each end of its segment.
		var rings [][sphereSegments]Vec3
		for i := 0; i <= sphereRings; i++ {
			sin, cos := exact.Sincos(math.Pi * float64(i) / sphereRings)
			offsets := []float64{half}
			if i > sphereRings/2 {
				offsets[0] = -half
			} else if i == sphereRings/2 && half > 0 {
				offsets = append(offsets, -half)
			}
			for _, off := range offsets {
				var ring [sphereSegments]Vec3
				for j := range ring {
					ps, pc := exact.Sincos(2 * math.Pi * float64(j) / sphereSegments)
					ring[j] = Vec3{float64(s.Radius * float64(sin*pc)), float64(s.Radius*cos) + off, float64(s.Radius * float64(sin*ps))}
				}
				rings = append(rings, ring)
			}
		}
		for i := 1; i < len(rings); i++ {
			a, b := &rings[i-1], &rings[i]
			for j := range sphereSegments {
				k := (j + 1) % sphereSegments
				local = append(local, [3]Vec3{a[j], b[j], b[k]}, [3]Vec3{a[j], b[k], a[k]})
			}
		}
	case SolidMesh:
		mode = rasterSurface
		for i := 0; i+2 < len(s.Indices); i += 3 {
			local = append(local, [3]Vec3{s.Vertices[s.Indices[i]], s.Vertices[s.Indices[i+1]], s.Vertices[s.Indices[i+2]]})
		}
	case SolidGround:
		mode = rasterGround
		at := func(i, j int) Vec3 {
			return Vec3{float64(float64(i) * s.Spacing), s.Heights[j*s.Width+i], float64(float64(j) * s.Spacing)}
		}
		for j := 0; j+1 < s.Depth; j++ {
			for i := 0; i+1 < s.Width; i++ {
				p00, p10, p01, p11 := at(i, j), at(i+1, j), at(i, j+1), at(i+1, j+1)
				local = append(local, [3]Vec3{p00, p11, p10}, [3]Vec3{p00, p01, p11})
			}
		}
	}
	for i := range local {
		for k := range 3 {
			local[i][k] = s.Transform.apply(local[i][k])
		}
	}
	return local, mode
}

// prepare puts the solid in voxels and decides which of its triangles are
// flat enough to stand on. cos2 is the square of the cosine of the
// steepest walkable slope.
func (s *Solid) prepare(st *meshSetup, area uint8, cos2 float64) preparedSolid {
	world, mode := s.triangles()
	p := preparedSolid{mode: mode, area: area, tris: make([]vtri, 0, len(world))}
	if s.Unwalkable {
		p.area = 0
	}
	var centre Vec3
	if mode == rasterConvex {
		centre = s.Transform.apply(Vec3{})
	}
	first := true
	for _, w := range world {
		n := w[1].sub(w[0]).cross(w[2].sub(w[0]))
		switch mode {
		case rasterConvex: // face away from the centre, whatever the winding
			mid := w[0].add(w[1]).add(w[2]).scale(1.0 / 3)
			if n.dot(mid.sub(centre)) < 0 {
				n = n.scale(-1)
			}
		case rasterGround:
			n.Y = math.Abs(n.Y)
		}
		t := vtri{walk: n.Y > 0 && float64(n.Y*n.Y) >= float64(cos2*n.dot(n))}
		for k, v := range w {
			t.v[k] = st.voxel(v)
			if first {
				p.min, p.max, first = t.v[k], t.v[k], false
			}
			p.min = Vec3{min(p.min.X, t.v[k].X), min(p.min.Y, t.v[k].Y), min(p.min.Z, t.v[k].Z)}
			p.max = Vec3{max(p.max.X, t.v[k].X), max(p.max.Y, t.v[k].Y), max(p.max.Z, t.v[k].Z)}
		}
		// The faces of a solid that stand on edge add nothing to its
		// columns but a cell beyond, when they lie on the side of one.
		e, f := t.v[1].sub(t.v[0]), t.v[2].sub(t.v[0])
		if mode == rasterConvex && float64(e.X*f.Z) == float64(e.Z*f.X) {
			continue
		}
		p.tris = append(p.tris, t)
	}
	return p
}
