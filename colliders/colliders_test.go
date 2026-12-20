package colliders_test

import (
	"math"
	"testing"

	"github.com/go-gl/mathgl/mgl32"
	"github.com/trogonengine/core/contracts/physics"
	"github.com/trogonengine/core/exact/exacttest"
	nav "github.com/trogonengine/navigation"
	"github.com/trogonengine/navigation/colliders"
)

func TestSameOnEveryProcessor(t *testing.T) { exacttest.Check(t, []string{"."}) }

// A room of static colliders: a ground, a box wall and a
// sphere rock. The trigger and the kinematic door are left out.
func TestBakeFromColliders(t *testing.T) {
	heights := make([]float32, 9*9)
	ground := physics.Ground{Origin: mgl32.Vec3{0, 0, 0}, Spacing: 1.5, Width: 9, Depth: 9, Heights: heights, Layer: 1}
	solids := []nav.Solid{colliders.Ground(&ground)}
	wall := physics.DefaultCollider()
	wall.HalfExtents = mgl32.Vec3{0.25, 1, 2}
	// Scaled twice along X and moved to (6, 1, 6): 1 m thick.
	at := mgl32.Translate3D(6, 1, 6).Mul4(mgl32.Scale3D(2, 1, 1))
	s, ok := colliders.Solid(wall, at, nil)
	if !ok || s.Shape != nav.SolidBox || s.Transform.Axes[0].X != 2 || s.Transform.Origin != (nav.Vec3{X: 6, Y: 1, Z: 6}) {
		t.Fatalf("wall: %v %+v", ok, s)
	}
	solids = append(solids, s)
	rock := physics.DefaultCollider()
	rock.Shape, rock.Radius, rock.Center = physics.ShapeSphere, 0.5, mgl32.Vec3{0, 0.5, 0}
	s, ok = colliders.Solid(rock, mgl32.Translate3D(3, 0, 9).Mul4(mgl32.Scale3D(1, 3, 1)), nil)
	if !ok || s.Radius != 1.5 || math.Abs(s.Transform.Origin.Y-1.5) > 1e-9 {
		t.Fatalf("rock: %v %+v", ok, s)
	}
	solids = append(solids, s)
	trigger := physics.DefaultCollider()
	trigger.Trigger = true
	door := physics.DefaultCollider()
	door.Motion = physics.MotionKinematic
	for _, c := range []physics.Collider{trigger, door} {
		if _, ok := colliders.Solid(c, mgl32.Ident4(), nil); ok {
			t.Fatalf("%+v is level geometry", c)
		}
	}
	m, err := nav.BakeMesh(nav.MeshConfig{
		Bounds:   nav.Bounds{Min: nav.Vec3{Y: -1}, Max: nav.Vec3{X: 12, Y: 4, Z: 12}},
		CellSize: 0.2, CellHeight: 0.1, AgentRadius: 0.4, AgentHeight: 1.8, MaxClimb: 0.4, MaxSlope: math.Pi / 4,
	}, solids)
	if err != nil {
		t.Fatal(err)
	}
	var q nav.MeshQuery
	p := q.Find(m, nav.Vec3{X: 2, Z: 6}, nav.Vec3{X: 10, Z: 6})
	if p.Partial || len(p.Points) < 3 {
		t.Fatalf("path around the wall: %+v", p)
	}
}
