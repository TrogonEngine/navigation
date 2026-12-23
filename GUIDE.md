# Pathfinding and crowds

Find paths across grids and steer crowds along them. Areas can cost more, doors can close, and links cover jumps, ladders and teleports. The same input gives the same result to the last bit.

## Install

```sh
go get github.com/trogonengine/navigation@latest
```

Needs Go 1.27 or later. The package name is `nav`.

## Route a guard across a wall

Run this [example](example_test.go) from the repository root with Go 1.27 or later.

```sh
go test -v -run '^Example$' .
```

The guard avoids expensive mud and jumps over the wall. The return path is unreachable because the jump only goes one way.

## Find a path

This room has a wall down column 2. Its only opening is at row 2. Closing that cell changes the route for the next search and leaves the original grid available to searches already in progress.

```go
package main

import (
	"fmt"

	"github.com/trogonengine/navigation"
)

func main() {
	wall := nav.Rect{Min: nav.Cell{X: 2}, Max: nav.Cell{X: 2, Z: 1}}
	room, err := nav.Bake(5, 3, 0, []nav.Rect{wall})
	if err != nil {
		panic(err)
	}
	closed, err := room.WithDoor(10, []nav.Cell{{X: 2, Z: 2}}, false)
	if err != nil {
		panic(err)
	}
	start, goal := nav.Cell{}, nav.Cell{X: 4}
	fmt.Println(room.Find(start, goal).Partial)   // false
	fmt.Println(closed.Find(start, goal).Partial) // true
}
```

The [example](example_test.go) adds mud, a jump and an agent that walks the path.

## What to call

| To | Call |
| --- | --- |
| Find a path, or the way to the closest cell in reach | `Grid.Find` |
| Make the grid of terrain, with its cliffs and water | `BakeTerrain` |
| Open and close doors | `Grid.WithDoor` |
| Price ground per agent, or forbid it | `Grid.WithAreas`, `NewProfile`, `Grid.Query` |
| Add jumps, ladders and teleports, one-way or both ways | `Grid.WithLinks`, `Grid.WithLink`; `Path.Hops` says where to play the action |
| Join two rooms by a doorway or a link | `Stitch`, `Bridge` |
| Plan across overlapping surfaces | `NewLevelPlan`, `SetRoom`, `SetAccess`, `Find` |
| Learn why a path falls short | `Path.Failure` |
| Spread a search over several ticks | `Grid.Search`, then `Search.Step(n)`; the path is the one `Query` gives |
| Keep the fewest waypoints, in continuous coordinates | `Grid.Smooth` |
| Walk many agents around each other | `NewCrowd`, `Crowd.Step` |
| Bake a navigation mesh from level geometry | `BakeMesh`; `colliders.Solid` and `colliders.Ground` convert physics colliders |
| Re-bake the tiles a moved collider reaches | `Mesh.Rebake` |
| Find a path, cast a ray or snap a point on a mesh | `MeshQuery.Find`, `MeshQuery.Raycast`, `Mesh.Nearest` |
| Reuse recent corridors | `NewPathCache`, `MeshQuery.Cache` |

## Grids and costs

Each grid covers one elevation on the XZ plane. [`Bake`](grid.go) takes width, height, clearance and solid rectangles. Coordinates start at zero and include both corners of a rectangle. Clearance expands obstacles along both axes, clipped to the grid.

Every `With` method returns a new grid. `WithDoor` updates only the listed cells. Use a tick at least as large as the last door or link update. To recheck a segment after a door changes, call `Grid.Clear` on the new grid. It checks both neighbours at an exact corner.

A step costs the mean of its two cells, one on plain ground. `Path.Cost` measures the original route before smoothing. `Grid.Find` charges every area like plain ground. Use `Grid.Query` for agent-specific costs.

## When a route falls short

- Check `Path.Partial` and `Path.Failure` before following a route. A blocked start or an endpoint outside a single grid gives no waypoints. For an unreachable goal, `Grid.Find` can return a usable prefix. To request that behaviour with `Grid.Query`, set `Closest`.
- Searches expand at most 20,000 nodes by default. Raise `Query.Limit` for costly areas on large grids. Search memory is pooled and follows the ground a search covers, not the size of the map. Above 262,144 cells, `Find` and other `Closest` queries still search up to the limit for an unreachable goal. Without `Closest`, `Grid.Query` fails at once, as on smaller grids.
- [`Stitch`](stitch.go) joins adjacent door cells in world coordinates. `Bridge` joins nonadjacent cells by a link. Both rooms share one search budget. Keep the start in the first room and the goal in the second. If the second room has a zero `Grid` or the goal lies outside it, `Seam.Find` stops at the exit if it can reach it.

## Overlapping surfaces

A [LevelPlan](levels.go) keeps each grid on a named surface within a region. It never joins the two cells directly above one another unless you give it an explicit access. Use a plan per trip, from one goroutine.

~~~go
road := nav.LevelID{Region: "river", Level: "road"}
deck := nav.LevelID{Region: "river", Level: "deck"}
query := nav.LevelQuery{
    Start: nav.LevelPoint{Surface: road}, Goal: nav.LevelPoint{Surface: deck},
    HeightCM: 180, MaxStepCM: 35,
}
plan, err := nav.NewLevelPlan(query, []nav.Access{{
    From: nav.LevelPoint{Surface: road, Cell: nav.Cell{X: 3}},
    To: nav.LevelPoint{Surface: deck, Cell: nav.Cell{X: 3}},
    Kind: "stairs", TwoWay: true, Cost: 4, StepCM: 18, ClearanceCM: 210,
}})
if err != nil { return err }
if err := plan.SetRoom(road, roadRoom); err != nil { return err }
before := plan.Find() // stops before the stairs if the deck is absent
if err := plan.SetRoom(deck, deckRoom); err != nil { return err }
after := plan.Find() // reuses the walk on the road
~~~

Use world cells for access endpoints and local cells when baking each room. The game supplies grids for the agent's footprint, step and headroom, plus the largest step and minimum overhead clearance along each connection. Use the same cell scale across levels. A two-way access assumes the same limits and price in both directions. For different costs, define two one-way accesses.

Walk each leg on its own surface and take only its indicated exit. A final exit of −1 means stop. When the reason is `Unloaded`, request `Missing` and replan after loading. A partial route never charges for or traverses the missing connection. Call `SetRoom(id, nav.Room{})` to unload a surface. Replace a room after a door or terrain change, or call `SetAccess(index, false)` to close a connection. Call `Find` again before moving. Start a new plan if the agent moved or its profile changed.

The planner compares complete routes by cost, preferring earlier discoveries on ties. Without a complete route it can return the cheapest reachable frontier whose remaining levels are connected ignoring grid obstacles. Each call limits new grid expansions. Exhaustion yields no route. The plan caches walks between endpoints, which can take quadratic space in the number of endpoints in a room. Use a small set of relevant regions. [Tests](levels_test.go) exercise alternate exits, reloading and impassable stairs.

## Crowds

The caller owns the [agents](crowd.go) and moves them by the `Velocity` that `Crowd.Step` picks. Positions and radii are in cells. Centres stay on open cells, so bake the clearance from walls into the grid; `Radius` only counts towards other agents. An agent that waits at a link reports `AtLink` until `Resume`, and one without progress reports `Stuck`. Agents who share a goal fill the road up to it: `Arrived` means at the end, or up against others who arrived there before, so a goal with many agents has a queue, not `Stuck` ones. Agents at rest step aside for those who want through, and one carried away from its goal walks back, so `Arrived` can turn into `Moving` again. Walls stop a crowded agent, areas do not: others may push it into a forbidden one. Results are the same to the last bit whatever the order of the agents, and a copy of the agents is a checkpoint.

### Opposing pedestrians

For walking on plain ground, use `Grid.PedestrianTrail` with the agent’s radius. Plan every participant this way. Continue calling `Crowd.Step` and advancing the agents, including the people in line.

```go
path := grid.Find(person.Position.Cell(), destination.Cell())
if path.Partial {
    return fmt.Errorf("walk to %v failed (%v)", destination, path.Failure.Reason)
}
route, err := grid.PedestrianTrail(path, person.Position, destination, person.Radius)
if err != nil {
    return err
}
person.Follow(route)
```

The planner looks for straight, one-cell-wide passages with room for a turn at both ends. Each approach needs two open rows of three cells across the path. The waiting bay sits to one side of the opening to keep the exit clear. Other stretches use ordinary steering. This planner accepts radii above zero and up to 0.45 cells, leaving room to turn. Use `Smooth` for links and weighted ground. The grid still defines clearance from walls. For extra separation between neighbours set `CrowdConfig.Padding` in cells per agent.

The front of the longest-waiting line enters first, with ties broken by stable ID. Up to four people follow in a group. An opposing line ready at handover gets the next turn. A fixed occupant or a closed cell blocks admission. A person may spend considerable time waiting at a busy passage. `Agent.Waiting` counts seconds in the approach queue, and `Agent.Batch` records the position in the active group. Save both with the route and the other agent fields. Recheck connectivity if the grid changes, and let a queue resume when temporary obstacles move.

## Navigation meshes

A [Mesh](navmesh.go) covers the ground of a 3D level with convex polygons, for one size of agent. [`BakeMesh`](navmesh.go) builds it from `Solid`s: boxes, spheres, capsules, triangle meshes and height fields, each placed by a `Transform`. The [colliders](colliders/colliders.go) package makes them from the static colliders and grounds of the physics contract. Triggers and kinematic colliders are left out.

~~~go
mesh, err := nav.BakeMesh(nav.MeshConfig{
    Bounds:   nav.Bounds{Min: nav.Vec3{Y: -1}, Max: nav.Vec3{X: 64, Y: 8, Z: 64}},
    CellSize: 0.1, CellHeight: 0.1,
    AgentRadius: 0.3, AgentHeight: 1.8, MaxClimb: 0.35, MaxSlope: math.Pi / 4,
}, solids)
if err != nil { return err }
query := nav.MeshQuery{Profile: guard, Cache: nav.NewPathCache(64)}
path := query.Find(mesh, from, to)
if path.Partial {
    return fmt.Errorf("no way to %v (%v)", to, path.Reason)
}
walk(path.Points) // corners, both ends included
~~~

The bake works as Recast does. It voxelizes the solids, then keeps the tops that are flat enough, have room above for the agent and lie beyond its radius from any edge. A step no higher than `MaxClimb` joins two tops; anything higher is a wall or a drop. The remaining ground splits into regions, and their simplified outlines become polygons of up to six corners. Walls keep the agent's radius from solids, give or take a cell and `MaxEdgeError` cells. A mesh face counts as ground on the side from which its corners turn counter-clockwise, as in glTF. Give a solid an `Area` to price its top through a `Profile`, or mark it `Unwalkable` to keep agents off it.

The mesh is baked in square tiles of `TileSize` cells. When a collider moves, is added or is removed, call `Rebake` with all the solids and the bounds of the change: before and after a move. It rebuilds only the tiles in reach and returns a new mesh, leaving the old one as it was. The same solids and configuration bake the same bytes of `MarshalBinary` on every processor, and a rebaked tile matches a fresh bake.

`MeshQuery.Find` snaps both ends to the mesh within `Extents`, runs A* over the polygons, and pulls a string through the corridor. Corners of the path touch walls and polygon corners. A path that cannot reach the goal ends at the closest point the search reached; `Reason` says why. Searches start and end at the centres of their polygons, so the corridor depends on the two polygons alone. A `PathCache` reuses it for any points in the same pair, until a tile the search touched is rebaked. A query reuses its memory, so a warm one allocates nothing. Use one query per goroutine.

Not yet built: links for jumps, ladders and doors between polygons; obstacles that move without a rebake; a detail mesh, so heights inside a polygon that spans a bend between a slope and flat ground are only approximate; crowds on meshes; and loading a mesh from its bytes.

## Test

```sh
GOWORK=off CGO_ENABLED=0 go test -short ./...
```

## Releases and license

Trogon is before 1.0, so a release can change an API or a file format in place. Each module has its own [version](VERSION) and tag. The [SDK](https://trogonengine.github.io/docs/trogon/) tests updates before it adopts them. See the [release policy](https://trogonengine.github.io/docs/trogon/versions/).

No license has been chosen for this module yet.
