# Trogon Navigation

Find paths on the XZ plane with deterministic four-neighbour A*. Each grid covers one elevation. The package name is `nav`.

## Close a doorway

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

## Work with a route

- [`Bake`](grid.go) takes width, height, clearance and solid rectangles. Coordinates start at zero and include both corners of a rectangle. Clearance expands each obstacle along both axes, clipped to the grid. `WithDoor` updates only the listed cells. Use a tick at least as large as the last door update.
- `Path.Cells` contains smoothed waypoints. `Grid.Clear` checks the segment between two cell centres, including both neighbours at an exact corner. Use it to recheck a segment after a door changes.
- Check `Path.Partial` before treating the goal as reached. A blocked start or an endpoint outside the grid gives an empty path. An unreachable goal or the limit of 20,000 expansions can leave a usable prefix. `Expanded` counts search expansions.
- [`Stitch`](stitch.go) takes two rooms and adjacent exit and entry cells in world coordinates. The route keeps both door cells and shares one search budget across the rooms. A destination with a zero `Grid` represents an unloaded room. The route then stops at the exit if it can reach it.

## Test

Run the [door, seam and search tests](grid_test.go) from this repository with Go 1.27.1.

```sh
GOWORK=off CGO_ENABLED=0 go test ./...
```

[Trogon SDK](https://github.com/TrogonEngine/trogon) · No project-wide license selected.

## Releases

This module has its own [version](VERSION). A release tag must match that file. The [SDK](https://github.com/TrogonEngine/trogon) tests compatible updates before adopting them.

[Changelog](CHANGELOG.md) · [Release policy](https://github.com/TrogonEngine/trogon/blob/main/docs/versions.md)
