# Trogon Navigation

Find paths across grids and navigation meshes, route around obstacles and steer crowds through doors and linked rooms.

[Go packages](https://trogonengine.github.io/docs/guides/modules/#navigation) · [All modules](https://trogonengine.github.io/docs/modules/) · [Changelog](https://trogonengine.github.io/docs/changelogs/navigation/)

## Route a guard across a wall

Run this [example](example_test.go) from the repository root with Go 1.27 or later.

```sh
go test -v -run '^Example$' .
```

The guard avoids expensive mud and jumps over the wall. The return path is unreachable because the jump only goes one way.

[Install](GUIDE.md#install) · [Find a path](GUIDE.md#find-a-path) · [Crowds](GUIDE.md#crowds) · [Navigation meshes](GUIDE.md#navigation-meshes)
