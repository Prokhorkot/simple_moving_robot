# Design Notes

See [README.md](../README.md) for setup, launch commands, and current defaults.

The C++ directories and namespaces group code into `common`, `simulation`, `sensors`, `control`, and `visualisation`. The simulation and LiDAR models use common positions and snapshots without ROS dependencies. The playground node passes the preferred spawn position to the simulation model, and the control node owns keyboard input and its wake pipe.

## Playground and robot lifecycle

- The playground owns occupancy, robot positions, and move processing. The robot node sends input over ROS 2, and the renderer draws snapshots. This keeps the input and display independent of simulation state. The robot's terminal thread waits in `poll()` for keyboard input or a pipe notification. A separate thread spins ROS and signals the pipe when it stops spinning or receives a round-ended event.
- Each cell has one optional occupant ID. Robots receive sequential IDs, and static terrain uses the reserved maximum ID. The outgoing grid includes the occupant type so the renderer can choose a symbol without maintaining its own robot registry. The wire value `0` represents an empty cell.
- The `Playground` constructor uses a seeded `EnvironmentGenerator` to fill the grid with polygon barriers. The generator's Chebyshev distance field governs placement and is released when construction finishes. The constructor accepts a seed and an `EnvironmentGeneratorConfig`.
- The move tick drains a FIFO of robot commands and checks destinations against both the start-of-tick and pending occupancy. The node's automatic scroll path is disabled. The model still supports manual scrolling with its circular row offset and Perlin road generator. The first manual scroll inserts the road row at global index `Height`. The node keeps advertising the round-ended topic for compatibility.
- Registration uses the preferred position if it is free and in bounds. The keyboard robot defaults to `(0, 0)`, the bottom-left cell. The fallback collects all free positions and chooses one uniformly, so registration terminates even on a full grid. Departure trails are keyed by robot ID and store a steady-clock timestamp. Each visit ages independently of the movement tick.

## Snapshot coordinates and LiDAR input

- Grid snapshots and ROS occupancy maps start at the bottom-left, with `x` going right and `y` up. The playground applies its circular offset when exporting. Snapshot consumers index with `y * width + x`, and the inverse yields `x = index % width` and `y = index / width`. This mapping works for rectangular and scrolled grids. The terminal renderer reads rows from the top for display. Rebuild and deploy the legacy `GridSnapshot` publisher and consumers together after changing row order.
- The terminal renderer uses the legacy snapshot for occupancy, object types, and trails. The LiDAR subscriber validates and caches the latest occupancy map. The scan timer keeps that map alive while the ray tracer borrows its cells through `ObsticleSnapshot`.
- The timer releases the cache mutex before asking TF2 for the robot base pose at the map timestamp. The TF listener can receive transforms while the timer waits up to 10 ms. TF2 may interpolate the pose at the requested time. The playground resends its cached robot poses with their original map timestamp alongside the markers, so a LiDAR started after registration can use the current map while the robot is idle. The playground's map and robot axes are aligned, and the laser shares the base pose. The scanner derives the starting cell from the map origin and resolution.

## Discrete rays and publication

- Precomputed DDA paths store each crossed cell and its entry distance from the center of the sensor cell. Ray zero points right and positive angles turn up. When a ray crosses a grid corner, it steps directly into the diagonal cell and ignores the two side cells touched only at that corner.
- Each ray skips the starting cell and checks bounds before indexing. The first occupied cell or grid exit at or within the configured maximum range gives a hit at the boundary crossing, in meters. Trails leave occupancy unchanged, and a miss returns positive infinity. The scan advertises half a cell as its minimum range so adjacent faces are visible.
- OpenMP assigns rays to workers, and each ray writes to its own slot in the pre-sized range vector. Keeping ray order independent of worker order preserves angle order and the same results across worker counts. The scan timer publishes after those workers finish.
- The output is a `LaserScan` on `/robot_<id>/scan` with frame ID `robot_<id>/laser`. The frame and angular metadata describe the scan relative to the sensor. The node uses the occupancy map timestamp and sets `time_increment` to zero because all rays share the same map. Consecutive timer ticks can reuse that map.

## Issue history and follow-up

- [Issue #2](https://github.com/Prokhorkot/simple_moving_robot/issues/2) is closed. The implementation uses `/robot_<id>/scan` because ROS topic segments must start with a valid nonnumeric character, and defaults to 100 Hz and 1 m per cell. DDA in [issue #12](https://github.com/Prokhorkot/simple_moving_robot/issues/12) measures hits at the obstacle or grid boundary.
- The LiDAR build and live ROS checks were exercised on Lyrical. The Humble instructions are retained for Ubuntu 22.04. The remaining compatibility check for the LiDAR changes from [issue #2](https://github.com/Prokhorkot/simple_moving_robot/issues/2) is a fresh Humble build followed by the README's scan smoke test.
