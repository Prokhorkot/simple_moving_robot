# Design Notes

See [README.md](../README.md) for setup, launch commands, and current defaults.

## Playground and robot lifecycle

- The playground owns occupancy, robot positions, move processing, and round outcomes. The robot node sends input over ROS 2, and the renderer draws snapshots. This keeps the input and display independent of simulation state. The robot's terminal thread waits in `poll()` for keyboard input or a pipe notification. A separate thread spins ROS and signals the pipe on round end or when it stops spinning.
- Each cell has one optional occupant ID. Robots and barriers share the same ID sequence, and membership in the robot position map identifies robots. The outgoing grid includes the occupant type so the renderer can choose a symbol without maintaining its own robot registry. The wire value `0` represents an empty cell.
- Movement and scrolling have independent timers. The move tick drains a FIFO of robot commands and checks destinations against both the start-of-tick and pending occupancy. Scrolls advance a circular row offset and reset just the new top row, so existing cells and their trails move down without being copied row by row.
- A scroll lifts robots, rotates the rows, and tries to place the robots back at their logical positions under the same playground lock. A barrier at a robot's position ends its round. The playground removes that robot's state and sends a round-ended event. Its barrier stays in place, and the robot exits without making a duplicate removal request.
- Registration uses the preferred position if it is free and in bounds. The fallback collects all free positions and chooses one uniformly, so registration terminates even on a full grid. Departure trails are keyed by robot ID and store a steady-clock timestamp. Both moves and scrolls record departures, which keeps trails aligned with the scrolling field and lets each visit age independently of either timer.

## Snapshot coordinates and LiDAR input

- Grid snapshots use logical row order with `x` going right and `y` down. The playground applies its circular offset when exporting. Snapshot consumers index with `y * width + x`, and the inverse yields `x = index % width` and `y = index / width`. This mapping works for rectangular and scrolled grids.
- The renderer uses `PlaygroundSnapshot` for occupancy, object types, and trails. The LiDAR node validates the incoming grid dimensions and length, packs occupancy into `ObsticleSnapshot` with `std::vector<bool>`, and finds the configured robot in the same pass. Its `ScanInput` pairs that snapshot with the robot position. The compact model input keeps ray tracing independent of ROS and rendering data.
- The subscriber uses depth 1 and replaces the cache with the latest immutable `ScanInput`. A malformed grid or missing robot clears it. Two mutually exclusive callback groups on a two-thread executor let grid updates and scan ticks overlap while each callback runs one instance at a time. The timer copies the shared pointer under the cache mutex and releases the lock before scanning and publishing. An active scan therefore keeps its original input alive while the subscriber updates the cache.

## Discrete rays and publication

- Precomputed Bresenham paths let the scanner reuse the same cell offsets on each tick. Endpoints are rounded to cells. Ray zero points right and positive angles turn toward screen-up. Different angles may cross the same cells on a discrete grid, and each angle still gets its own reading.
- Each ray skips the origin and checks its bounds before indexing. Within the configured range, the first occupied cell or the first out-of-bounds cell counts as a hit. Both use the center-to-center distance in meters, which gives grid edges and occupied cells the same distance rule. Trails leave occupancy unchanged, and a miss returns positive infinity.
- OpenMP assigns rays to workers, and each ray writes to its own slot in the pre-sized range vector. Keeping ray order independent of worker order preserves angle order and the same results across worker counts. The scan timer publishes after those workers finish.
- The output is a `LaserScan` on `/robot_<id>/scan` with frame ID `robot_<id>/laser`. The frame and angular metadata describe the scan relative to the sensor. The node timestamps acquisition at the start of the scan and sets `time_increment` to zero because all rays share the same snapshot. The configured rate controls scan ticks and can reuse a snapshot when grid updates arrive more slowly.

## Issue history and follow-up

- [Issue #2](https://github.com/Prokhorkot/simple_moving_robot/issues/2) is closed. Its original setup used `/robot/<id>/scan`, 10 Hz, 0.25 m per cell, and described edge hits at the boundary. The implementation uses `/robot_<id>/scan` because ROS topic segments must start with a valid nonnumeric character, defaults to 100 Hz and 1 m per cell, and measures virtual edge hits to the out-of-bounds cell center. Use the README and code for current behavior.
- The LiDAR build and live ROS checks were exercised on Lyrical. The Humble instructions are retained for Ubuntu 22.04. The remaining compatibility check for the LiDAR changes from [issue #2](https://github.com/Prokhorkot/simple_moving_robot/issues/2) is a fresh Humble build followed by the README's scan smoke test.
