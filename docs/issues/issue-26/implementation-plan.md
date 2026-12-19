# Issue #26 · Euclidean clustering and neighbour search

## 1. Class and public API

Add `moving_robot::perception::EuclideanClustering` as a C++20 model. It takes 2D Cartesian points in meters and returns the groups connected by a configurable Euclidean distance.

| Member | Contract |
| --- | --- |
| `EuclideanClustering(double cluster_tolerance, std::size_t minimum_size, double delta_theta = 0.0, double alpha = 1.5)` | Store the base tolerance in meters, minimum cluster size in points, and scale for the fixed angular increment in radians. A zero increment or alpha uses the base tolerance for every pair. |
| `std::vector<Cluster> cluster(std::span<const Point2D> points) const` | Use the KD-tree to return connected components that meet `minimum_size`. A point is eligible when both coordinates are finite. An empty input returns an empty result. |
| `std::vector<Cluster> cluster(std::span<const Point2D> points, SearchBackend backend) const` | Select `SearchBackend::kd_tree` or `SearchBackend::brute_force` explicitly. |
| `using Cluster = std::vector<Point2D>` | Return points by value so the result owns its data. |

Use the shared `Point2D` aggregate with coordinates in meters relative to the sensor. Keep the queue and visit state local to each `cluster()` call.

### Neighbour search methods

| Method | Responsibility |
| --- | --- |
| `prepare(std::span<const Point2D> points)` | Run once before BFS. Brute force stores the borrowed span. The KD-tree stores the same span and builds its tree over point indices. Preparing a second cloud replaces the previous cloud and any derived search state. |
| `find_neighbours(std::size_t query_index, SearchCriteria criteria) const` | Read the query coordinates from the prepared cloud at `query_index`. For `Radius{radius}`, return indices in ascending order for every point at or within the radius, including the query point. The radius is supplied per query. `KNearest` currently returns an empty list. |
| `cluster(std::span<const Point2D> points) const` | Own the compact cloud of finite points, their adaptive radii, and BFS state. Use returned indices to look up candidate points and radii, apply the pair tolerance, and assemble clusters. |

`prepare()` copies only the span, a view of the existing cloud. The cloud stays alive and unchanged through the last query. Each KD-tree node keeps the point's index plus its subtree bounds, and reads the point coordinates through that index. The KD-tree may reorder its index array during construction. The cloud stays in scan order, so `points[i]`, `search_radii[i]`, and `visited[i]` refer to the same eligible point. See the [KD-tree design](kd-tree-design.md) for tree construction and subtree pruning.

## 2. Distance and connectivity

The scan projection computes a Cartesian point for each LiDAR return it accepts. For beam index $i$, angle increment $\Delta\theta$, and measured range $r_i$,

$$
\theta_i = \theta_{\min} + i\Delta\theta, \qquad
(x_i, y_i) = (r_i\cos\theta_i,\ r_i\sin\theta_i).
$$

For each point $p_i$, precompute its search radius $R_i$ from its range $r_i = \operatorname{hypot}(x_i, y_i)$. Here $b$ is `cluster_tolerance`, $\alpha$ is `alpha`, and $\Delta\theta$ is the fixed `delta_theta` supplied to the model.

$$
R_i = b + \alpha\,|\Delta\theta|\,r_i.
$$

Two points share an edge when their Euclidean distance passes the nearer point's tolerance.

$$
d(p_i, p_j) = \sqrt{(x_j-x_i)^2+(y_j-y_i)^2} \leq \min(R_i, R_j).
$$

The increment is the same for every pair. Cap computed radii at the largest finite `double`. Use `std::hypot(x_j - x_i, y_j - y_i)` to compute the distance. Any two eligible points can be neighbors regardless of beam order, the number of missing beams between them, or the wraparound in a full turn.

A cluster is a connected component of this graph. For example, with a fixed tolerance of 1 m, the points $(0,0)$, $(1,0)$, and $(2,0)$ form one cluster. Both outer points can reach each other through the middle point even though they are 2 m apart. Apply the minimum size to the whole component after traversal.

## 3. Detailed implementation steps

1. **Collect eligible points and prepare the search.** Copy points whose `x` and `y` coordinates are both finite into a compact list, preserving input order. Precompute a search radius and allocate a visited flag for each entry. Pass a borrowed span of that list to `prepare()`.
2. **Seed a component.** Walk the compact list in order. At each unvisited index, mark it visited, enqueue it, and start an empty component.
3. **Expand the component with a FIFO queue.** Pop the oldest index and append its point to the component. Query `find_neighbours()` with the popped index and its search radius. When an unvisited candidate has a smaller radius, check the distance against that radius too. Mark each accepted candidate visited immediately and enqueue it.
4. **Filter by size.** When the queue is empty, skip the component if `component.size() < minimum_size`. Otherwise, move it into the result. Keep the visited flags set in both cases and continue the seed loop until every eligible point has been visited.

Repeating a call with the same point coordinates in the same order and the same settings produces the same result order. Components are emitted in order of their first input index, and members within each component are emitted in BFS order. For $m$ input points and $n$ eligible points, brute-force clustering takes $O(m + n^2)$ time because every neighbour query scans the compact list once. The compact list, radii, visited flags, queue, current neighbour list, and output take $O(n)$ space.

## 4. Preprocessing and search flow

```mermaid
flowchart TD
    A["cluster: collect finite points in scan order and compute radii"] --> B["prepare: borrow the compact cloud"]
    B --> C["Brute force: store the span"]
    B --> D["KD-tree: build nodes over point indices"]
    C --> E["BFS: pop query index q"]
    D --> E
    E --> F["find_neighbours: return indices within radius R_q"]
    F --> G{"Candidate unvisited and within both radii?"}
    G -->|Yes| H["Mark candidate visited and enqueue its index"]
    G -->|No| I["Skip this candidate"]
    H --> J{"More candidates?"}
    I --> J
    J -->|Yes| G
    J -->|No| K{"BFS queue contains another point?"}
    K -->|Yes| E
    K -->|No| L["Keep the component if it meets the minimum size"]
```

Consider a return near the edge of a cluster. If it is 0.8 m from a cluster member whose search radius is 1.0 m, the search returns its index. If its own radius is only 0.6 m, BFS skips that connection and leaves the point eligible for a later query or a new seed. A connection at exactly the smaller radius is accepted. The box drawn in RViz is computed from the finished cluster.

## 5. Verification cases

| Case | Expected result |
| --- | --- |
| Empty input or only non-finite points | No clusters. |
| Two points exactly 1 m apart with a 1 m threshold | One component containing both points. |
| Points at `(0, 0)` and `(0.8, 0.8)` with a 1 m threshold | Two components when the minimum size is one. |
| Three points in the chain from section 2 | One component of size three. |
| Nearby points separated by a distant point in input order | The nearby points belong to the same component. |
| One isolated point and one connected pair with a minimum size of two | Only the pair is returned. |
| Multiple points can discover the same neighbor | The neighbor appears once in its component. |
| Prepare a second cloud on the same search object | Query and result indices refer to the second cloud. |
| Equal gaps at different ranges with a fixed increment | The nearby pair can split while the farther pair joins. |
| A gap between a near and a far point exceeds the nearer radius | The points stay separate in either input order. |
| Zero increment or alpha | The base tolerance applies to every pair. |
| Non-positive or non-finite base tolerance, zero minimum size, non-finite increment, or negative or non-finite alpha | The constructor throws `std::invalid_argument`. |
