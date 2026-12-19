# Issue #26 · KD-tree radius search

## Interface

Add `KdTreeNeighbourSearch` to `neighbours_algorithms` as a second implementation of `NeighbourSearch`. Default-construct it and call `prepare(std::span<const Point2D>)` with finite points before querying. Each call replaces the borrowed cloud and rebuilds the tree from it. The caller keeps those points alive and unchanged through the last query. For `find_neighbours(query_index, Radius{radius})`, return every input index within the inclusive radius, including the query index and any distinct indices at the same coordinates. Sort the results by input index so BFS visits points in the same order as with brute force. `KNearest` returns an empty result in this step.

## Precomputation for one scan

1. In `EuclideanClustering::cluster()`, compact the finite points in scan order and compute each point's adaptive radius as in the [Euclidean clustering plan](implementation-plan.md). For a point $p_i = (x_i,y_i)$, the radius is $R_i = b + \alpha |\Delta\theta|\operatorname{hypot}(x_i,y_i)$, capped at the largest finite `double`. Here $b$ is the base tolerance and $\Delta\theta$ is the fixed scan increment.
2. Before seeding BFS, call `prepare()` to store the compact point span and build one tree over it. Start with an array of point indices. Use `std::nth_element` to select the median by $x$ at the root, by $y$ at the next level, and alternate at each level. Break coordinate ties by input index. Store the median point index at the node and recurse into the two index subranges. The input points and their corresponding radii stay in scan order.
3. Store the minimum and maximum $x$ and $y$ of each subtree in its node. Compute those bounds from the node's point and its children's bounds as construction returns. Empty subranges have no node. Median splits keep the tree balanced even when several points share a coordinate.

Reuse that tree for every point query in the scan. The tree owns its nodes and bounds. Clustering owns the radii, visited flags, and FIFO queue.

## Radius search during BFS

When BFS pops point $q$, call `find_neighbours(q, Radius{R_q})`. Traverse the tree starting at the root. For a subtree with bounds $[x_{\min},x_{\max}] \times [y_{\min},y_{\max}]$, compute the distance from the query to the closest point of that rectangle:

$$
d_x = \max(x_{\min}-q_x,\ 0,\ q_x-x_{\max}), \qquad
d_y = \max(y_{\min}-q_y,\ 0,\ q_y-y_{\max}).
$$

- Skip the subtree only if $\operatorname{hypot}(d_x,d_y) > R_q$. If the query circle touches or overlaps the bounds, inspect the subtree. This can require visiting both sides of a median split.
- For each inspected node, test its point with the same `std::hypot` comparison as brute force. Add its index when $d(q,p) \le R_q$. Apply the bounds check recursively to both children, then sort the result indices once before returning.
- In BFS, skip visited indices. For an unvisited candidate $p$, enqueue it only if $d(q,p) \le \min(R_q,R_p)$. The search already checked $R_q$, so BFS only needs a second distance check when $R_p < R_q$. Mark the candidate visited when enqueueing it. Each accepted point gets its own radius query when popped. Apply the minimum cluster size after the queue is empty.

Median selection takes expected $O(n\log n)$ build time and the tree uses $O(n)$ storage for $n$ points. A query that overlaps much of the tree can still inspect $O(n)$ nodes. Sorting $k$ returned indices costs $O(k\log k)$. Measure build and query time together when comparing with brute force.

## Points near a cluster border

Cluster membership is determined by connections to member points. The box drawn in RViz is computed after clustering and has no role in the search.

| Situation | What happens |
| --- | --- |
| A candidate lies outside the current component's outline, but an edge point is close enough under both radii. | Enqueue it and let it expand the component. The component grows through chains of accepted neighbours, including points beyond the seed's radius. |
| A candidate is close to the box edge, but every member point is too far away under the pair rule. | Leave it unvisited. It can later seed a different component or be reached from one. |
| A candidate lies within the query point's radius but outside its own smaller radius. | Skip this connection and leave the candidate unvisited. Another member may still provide a valid connection. |
| A candidate lies exactly at the smaller radius, or the query circle just touches a subtree bound. | Accept the pair at equality. Inspect a touching subtree because it may contain a point at that distance. |
| A sequence of points connects two groups through valid pairwise edges. | Return one cluster. A thin bridge is enough for Euclidean connected-component clustering. |

For example, if the query radius is 1.0 m, the candidate radius is 0.6 m, and the gap is 0.8 m, the KD-tree returns the candidate but BFS skips that connection. If another accepted point is 0.5 m from the candidate and has a radius of at least 0.5 m, its query can bring the candidate into the component.

## Verification

- Compare exact index lists against brute force for empty and singleton point sets, duplicate coordinates, points on the split axis, and circles that cross or just touch subtree bounds. An empty tree has no valid query index.
- Prepare two clouds on the same search object in succession and verify that the second cloud's tree and indices are used.
- Compare complete BFS outputs for both implementations with fixed and adaptive radii. Include a chain that extends beyond the seed radius, a candidate reached through a second member after an initial rejection, two groups separated by a gap, and a component below the minimum size.
- Compare scan-level runtime on sparse and dense scans, including the tree build. Check output parity before using timing results to choose the default search.

An optimized local run produced identical cluster output for both backends. Times include preprocessing and BFS.

| Synthetic scan | Brute force (µs/scan) | KD-tree (µs/scan) |
| --- | ---: | ---: |
| Sparse 180-beam scan, 45 returns | 13 | 8 |
| Full 180-return scan | 195 | 57 |
| Full 720-return scan | 3,001 | 389 |
| 180 fully overlapping returns | 242 | 722 |

Use the KD-tree by default. Brute force remains selectable for comparisons and scans where most queries return most points.
