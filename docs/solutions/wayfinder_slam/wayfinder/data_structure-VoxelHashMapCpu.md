# Voxel Hash Map KNN

This document explains the nearest-neighbor search used by `VoxelHashMapCpu`.
The implementation is intentionally simple: the map is a sparse hash table of
voxel blocks, and KNN searches those blocks from near to far.

## Voxel Hash Map

A voxel hash map stores space in a regular voxel grid, but only allocates the
parts of the grid that contain data.

The hierarchy used here is:

```text
world position -> voxel index -> block index -> local voxel index
```

The main pieces are:

- `GridIndex`: integer coordinates in grid space.
- `VoxelBlock`: a fixed-size block of voxels.
- `VoxelHashMapCpu::blocks_`: a hash map from block index to voxel block.
- `VoxelBlock::occupancyMask_`: a bit mask telling which local voxels contain a point.

The map is sparse and unbounded. Unlike an octree, it does not need a root AABB
to cover all possible map space. New blocks are created as needed when points
are inserted.

## Vanilla KNN

The simplest possible KNN algorithm does not use a spatial index:

```text
for every point in the map:
  compute distance from query to point
  keep the best k points
```

This is exact and easy to understand, but it is expensive because every query is
linear in the number of stored points.

```text
cost per query: O(number of map points)
```

For a SLAM map, this is usually too slow.

## KNN With A Spatial Index

A spatial index avoids scanning the whole map. Instead, it uses geometry to
decide which regions could contain useful candidates.

With a voxel hash map, the natural regions are voxel blocks:

```text
1. Compute the query block.
2. Compute the block range covered by the search radius.
3. Look up blocks in the hash table.
4. Scan occupied voxels in existing blocks.
5. Keep the closest k points found so far.
```

The distance used for the actual KNN result is still the metric distance between
the query point and each stored point:

```text
squared distance = squared norm(point.position - query)
```

The grid is only used to reduce the number of points that need to be checked.

## Radius-Limited KNN

Our KNN is radius-limited. It returns up to `k` points, but only if they are
inside the requested radius.

Conceptually:

```text
for every candidate point near the query:
  if distance(point, query) <= radius:
    insert point into the best-k container
```

This gives the search a hard outer bound. Even if the map is huge, the query
only needs to consider blocks that overlap the radius around the query point.

## Best-K Container

The KNN search keeps the current best `k` candidates in a bounded max heap.

The heap stores:

```text
(squared distance, point pointer)
```

The farthest currently accepted candidate is kept at the top of the heap. Once
the heap is full, that farthest candidate gives an effective pruning radius:

```text
effective radius = min(requested radius, worst current KNN distance)
```

Any block that cannot contain a point inside this effective radius can be
skipped.

This is important: KNN gets faster once it has found enough good candidates,
because the search can reject farther regions.

## Shelling

Shelling is the block traversal strategy used by the voxel hash map KNN.

Instead of visiting blocks inside the radius AABB in arbitrary nested-loop
order, the search starts at the query block and expands outward in layers.

```text
shell 0: query block
shell 1: blocks immediately around the query block
shell 2: the next layer of blocks
...
```

Each shell is represented by relative block offsets from the query block:

```text
block index = query block index + shell offset
```

So the concrete stored data is just a set of offsets. We call it shelling
because those offsets are grouped and visited shell-by-shell.

## Chebyshev Distance

Shell membership is defined with Chebyshev distance in block-index space.

For a block offset:

```text
dx = block.x - queryBlock.x
dy = block.y - queryBlock.y
dz = block.z - queryBlock.z
```

the shell number is:

```text
shell = max(abs(dx), abs(dy), abs(dz))
```

Examples:

```text
{0, 0, 0}   -> shell 0
{1, 0, 0}   -> shell 1
{1, 1, 1}   -> shell 1
{2, 0, 0}   -> shell 2
{2, -1, 1}  -> shell 2
```

This is not the final KNN distance. It is a cheap grid distance used only to
order block traversal.

Chebyshev distance is useful here because it creates cube-shaped layers:

```text
all offsets with shell <= 1 form a 3 x 3 x 3 block cube
all offsets with shell <= 2 form a 5 x 5 x 5 block cube
```

That matches the axis-aligned block ranges and AABBs used by the voxel hash map.

## Precomputed Shells

The shell offsets do not depend on the query point. They only depend on how many
block layers we are willing to search.

For that reason, `VoxelHashMapCpu` precomputes them once and stores them in:

```cpp
std::vector<std::vector<GridIndex>> shellOffsets_;
```

The outer vector is indexed by shell number:

```text
shellOffsets_[0] -> offsets on shell 0
shellOffsets_[1] -> offsets on shell 1
shellOffsets_[2] -> offsets on shell 2
```

The inner vector stores all offsets that belong to that shell.

This avoids rebuilding the same offsets for every KNN query. During search, the
code only adds each offset to the query block index:

```text
candidate block = query block + offset
```

## Why Shelling Helps KNN

Shelling helps because nearby blocks are searched first.

Without shelling, the search may inspect blocks in a radius-aligned range like
this:

```text
far block, far block, near block, far block, near block, ...
```

With shelling, the order is:

```text
query block, nearest neighboring blocks, next layer, next layer, ...
```

This matters for pruning:

```text
near blocks first -> good candidates early -> smaller effective radius -> more skipped blocks
```

For small `k`, this is especially useful. If the query block or first shell
already provides enough close candidates, later shells often cannot improve the
result.

## Block AABB Pruning

Each `VoxelBlock` stores an AABB. Before scanning the occupied voxels inside a
block, the KNN search can ask:

```text
Could this block contain a point inside the effective radius?
```

If the answer is no, the whole block is skipped.

This avoids:

- iterating the block occupancy mask,
- touching voxel storage,
- computing point-to-query distances,
- pushing candidates into the heap.

The pruning becomes stronger after the heap is full, because the effective
radius can become smaller than the original search radius.

## Early Termination

After each shell, the search checks whether the current best-neighbor sphere is
fully contained inside the cube of already visited blocks.

If it is, then no unvisited outer shell can contain a closer point. At that
point, the search can stop.

This gives shelling an octree-like property: once good enough candidates are
found near the query, farther space does not need to be explored.

## Comparison With Octree KNN

An octree gets pruning from hierarchy. It recursively visits tree nodes and
rejects whole subtrees when their AABB cannot improve the current best result.

A voxel hash map has no hierarchy. It is flatter and simpler:

```text
block index -> hash lookup -> voxel block
```

Shelling gives the flat hash map a useful traversal order. It does not make it
hierarchical, but it helps recover one important behavior from tree-based KNN:
finding good candidates early, then pruning farther regions.

## Data Layout

The top-level map storage is:

```cpp
std::unordered_map<GridIndex, VoxelBlock, GridIndexHash> blocks_;
```

The key is the block index. The value is the voxel block itself.

This means:

- empty regions do not allocate memory,
- block lookup is expected constant time,
- each allocated block owns a compact fixed-size array of voxels,
- the map can grow in any direction without a fixed root volume.

Inside each block, voxel storage is:

```cpp
std::array<Voxel, VoxelBlock::kNumVoxelsPerBlock> voxels_;
```

This is deliberately not a `std::vector`. The number of voxels per block is
known at compile time, so an array gives us fixed storage with no per-block
dynamic allocation for voxel cells.

The current block size is:

```text
4 x 4 x 4 = 64 voxels per block
```

Each local voxel stores at most one `Voxel`. This keeps KNN predictable: scanning
one occupied local voxel means checking one point, not iterating an unbounded
list of points inside the same voxel.

## Hash Function

`GridIndexHash` hashes the three integer coordinates independently and combines
them:

```text
hash(x, y, z) = combine(hash(x), hash(y), hash(z))
```

The combine step uses the common hash-combine pattern with the golden-ratio
constant:

```cpp
0x9e3779b97f4a7c15
```

This is a 64-bit variant of the same family of hash-combine formulas popularized
by Boost's `hash_combine`:

```cpp
seed ^= componentHash + constant + (seed << 6) + (seed >> 2);
```

This pattern is common in open-source C++ code for hashing small structs,
pairs, tuples, and other objects made from several fields. It is also used as a
motivating example in C++ standardization discussions around hash-combination
helpers.

The goal is not to create a cryptographic hash. The goal is to distribute
nearby integer block indices reasonably well across the `std::unordered_map`
buckets.

This matters because KNN performs many block lookups. A poor hash function would
increase collisions, which would make lookup more expensive and less
predictable.

This is not intended to be the final word in spatial hashing performance. It is
a simple, dependency-free baseline that is much better than naive XOR. If
profiling shows hash-table behavior becoming a bottleneck, alternative spatial
hashes or stronger integer mixers should be benchmarked with representative
block-index distributions.

## Occupancy Mask

Each block has an occupancy mask:

```cpp
uint64_t occupancyMask_;
```

Because the block currently contains 64 voxels, one bit is enough to represent
the occupancy state of each local voxel:

```text
bit 0  -> local voxel 0
bit 1  -> local voxel 1
...
bit 63 -> local voxel 63
```

This lets the code answer "is this local voxel occupied?" with a cheap bit test.

It also lets iteration skip inactive voxels efficiently. Instead of checking all
64 entries in the array, the block copies the mask and repeatedly visits the
next set bit:

```text
while remainingMask is not zero:
  localVoxelIndex = index of next set bit
  visit localVoxelIndex
  clear that bit
```

That is the same broad idea used by sparse voxel structures such as OpenVDB at
the leaf level: store dense leaf values, but use masks to know which values are
active.

## Dirty Points

The map also tracks dirty voxels. A dirty voxel is an occupied voxel whose
derived data should be refreshed. Today, this is used for surface normal
estimation after insertion.

Each block has:

```cpp
uint64_t dirtyMask_;
```

and the map has:

```cpp
std::vector<GridIndex> dirtyBlocks_;
```

The dirty mask marks which local voxels are dirty inside a block. The dirty
block list avoids scanning every block in the map when collecting dirty points.

The insertion path marks only the newly inserted voxel dirty. If a point lands
in a voxel that is already occupied, insertion returns without replacing the
stored voxel and without increasing the point count. This preserves the current
one-point-per-voxel behavior and avoids repeatedly perturbing the map with
multiple observations in the same voxel.

Conceptually:

```text
insert point
  compute block and local voxel
  if local voxel is already occupied:
    return
  store voxel
  mark local voxel occupied
  mark local voxel dirty
  remember block in dirtyBlocks_ if it was previously clean
```

After normals are updated, `clearDirtyPoints()` clears the dirty masks for the
dirty blocks and empties `dirtyBlocks_`.

## Regional Point Collection

`collectPointsWithinRegion()` uses one general strategy:

```text
for every allocated block:
  if the block AABB does not overlap the query region:
    skip the block
  for every occupied local voxel:
    if the point is inside the query region:
      collect the point
```

This works for both small and large query regions. It also avoids probing large
amounts of empty hash-map space when the requested region is much larger than
the allocated map.

For very small query regions in very large maps, a different strategy can be
faster:

```text
compute the block-index range covered by the query region
for every block index in that range:
  look up that block in the hash map
```

That approach can avoid scanning many allocated blocks, but it adds branching
and cost-model logic to the implementation. Since regional point collection is
not currently a main runtime hot path, the implementation keeps the general
allocated-block scan and leaves region-range probing as a future optimization if
small regional queries become important.

## Map AABB

The voxel hash map is unbounded, so it does not have a root AABB. Still, it
keeps an AABB around the occupied data:

```cpp
std::optional<AxisAlignedBoundingBox> occupiedAabb_;
```

This AABB is estimated incrementally during insertion.

For the first inserted point:

```text
occupiedAabb.min = point.position
occupiedAabb.max = point.position
```

For each later inserted point:

```text
occupiedAabb.min = componentwise min(old min, point.position)
occupiedAabb.max = componentwise max(old max, point.position)
```

This gives a cheap global bound around the map contents. It is useful for early
rejection. For example, if a query region does not overlap `occupiedAabb_`, the
map can return immediately without probing the hash table.

The AABB is reset when the map is cleared. The current implementation only
inserts points, so the occupied AABB never needs to shrink. If deletion is added
later, shrinking the AABB would require either recomputing it or maintaining
more bookkeeping.

## Point Count

The map stores:

```cpp
size_t numPoints_;
```

and updates it incrementally when a new voxel becomes occupied.

This is much cheaper than recomputing the point count from scratch:

```text
recompute count = visit every block and every occupied local voxel
incremental count = ++numPoints_ on successful insertion
```

The count is used to reserve output containers when collecting all points:

```cpp
points.reserve(numPoints_);
```

That reserve avoids repeated allocations while building the returned vector.

The important invariant is:

```text
numPoints_ == number of occupied local voxels across all blocks
```

To preserve that invariant, the map increments `numPoints_` only when insertion
changes an empty local voxel into an occupied local voxel.

## Appendix: Hash Function Comparisons

The current `GridIndexHash` is a generic C++ member-combination hash:

```text
hash(x, y, z) = combine(hash(x), hash(y), hash(z))
```

It hashes each coordinate independently with `std::hash<int64_t>` and combines
the three component hashes with a Boost-style `hash_combine` formula. This is a
good baseline for `std::unordered_map` because it is simple, dependency-free,
and returns a full `size_t` hash value. The hash table is then responsible for
mapping that value to buckets.

This differs slightly from several voxel mapping libraries, which often use
hashes designed specifically for 3D integer grid coordinates.

### voxblox

voxblox uses a very simple stride-style hash:

```text
x + y * 17191 + z * 17191 * 17191
```

This is closer to flattening a 3D integer coordinate into one integer using a
large stride than to thoroughly mixing the bits of the three coordinates. It is
fast and easy to understand, but its collision behavior depends more directly on
coordinate ranges, coordinate patterns, and the hash table's bucket policy.

Compared with our current hash:

- voxblox does less arithmetic,
- voxblox is more spatial-index-specific,
- our hash mixes already-hashed coordinate values more generally,
- our hash is less tied to assumptions about typical coordinate magnitudes.

### OpenVDB

OpenVDB uses a prime-multiplier XOR spatial hash:

```text
x * 73856093 ^ y * 19349669 ^ z * 83492791
```

OpenVDB then masks the result into a power-of-two table size:

```text
hash & ((1 << tableLog2Size) - 1)
```

That final mask is important in OpenVDB because the hash function is used to
produce a table index directly. In our implementation, `std::unordered_map`
already maps the returned hash value to a bucket, so copying the OpenVDB hash
verbatim would not necessarily be ideal. If we benchmark an OpenVDB-style hash,
we should likely keep the prime-multiplier XOR mixing and omit the final mask.

Compared with our current hash:

- OpenVDB's hash is more explicitly designed for 3D integer coordinates,
- it is cheap to compute,
- it has precedent in sparse voxel data structures,
- the masked form is designed for a specific table layout, not directly for
  generic `std::unordered_map` use.

### Bonxai

Bonxai uses essentially the same prime-multiplier XOR hash as OpenVDB and notes
that relationship in its implementation.

This makes Bonxai closer to the OpenVDB/Niessner-style spatial hashing family
than to our current Boost-style member-combination hash.

Compared with our current hash, the same observations apply:

- Bonxai's hash is more spatial-hash-specific,
- our hash is more generic C++ struct hashing,
- an unmasked OpenVDB/Bonxai-style variant would be a reasonable benchmark
  candidate for `GridIndexHash`.

### nvblox

nvblox is less directly comparable because it is built around GPU-friendly
voxel-block layers and GPU-oriented indexing/data structures. The relevant
difference is architectural: nvblox is designed around efficient CUDA-side block
access, while `VoxelHashMapCpu` is currently a CPU implementation backed by
`std::unordered_map`.

So the useful comparison is not only "which hash formula is used?", but also:

- what table implementation owns the buckets,
- whether lookups happen on CPU or GPU,
- whether the map is optimized for coherent parallel access,
- whether the hash returns a full hash value or a direct table slot.

### Practical Takeaway

Our current hash is a good conservative baseline. It is clear, portable, and
fits `std::unordered_map` naturally.

If hash-table lookup becomes a bottleneck, good candidates to benchmark are:

```text
1. Current Boost-style hash-combine.
2. OpenVDB/Bonxai-style prime-multiplier XOR without the final table mask.
3. voxblox-style large-stride linear hash.
4. A stronger integer mixer such as splitmix64 applied to the combined coordinates.
5. A different hash table implementation, because table layout may matter more
   than the hash formula itself.
```

The benchmark should use representative block-index distributions from real
maps. Regular grids, corridor-like maps, dense local maps, and maps with
negative coordinates can stress different collision patterns.

## References

- Bentley, Weide, and Yao, "Optimal Expected-Time Algorithms for Closest Point
  Problems", ACM Transactions on Mathematical Software, 6(4), 563-580, 1980.
  Later descriptions of this family of methods often call the expanding
  grid-cell traversal a spiral search.
- Chalela et al., "GriSPy: A Python package for Fixed-Radius Nearest Neighbors
  Search", Astronomy and Computing, 2021. GriSPy uses a regular grid and
  describes bubble, shell, and nearest-neighbor queries.
- Niessner et al., "Real-time 3D Reconstruction at Scale using Voxel Hashing",
  ACM Transactions on Graphics, 2013. This is a useful reference for sparse
  voxel-block hashing, even though the shell traversal described here is a
  general grid-neighbor-search idea.
- Boost `hash_combine`, from Boost.ContainerHash. This is the conventional C++
  source of the `seed ^= hash + constant + (seed << 6) + (seed >> 2)` style of
  member-hash combination.
- C++ proposal N3876, "Convenience Functions to Combine Hash Values", 2014.
  This proposal uses the Boost-style hash-combine pattern as a motivating
  example for standard hash-combination helpers.
