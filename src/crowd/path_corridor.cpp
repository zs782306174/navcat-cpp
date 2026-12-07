#include "navcat/crowd.h"

namespace navcat::path_corridor {

namespace {

constexpr double MIN_TARGET_DIST = 0.01;
/** legs shorter than this give no usable turn direction, the corner is left in place */
constexpr double CORNER_MIN_LEG = 0.001;
/** the free-space ray starts this far out from the corner, inside a polygon */
constexpr double CORNER_PROBE_DIST = 0.01;
/** an agent this close to level with a corner's turn point (along the next leg) has turned there */
constexpr double CORNER_PASS_DIST = 0.1;
/** an agent this close to a corner's turn point has turned there */
constexpr double CORNER_PASS_RADIUS = 1.0;
constexpr Vec3 CORNER_PROBE_HALF_EXTENTS{0.1, 1.0, 0.1};
/** sqrt(x * x + z * z): deterministic, and cheaper than the exact js::hypot this code does not need */
inline double length2D(double x, double z) { return std::sqrt(x * x + z * z); }
constexpr double SQRT1_2 = 0.7071067811865476;

bool pathsEqual(const std::vector<NodeRef>& first, const std::vector<NodeRef>& second) {
    if (first.size() != second.size()) return false;
    for (size_t index = 0; index < first.size(); index++) {
        if (first[index] != second[index]) return false;
    }
    return true;
}

/** furthest common polygon: the last currentPath index (and its last visited index) present in both */
void findFurthestCommon(const std::vector<NodeRef>& currentPath, const std::vector<NodeRef>& visited, int64_t& furthestPath,
                        int64_t& furthestVisited) {
    furthestPath = -1;
    furthestVisited = -1;

    for (int64_t i = int64_t(currentPath.size()) - 1; i >= 0; i--) {
        for (int64_t j = int64_t(visited.size()) - 1; j >= 0; j--) {
            if (currentPath[size_t(i)] == visited[size_t(j)]) {
                furthestPath = i;
                furthestVisited = j;
                break;
            }
        }
        if (furthestPath != -1) break;
    }
}

/** whether the xz point is inside the (convex) polygon */
bool polyContains(const NavMesh& navMesh, NodeRef nodeRef, double x, double z) {
    const TileAndPoly tileAndPoly = getTileAndPolyByRef(nodeRef, navMesh);
    if (!tileAndPoly.success) return false;
    const NavMeshTile& tile = *tileAndPoly.tile;
    const int32_t* polyVertices = tile.polyVertsOf(*tileAndPoly.poly);
    const int vertexCount = tileAndPoly.poly->vertCount;
    bool positive = false;
    bool negative = false;
    for (int i = 0, j = vertexCount - 1; i < vertexCount; j = i++) {
        const double* a = tile.vertices.data() + size_t(polyVertices[j]) * 3;
        const double* b = tile.vertices.data() + size_t(polyVertices[i]) * 3;
        const double cross = (b[0] - a[0]) * (z - a[2]) - (b[2] - a[2]) * (x - a[0]);
        if (cross > 0) positive = true;
        if (cross < 0) negative = true;
        if (positive && negative) return false;
    }
    return vertexCount >= 3;
}

/**
 * Puts the kept corners (see CornerLegs) that the straight path dropped back in,
 * in order, until the agent has passed their turn point: an agent walking wide of
 * a corner sees past it before it has turned there.
 */
void restoreKeptCorners(std::vector<StraightPathPoint>& corners, const CornerLegs& legs) {
    const Vec3 agent = corners[0].position;
    // where the next kept corner goes: after the start, then after each kept corner found or put back
    size_t at = 1;
    for (int32_t k = 0; k < legs.count && at < corners.size(); k++) {
        const Vec3& vertex = legs.corners[size_t(k)];
        size_t found = 0;
        for (size_t i = 1; i < corners.size() && found == 0; i++) {
            const Vec3& position = corners[i].position;
            if (position[0] == vertex[0] && position[1] == vertex[1] && position[2] == vertex[2]) found = i;
        }
        if (found != 0) {
            at = found + 1;
            continue;
        }

        // the way out of the corner: along the next kept leg (it starts at this corner), else to the point that follows
        double outX = 0;
        double outZ = 0;
        if (k + 1 < legs.count) {
            outX = legs.directions[size_t(k + 1)][0];
            outZ = legs.directions[size_t(k + 1)][1];
        } else {
            const Vec3& next = corners[at].position;
            outX = next[0] - vertex[0];
            outZ = next[2] - vertex[2];
            const double outLength = length2D(outX, outZ);
            if (outLength < CORNER_MIN_LEG) continue;
            outX /= outLength;
            outZ /= outLength;
        }

        // passed once the agent is about level with the turn point it walked to (squeezed as offsetCorners put it),
        // or near it: in a crowd the turn point itself is often taken
        const Vec3& turn = legs.turns[size_t(k)];
        if ((agent[0] - turn[0]) * outX + (agent[2] - turn[2]) * outZ >= -CORNER_PASS_DIST ||
            length2D(agent[0] - turn[0], agent[2] - turn[2]) <= CORNER_PASS_RADIUS) {
            continue;
        }

        StraightPathPoint point;
        point.position = vertex;
        point.nodeRef = legs.nodeRefs[size_t(k)];
        corners.insert(corners.begin() + std::ptrdiff_t(at), point);
        at++;
    }
}

/** Index of the kept leg into a corner at this position (see CornerLegs), -1 when there is none. */
int32_t findKeptLeg(const CornerLegs& legs, const Vec3& corner, double& legX, double& legZ) {
    for (int32_t k = 0; k < legs.count; k++) {
        const Vec3& kept = legs.corners[size_t(k)];
        if (kept[0] != corner[0] || kept[1] != corner[1] || kept[2] != corner[2]) continue;
        legX = legs.directions[size_t(k)][0];
        legZ = legs.directions[size_t(k)][1];
        return k;
    }
    return -1;
}

/**
 * Pushes every corner between two points `offset` to the outer side of its turn
 * (see findCorners). Legs are measured between the original corners; the leg into
 * the first corner comes from `legs` when kept there, and is written back to it.
 */
void offsetCorners(std::vector<StraightPathPoint>& corners, double offset, const std::vector<NodeRef>& path,
                   const NavMesh& navMesh, const QueryFilter& filter, Scratch& scratch, CornerLegs* legs) {
    if (corners.size() < 3) return;
    const CornerLegs kept = legs ? *legs : CornerLegs{};
    if (legs) legs->count = 0;

    // corners come in path order; a corner is a vertex of the portal into its nodeRef
    size_t pathIndex = 0;
    Vec3 previous = corners[0].position;
    for (size_t i = 1; i + 1 < corners.size(); i++) {
        StraightPathPoint& point = corners[i];
        const Vec3 from = previous;
        const Vec3 corner = point.position;
        previous = corner;
        if (point.type != NodeType::POLY || (point.flags & StraightPathPointFlags::END) != 0) continue;

        const Vec3& next = corners[i + 1].position;
        double inX = corner[0] - from[0];
        double inZ = corner[2] - from[2];
        double outX = next[0] - corner[0];
        double outZ = next[2] - corner[2];
        const double inLength = length2D(inX, inZ);
        const double outLength = length2D(outX, outZ);
        if (inLength < CORNER_MIN_LEG || outLength < CORNER_MIN_LEG) continue;
        inX /= inLength;
        inZ /= inLength;
        outX /= outLength;
        outZ /= outLength;

        // the leg into the first corner starts behind the agent, not where the agent is
        // (an agent walking wide of the corner can even be beside it)
        const bool keptLeg = i == 1 && findKeptLeg(kept, corner, inX, inZ) >= 0;

        // the outer side of the turn: the right of the way in for a left turn, where in x out < 0
        const bool rightOuter = inX * outZ - inZ * outX < 0;
        const double outerSign = rightOuter ? 1 : -1;

        int32_t legIndex = -1;
        if (legs && i <= 2) {
            legIndex = legs->count++;
            legs->corners[size_t(legIndex)] = corner;
            legs->nodeRefs[size_t(legIndex)] = point.nodeRef;
            legs->directions[size_t(legIndex)] = {inX, inZ};
            legs->turns[size_t(legIndex)] = corner;
        }

        // bisector pointing away from the inner side of the turn
        double directionX = inX - outX;
        double directionZ = inZ - outZ;
        const double directionLength = length2D(directionX, directionZ);
        if (directionLength < EPSILON) continue;
        directionX /= directionLength;
        directionZ /= directionLength;

        // both legs are `offset` away from the corner at offset / cos(turn / 2)
        double cosHalfTurn = js::max(std::sqrt(js::max(0, (1 + inX * outX + inZ * outZ) * 0.5)), SQRT1_2);
        double distance = offset / cosHalfTurn;
        // ... at most half the free space on the outer side, which a ray from just outside the corner measures
        const double span = 2 * distance;
        const Vec3 probe{corner[0] + directionX * CORNER_PROBE_DIST, corner[1], corner[2] + directionZ * CORNER_PROBE_DIST};

        // the probe lies in one of the corridor polygons around the corner's
        // portal; findNearestPoly is the (slower) fallback
        while (pathIndex < path.size() && path[pathIndex] != point.nodeRef) pathIndex++;
        NodeRef startRef = INVALID_NODE_REF;
        Vec3 startPosition = probe;
        if (pathIndex < path.size()) {
            for (const size_t candidate : {pathIndex, pathIndex - 1, pathIndex + 1}) {
                if (candidate >= path.size()) continue;
                if (polyContains(navMesh, path[candidate], probe[0], probe[2]) && filter.passFilter(path[candidate], navMesh)) {
                    startRef = path[candidate];
                    break;
                }
            }
        } else {
            pathIndex = 0;
        }
        if (startRef == INVALID_NODE_REF) {
            const FindNearestPolyResult& start =
                findNearestPoly(scratch.nearestPoly, navMesh, probe, CORNER_PROBE_HALF_EXTENTS, filter);
            if (!start.success) continue;
            startRef = start.nodeRef;
            startPosition = start.position;
        }

        const Vec3 rayEnd{corner[0] + directionX * span, corner[1], corner[2] + directionZ * span};
        const RaycastResult& ray = raycast(navMesh, startRef, startPosition, rayEnd, filter, scratch.raycast);
        double squeeze = 1;
        if (ray.t < 1) {
            const double hitX = startPosition[0] + (rayEnd[0] - startPosition[0]) * ray.t;
            const double hitZ = startPosition[2] + (rayEnd[2] - startPosition[2]) * ray.t;
            squeeze = js::min(1, length2D(hitX - corner[0], hitZ - corner[2]) / span);
        }
        // ... and at most half the passage after the turn (the free space along the bisector can be a room
        // the agent only comes from)
        const double across = 2 * offset;
        // (-z, x) is right of (x, z)
        const Vec3 acrossEnd{corner[0] - outZ * outerSign * across, corner[1], corner[2] + outX * outerSign * across};
        const RaycastResult& acrossRay = raycast(navMesh, startRef, startPosition, acrossEnd, filter, scratch.raycast);
        if (acrossRay.t < 1) {
            const double hitX = startPosition[0] + (acrossEnd[0] - startPosition[0]) * acrossRay.t;
            const double hitZ = startPosition[2] + (acrossEnd[2] - startPosition[2]) * acrossRay.t;
            squeeze = js::min(squeeze, length2D(hitX - corner[0], hitZ - corner[2]) / across);
        }
        const double push = offset * squeeze;
        distance *= squeeze;

        // Without a kept leg the agent is taken to walk `push` out from the leg into
        // the corner: turning the leg by asin(push / length) to the outer side puts
        // the turn point where the agent's own line meets the next leg's offset line.
        // Kept, the leg holds that turn point while the agent walks.
        if (i == 1 && !keptLeg) {
            const double sine = js::min(1, push / inLength);
            const double cosine = std::sqrt(1 - sine * sine);
            // (-z, x) is right of (x, z)
            const double legX = inX * cosine - inZ * sine * outerSign;
            const double legZ = inZ * cosine + inX * sine * outerSign;
            const double bisectorX = legX - outX;
            const double bisectorZ = legZ - outZ;
            const double bisectorLength = length2D(bisectorX, bisectorZ);
            // a leg turned past the next one leaves no turn on that side: keep the leg from the agent
            if ((legX * outZ - legZ * outX < 0) == rightOuter && bisectorLength >= EPSILON) {
                directionX = bisectorX / bisectorLength;
                directionZ = bisectorZ / bisectorLength;
                cosHalfTurn = js::max(std::sqrt(js::max(0, (1 + legX * outX + legZ * outZ) * 0.5)), SQRT1_2);
                distance = push / cosHalfTurn;
                if (legIndex >= 0) legs->directions[size_t(legIndex)] = {legX, legZ};
            }
        }

        point.position[0] = corner[0] + directionX * distance;
        point.position[2] = corner[2] + directionZ * distance;
        if (legIndex >= 0) legs->turns[size_t(legIndex)] = point.position;
    }
}

/** firstRef after `path` changed */
void syncFirstRef(PathCorridor& corridor) { corridor.firstRef = corridor.path.empty() ? INVALID_NODE_REF : corridor.path[0]; }

} // namespace

PathCorridor create() { return PathCorridor{}; }

void reset(PathCorridor& corridor, NodeRef ref, const Vec3& position) {
    const Vec3 p = position; // `position` may alias corridor.position
    vec3::copy(corridor.position, p);
    vec3::copy(corridor.target, p);
    corridor.path.assign(1, ref);
    syncFirstRef(corridor);
    corridor.revision++;
}

void setPath(PathCorridor& corridor, const Vec3& target, const NodeRef* path, int pathCount) {
    vec3::copy(corridor.target, target);
    corridor.path.assign(path, path + (pathCount > 0 ? pathCount : 0));
    syncFirstRef(corridor);
    corridor.revision++;
}

void setPath(PathCorridor& corridor, const Vec3& target, const std::vector<NodeRef>& path) {
    setPath(corridor, target, path.data(), int(path.size()));
}

bool mergeStartMoved(std::vector<NodeRef>& out, const std::vector<NodeRef>& currentPath, const std::vector<NodeRef>& visited) {
    if (visited.empty()) return false;
    if (visited.size() == 1 && !currentPath.empty() && visited[0] == currentPath[0]) return false;

    int64_t furthestPath = -1;
    int64_t furthestVisited = -1;

    // find furthest common polygon
    findFurthestCommon(currentPath, visited, furthestPath, furthestVisited);

    // if no intersection found, just return current path
    if (furthestPath == -1 || furthestVisited == -1) {
        return false;
    }

    // concatenate paths
    const int64_t currentLength = int64_t(currentPath.size());
    const int64_t visitedLength = int64_t(visited.size());
    const int64_t req = visitedLength - furthestVisited;
    const int64_t orig = furthestPath + 1 < currentLength ? furthestPath + 1 : currentLength;
    const int64_t size = currentLength - orig > 0 ? currentLength - orig : 0;

    out.clear();

    // store visited polygons (in reverse order)
    for (int64_t i = 0; i < req; i++) {
        out.push_back(visited[size_t(visitedLength - 1 - i)]);
    }

    // add remaining current path
    for (int64_t i = 0; i < size; i++) {
        out.push_back(currentPath[size_t(orig + i)]);
    }

    return true;
}

bool mergeStartShortcut(std::vector<NodeRef>& out, const std::vector<NodeRef>& currentPath, const std::vector<NodeRef>& visited) {
    if (visited.empty()) return false;

    int64_t furthestPath = -1;
    int64_t furthestVisited = -1;

    // find furthest common polygon
    findFurthestCommon(currentPath, visited, furthestPath, furthestVisited);

    // if no intersection found, just return current path
    if (furthestPath == -1 || furthestVisited == -1) {
        return false;
    }

    // concatenate paths
    const int64_t req = furthestVisited;
    if (req <= 0) {
        return false;
    }

    const int64_t currentLength = int64_t(currentPath.size());
    const int64_t orig = furthestPath;
    const int64_t size = currentLength - orig > 0 ? currentLength - orig : 0;

    out.clear();

    // store visited polygons (not reversed like mergeStartMoved)
    for (int64_t i = 0; i < req; i++) {
        out.push_back(visited[size_t(i)]);
    }

    // add remaining current path
    for (int64_t i = 0; i < size; i++) {
        out.push_back(currentPath[size_t(orig + i)]);
    }

    return true;
}

bool movePosition(PathCorridor& corridor, const Vec3& newPos, const NavMesh& navMesh, const QueryFilter& filter,
                  Scratch& scratch) {
    if (corridor.path.empty()) return false;

    MoveAlongSurfaceResult& result =
        moveAlongSurface(navMesh, corridor.firstRef, corridor.position, newPos, filter, scratch.moveAlongSurface);

    if (result.success) {
        // staying in the first polygon keeps the path (what mergeStartMoved returns for it)
        const bool stayed = result.visited.size() == 1 && result.visited[0] == corridor.firstRef;
        if (!stayed && mergeStartMoved(scratch.mergedPath, corridor.path, result.visited) &&
            !pathsEqual(corridor.path, scratch.mergedPath)) {
            corridor.path.swap(scratch.mergedPath);
            syncFirstRef(corridor);
            corridor.revision++;
        }

        vec3::copy(corridor.position, result.position);

        return true;
    }

    return false;
}

bool findCorners(const PathCorridor& corridor, const NavMesh& navMesh, int maxCorners, std::vector<StraightPathPoint>& outCorners,
                 Scratch& scratch, double cornerOffset, const QueryFilter& filter, CornerLegs* legs) {
    if (corridor.path.empty()) return false;

    // offsetting a corner needs the point after it, so one more point is requested
    const bool offset = cornerOffset > 0 && js::isFinite(cornerOffset);
    const int maxPoints = offset && maxCorners >= 0 ? maxCorners + 1 : maxCorners;

    const FindStraightPathResult& straightPathResult =
        findStraightPath(navMesh, corridor.position, corridor.target, corridor.path.data(), int(corridor.path.size()), maxPoints,
                         0, scratch.straightPath);

    if (!straightPathResult.success || straightPathResult.path.empty()) {
        outCorners.clear();
        return false;
    }

    if (offset) {
        std::vector<StraightPathPoint>& path = scratch.straightPath.path;
        if (legs) restoreKeptCorners(path, *legs);
        offsetCorners(path, cornerOffset, corridor.path, navMesh, filter, scratch, legs);
        if (maxCorners >= 0 && path.size() > size_t(maxCorners)) path.resize(size_t(maxCorners));
    }

    const std::vector<StraightPathPoint>& corners = straightPathResult.path;
    size_t firstCornerIndex = 0;
    size_t cornerEnd = corners.size();

    // prune points in the beginning of the path which are too close
    while (firstCornerIndex < cornerEnd) {
        const StraightPathPoint& firstCorner = corners[firstCornerIndex];
        const double distance = vec3::distance(corridor.position, firstCorner.position);

        // if the first corner is far enough, we're done pruning
        if (firstCorner.type == NodeType::OFFMESH || distance > MIN_TARGET_DIST) {
            break;
        }

        // remove the first corner as it's too close
        firstCornerIndex++;
    }

    // prune points after an offmesh connection
    int64_t firstOffMeshConnectionIndex = -1;

    for (size_t i = firstCornerIndex; i < cornerEnd; i++) {
        if (corners[i].type == NodeType::OFFMESH) {
            firstOffMeshConnectionIndex = int64_t(i);
            break;
        }
    }

    if (firstOffMeshConnectionIndex != -1) {
        cornerEnd = size_t(firstOffMeshConnectionIndex) + 1;
    }

    outCorners.assign(corners.begin() + std::ptrdiff_t(firstCornerIndex), corners.begin() + std::ptrdiff_t(cornerEnd));
    return true;
}

bool corridorIsValid(const PathCorridor& corridor, int maxLookAhead, const NavMesh& navMesh, const QueryFilter& filter) {
    const int64_t pathLength = int64_t(corridor.path.size());
    const int64_t n = pathLength < maxLookAhead ? pathLength : maxLookAhead;

    // check nodes are still valid and pass query filter
    for (int64_t i = 0; i < n; i++) {
        const NodeRef nodeRef = corridor.path[size_t(i)];
        if (!isValidNodeRef(navMesh, nodeRef) || !filter.passFilter(nodeRef, navMesh)) {
            return false;
        }
    }

    return true;
}

bool fixPathStart(PathCorridor& corridor, NodeRef safeRef, const Vec3& safePos) {
    vec3::copy(corridor.position, safePos);

    std::vector<NodeRef>& path = corridor.path;
    if (path.size() < 3 && !path.empty()) {
        const NodeRef lastPoly = path.back();
        path.resize(3);
        path[2] = lastPoly;
        path[0] = safeRef;
        path[1] = INVALID_NODE_REF;
    } else {
        // (an empty path grows to [safeRef, INVALID_NODE_REF])
        if (path.size() < 2) path.resize(2);
        path[0] = safeRef;
        path[1] = INVALID_NODE_REF;
    }

    syncFirstRef(corridor);
    corridor.revision++;

    return true;
}

bool optimizePathTopology(PathCorridor& corridor, const NavMesh& navMesh, const QueryFilter& filter, Scratch& scratch) {
    if (corridor.path.size() < 3) {
        return false;
    }

    constexpr int MAX_ITER = 32;

    SlicedNodePathQuery& query = scratch.query;

    // do a local area search from start to end
    initSlicedFindNodePath(navMesh, query, corridor.path[0], corridor.path.back(), corridor.position, corridor.target, filter);

    updateSlicedFindNodePath(navMesh, query, MAX_ITER);

    SlicedFindNodePathResult& result = scratch.pathResult;
    finalizeSlicedFindNodePathPartial(navMesh, query, corridor.path.data(), int(corridor.path.size()), result);

    if ((result.status & SlicedFindNodePathStatusFlags::SUCCESS) != 0 && !result.path.empty()) {
        // merge the optimized path with the corridor using shortcut merge
        if (mergeStartShortcut(scratch.mergedPath, corridor.path, result.path) &&
            !pathsEqual(corridor.path, scratch.mergedPath)) {
            corridor.path.swap(scratch.mergedPath);
            syncFirstRef(corridor);
            corridor.revision++;
        }
        return true;
    }

    return false;
}

bool optimizePathVisibility(PathCorridor& corridor, const Vec3& next, double pathOptimizationRange, const NavMesh& navMesh,
                            const QueryFilter& filter, Scratch& scratch) {
    if (corridor.path.empty()) {
        return false;
    }

    // Clamp the ray to max distance.
    Vec3 goal = next;
    const double dx = goal[0] - corridor.position[0];
    const double dz = goal[2] - corridor.position[2];
    double dist = std::sqrt(dx * dx + dz * dz);

    // If too close to the goal, do not try to optimize.
    if (dist < 0.01) {
        return false;
    }

    // Overshoot a little. This helps to optimize open fields in tiled meshes.
    dist = js::min(dist + 0.01, pathOptimizationRange);

    // Adjust ray length.
    Vec3 delta;
    vec3::subtract(delta, goal, corridor.position);
    vec3::scaleAndAdd(goal, corridor.position, delta, pathOptimizationRange / dist);

    const RaycastResult& result = raycast(navMesh, corridor.path[0], corridor.position, goal, filter, scratch.raycast);

    if (result.path.size() > 1 && result.t > 0.99) {
        if (mergeStartShortcut(scratch.mergedPath, corridor.path, result.path) &&
            !pathsEqual(corridor.path, scratch.mergedPath)) {
            corridor.path.swap(scratch.mergedPath);
            syncFirstRef(corridor);
            corridor.revision++;
            return true;
        }
    }

    return false;
}

} // namespace navcat::path_corridor
