// Native smoke test: generates navmeshes, runs queries and a small crowd
// simulation. Behaviour of the wasm interface is covered in test/wasm.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "navcat/crowd.h"
#include "navcat/generators.h"
#include "navcat/geometry.h"
#include "navcat/query.h"

using namespace navcat;

#define CHECK(cond)                                                                                                              \
    do {                                                                                                                         \
        if (!(cond)) {                                                                                                           \
            std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                                        \
            std::exit(1);                                                                                                        \
        }                                                                                                                        \
    } while (0)

namespace {

struct Mesh {
    std::vector<double> positions;
    std::vector<uint32_t> indices;

    uint32_t vertex(double x, double y, double z) {
        positions.insert(positions.end(), {x, y, z});
        return uint32_t(positions.size() / 3 - 1);
    }

    /** upward facing quad on y */
    void floor(double x0, double z0, double x1, double z1, double y) {
        const uint32_t a = vertex(x0, y, z0), b = vertex(x1, y, z0), c = vertex(x1, y, z1), d = vertex(x0, y, z1);
        indices.insert(indices.end(), {a, c, b, a, d, c});
    }

    /** closed box, top facing up */
    void box(double x0, double z0, double x1, double z1, double height) {
        floor(x0, z0, x1, z1, height);
        const double xs[4] = {x0, x1, x1, x0};
        const double zs[4] = {z0, z0, z1, z1};
        for (int i = 0; i < 4; i++) {
            const int j = (i + 1) % 4;
            const uint32_t a = vertex(xs[i], 0, zs[i]), b = vertex(xs[j], 0, zs[j]), c = vertex(xs[j], height, zs[j]),
                           d = vertex(xs[i], height, zs[i]);
            indices.insert(indices.end(), {a, b, c, a, c, d});
        }
    }
};

/** 40 x 40 floor with a wall across the middle that has a gap at one end */
Mesh createLevel() {
    Mesh mesh;
    mesh.floor(-20, -20, 20, 20, 0);
    mesh.box(-1, -20, 1, 14, 3);
    mesh.box(-12, -12, -6, -6, 2);
    return mesh;
}

template <typename Options> Options createOptions() {
    Options options;
    options.cellSize = 0.2;
    options.cellHeight = 0.2;
    options.walkableRadiusWorld = 0.4;
    options.walkableRadiusVoxels = std::ceil(0.4 / 0.2);
    options.walkableClimbWorld = 0.5;
    options.walkableClimbVoxels = std::ceil(0.5 / 0.2);
    options.walkableHeightWorld = 1.6;
    options.walkableHeightVoxels = std::ceil(1.6 / 0.2);
    options.walkableSlopeAngleDegrees = 45;
    options.borderSize = 0;
    options.minRegionArea = 8;
    options.mergeRegionArea = 20;
    options.maxSimplificationError = 1.3;
    options.maxEdgeLength = 12;
    options.maxVerticesPerPoly = 6;
    options.detailSampleDistance = 0.2 * 6;
    options.detailSampleMaxError = 0.2;
    return options;
}

int countPolys(const NavMesh& navMesh) {
    int count = 0;
    for (const auto& tile : navMesh.tiles) count += tile ? int(tile->polys.size()) : 0;
    return count;
}

/** finds a node path with the sliced search; start and end are snapped to the navmesh */
std::vector<NodeRef> findNodePath(const NavMesh& navMesh, Vec3& start, Vec3& end) {
    const Vec3 halfExtents{1, 1, 1};
    FindNearestPolyResult startPoly, endPoly;
    findNearestPoly(startPoly, navMesh, start, halfExtents, defaultQueryFilter());
    findNearestPoly(endPoly, navMesh, end, halfExtents, defaultQueryFilter());
    CHECK(startPoly.success && endPoly.success);
    start = startPoly.position;
    end = endPoly.position;

    SlicedNodePathQuery query;
    initSlicedFindNodePath(navMesh, query, startPoly.nodeRef, endPoly.nodeRef, startPoly.position, endPoly.position,
                           defaultQueryFilter());
    while (query.status & SlicedFindNodePathStatusFlags::IN_PROGRESS) updateSlicedFindNodePath(navMesh, query, 10);
    CHECK((query.status & SlicedFindNodePathStatusFlags::SUCCESS) != 0);

    SlicedFindNodePathResult nodePath;
    finalizeSlicedFindNodePath(navMesh, query, nodePath);
    CHECK(!nodePath.path.empty() && nodePath.path.back() == endPoly.nodeRef);
    return nodePath.path;
}

/** finds a path with the sliced search and checks the straight path reaches the end */
void checkPath(const NavMesh& navMesh, Vec3 start, Vec3 end) {
    const std::vector<NodeRef> nodePath = findNodePath(navMesh, start, end);

    FindStraightPathResult straightPath;
    findStraightPath(navMesh, start, end, nodePath.data(), int(nodePath.size()), -1, 0, straightPath);
    CHECK(straightPath.success && straightPath.path.size() >= 3); // has to go around the wall
    CHECK(vec3::distance(straightPath.path.back().position, end) < 1e-9);
}

/** distance on xz from p to the line through a and b */
double distanceToLine(const Vec3& p, const Vec3& a, const Vec3& b) {
    const double dx = b[0] - a[0];
    const double dz = b[2] - a[2];
    return std::fabs(dx * (p[2] - a[2]) - dz * (p[0] - a[0])) / std::hypot(dx, dz);
}

/** the path from x = -15 to x = 15 turns around the wall end at z = 14 (14.4 after erosion), the map edge is at 19.6 */
void testCornerOffset(const NavMesh& navMesh) {
    Vec3 start{-15, 0, 0};
    Vec3 end{15, 0, 0};
    const std::vector<NodeRef> nodePath = findNodePath(navMesh, start, end);
    path_corridor::PathCorridor corridor;
    path_corridor::reset(corridor, nodePath[0], start);
    path_corridor::setPath(corridor, end, nodePath);
    path_corridor::Scratch scratch;

    std::vector<StraightPathPoint> plain;
    CHECK(path_corridor::findCorners(corridor, navMesh, 3, plain, scratch));
    CHECK(plain.size() == 2 && std::fabs(plain[0].position[2] - 14.4) < 0.3 && std::fabs(plain[1].position[2] - 14.4) < 0.3);

    // both legs pass 2 m from the wall corner, on the gap side
    std::vector<StraightPathPoint> offset;
    CHECK(path_corridor::findCorners(corridor, navMesh, 3, offset, scratch, 2));
    CHECK(offset.size() == 2);
    CHECK(std::fabs(distanceToLine(offset[0].position, start, plain[0].position) - 2) < 1e-6);
    CHECK(std::fabs(distanceToLine(offset[0].position, plain[0].position, plain[1].position) - 2) < 1e-6);
    CHECK(offset[0].position[2] > plain[0].position[2] + 1 && offset[1].position[2] > plain[1].position[2] + 1);

    // wider than the gap: the corners sit on the gap's centreline
    std::vector<StraightPathPoint> wide;
    CHECK(path_corridor::findCorners(corridor, navMesh, 3, wide, scratch, 10));
    CHECK(wide.size() == 2 && std::fabs(wide[0].position[2] - 17) < 0.3 && std::fabs(wide[1].position[2] - 17) < 0.3);
    std::printf("corner offset: z %.2f -> %.2f (2 m), %.2f (10 m)\n", plain[0].position[2], offset[0].position[2],
                wide[0].position[2]);
}

void testGeometry() {
    const double square[] = {0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1};
    CHECK(geometry::pointInPoly({0.5, 0, 0.5}, square, 4));
    CHECK(!geometry::pointInPoly({1.5, 0, 0.5}, square, 4));
    CHECK(js::round(-2.5) == -2 && js::round(2.5) == 3);
}

void testSolo(const Mesh& mesh, NavMesh& navMesh) {
    BuildContext ctx;
    CHECK(generateSoloNavMesh(mesh.positions.data(), int(mesh.positions.size()), mesh.indices.data(), int(mesh.indices.size()),
                              createOptions<SoloNavMeshOptions>(), navMesh, ctx));
    CHECK(countPolys(navMesh) > 4);
    checkPath(navMesh, {-15, 0, 0}, {15, 0, 0});
    std::printf("solo: %d polys\n", countPolys(navMesh));
}

void testTiled(const Mesh& mesh) {
    TiledNavMeshOptions options = createOptions<TiledNavMeshOptions>();
    options.tileSizeVoxels = 32;
    options.tileSizeWorld = 32 * 0.2;
    options.borderSize = options.walkableRadiusVoxels + 3;

    NavMesh navMesh;
    BuildContext ctx;
    CHECK(generateTiledNavMesh(mesh.positions.data(), int(mesh.positions.size()), mesh.indices.data(), int(mesh.indices.size()),
                               options, navMesh, ctx));
    int tileCount = 0;
    for (const auto& tile : navMesh.tiles) tileCount += tile ? 1 : 0;
    CHECK(tileCount > 4);
    checkPath(navMesh, {-15, 0, 0}, {15, 0, 0});

    // the floor is connected around the wall; box tops are separate islands
    FindNearestPolyResult start, farSide;
    findNearestPoly(start, navMesh, {-15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    findNearestPoly(farSide, navMesh, {15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    FloodFillResult fill;
    floodFillNavMesh(navMesh, &start.nodeRef, 1, fill);
    CHECK(int(fill.reachable.size() + fill.unreachable.size()) == countPolys(navMesh));
    CHECK(!fill.unreachable.empty());
    bool reachedFarSide = false;
    for (const NodeRef ref : fill.reachable) reachedFarSide = reachedFarSide || ref == farSide.nodeRef;
    CHECK(reachedFarSide);
    std::printf("tiled: %d tiles, %d polys\n", tileCount, countPolys(navMesh));
}

void testCrowd(const NavMesh& navMesh) {
    Crowd crowd(0.4);
    AgentParams params;
    params.radius = 0.4;
    params.height = 1.6;
    params.maxAcceleration = 8;
    params.maxSpeed = 3;
    params.collisionQueryRange = 2.5;
    params.separationWeight = 2;
    params.updateFlags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                         CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE;

    FindNearestPolyResult target;
    findNearestPoly(target, navMesh, {15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    CHECK(target.success);

    std::vector<int32_t> ids;
    for (int i = 0; i < 12; i++) {
        const int32_t id = crowd.addAgent(navMesh, {-15.0 + (i % 4) * 1.2, 0, -3.0 + (i / 4) * 1.2}, params);
        CHECK(crowd.requestMoveTarget(id, target.nodeRef, target.position));
        ids.push_back(id);
    }

    crowd.profile = createUpdateProfile();
    for (int frame = 0; frame < 1200; frame++) crowd.update(navMesh, 1.0 / 30);
    CHECK(crowd.profile.frameCount == 1200);

    int arrived = 0;
    for (const int32_t id : ids) {
        Crowd::AgentSnapshot agent;
        CHECK(crowd.getAgent(id, agent));
        CHECK(agent.state == AgentState::WALKING);
        CHECK(vec3::finite(agent.position));
        if (vec3::distance(agent.position, target.position) < 4) arrived++;
    }
    CHECK(arrived == int(ids.size()));

    CHECK(crowd.removeAgent(ids[3]));
    CHECK(!crowd.removeAgent(ids[3]));
    CHECK(crowd.agentCount() == int(ids.size()) - 1);
    std::printf("crowd: %d agents arrived\n", arrived);
}

/** with an avoidance interval of N, each update plans about 1/N of the agents, and they still arrive */
void testStaggeredPlanning(const NavMesh& navMesh) {
    Crowd crowd(0.4);
    AgentParams params;
    params.radius = 0.4;
    params.height = 1.6;
    params.maxAcceleration = 8;
    params.maxSpeed = 3;
    params.collisionQueryRange = 2.5;
    params.separationWeight = 2;
    params.updateFlags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                         CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE;
    params.obstacleAvoidanceUpdateInterval = 4;
    params.obstacleAvoidance.velBias = 0.5;
    params.obstacleAvoidance.adaptiveDivs = 5;
    params.obstacleAvoidance.adaptiveRings = 2;
    params.obstacleAvoidance.adaptiveDepth = 1;

    FindNearestPolyResult target;
    findNearestPoly(target, navMesh, {15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    std::vector<int32_t> ids;
    for (int i = 0; i < 16; i++) {
        const int32_t id = crowd.addAgent(navMesh, {-15.0 + (i % 4) * 1.2, 0, -3.0 + (i / 4) * 1.2}, params);
        CHECK(crowd.requestMoveTarget(id, target.nodeRef, target.position));
        ids.push_back(id);
    }

    for (int frame = 0; frame < 1200; frame++) {
        crowd.update(navMesh, 1.0 / 30);
        int planning = 0;
        for (int slot = 0; slot < crowd.agentCount(); slot++) planning += crowd.agentStore().planning[size_t(slot)];
        CHECK(planning == 4);

        // neighbour lists hold at most maxObstacleAvoidanceNeighbors, nearest first
        std::vector<int32_t> neighborIds;
        std::vector<double> neighborDistances;
        const int count = crowd.agentNeighbors(ids[5], neighborIds, neighborDistances);
        CHECK(count <= int(crowd.maxObstacleAvoidanceNeighbors));
        for (int i = 1; i < count; i++) CHECK(neighborDistances[size_t(i - 1)] <= neighborDistances[size_t(i)]);
    }

    int arrived = 0;
    for (const int32_t id : ids) {
        Crowd::AgentSnapshot agent;
        CHECK(crowd.getAgent(id, agent));
        if (vec3::distance(agent.position, target.position) < 4) arrived++;
    }
    CHECK(arrived == int(ids.size()));
    std::printf("staggered planning: %d agents arrived\n", arrived);
}

/**
 * Agents ahead are not obstacles for the agents behind that walk the same way:
 * a follower may match a leader that drives away, separation does not push the
 * back of a group back, and a group starting from rest does not stretch out.
 */
void testFollowers(const NavMesh& navMesh) {
    // a leader 1 m ahead drives away at 3 m/s; the follower starts from rest
    obstacle_avoidance::ObstacleAvoidanceQuery query = obstacle_avoidance::createObstacleAvoidanceQuery(6, 8);
    obstacle_avoidance::resetObstacleAvoidanceQuery(query);
    obstacle_avoidance::addCircleObstacle(query, {0, 0, 1}, 0.4, {0, 0, 3}, {0, 0, 3});
    ObstacleAvoidanceParams low = DEFAULT_OBSTACLE_AVOIDANCE_PARAMS;
    low.velBias = 0.5;
    low.adaptiveDivs = 5;
    low.adaptiveRings = 2;
    low.adaptiveDepth = 1;
    Vec3 velocity{0, 0, 0};
    obstacle_avoidance::sampleVelocityAdaptive(query, {0, 0, 0}, 0.4, 3, {0, 0, 0}, {0, 0, 3}, low, velocity);
    const double followerSpeed = velocity[2];

    AgentParams params;
    params.radius = 0.4;
    params.height = 1.6;
    params.maxAcceleration = 8;
    params.maxSpeed = 3;
    params.collisionQueryRange = 2.5;
    params.separationWeight = 2;

    // separation from an agent straight ahead does not slow the agent behind it
    double behindSpeed = 0;
    {
        Crowd crowd(0.4);
        params.updateFlags = CrowdUpdateFlags::SEPARATION;
        crowd.addAgent(navMesh, {-16, 0, 1}, params);
        const int32_t behind = crowd.addAgent(navMesh, {-16, 0, 0}, params);
        FindNearestPolyResult target;
        findNearestPoly(target, navMesh, {-16, 0, 18}, {1, 1, 1}, defaultQueryFilter());
        CHECK(crowd.requestMoveTarget(behind, target.nodeRef, target.position));
        crowd.update(navMesh, 1.0 / 30);
        crowd.update(navMesh, 1.0 / 30);
        Crowd::AgentSnapshot agent;
        CHECK(crowd.getAgent(behind, agent));
        behindSpeed = agent.desiredVelocity[2];
    }

    // a 5 x 5 block starting from rest walks north without stretching out
    Crowd crowd(0.4);
    params.updateFlags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                         CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE;
    params.obstacleAvoidance = low;
    params.obstacleAvoidanceUpdateInterval = 6;
    FindNearestPolyResult target;
    findNearestPoly(target, navMesh, {-16, 0, 18}, {1, 1, 1}, defaultQueryFilter());
    std::vector<int32_t> ids;
    for (int i = 0; i < 25; i++) {
        const int32_t id = crowd.addAgent(navMesh, {-18.0 + (i % 5), 0, -5.0 + (i / 5)}, params);
        CHECK(crowd.requestMoveTarget(id, target.nodeRef, target.position));
        ids.push_back(id);
    }
    for (int frame = 0; frame < 120; frame++) crowd.update(navMesh, 1.0 / 30);
    double front = -INF;
    double back = INF;
    for (const int32_t id : ids) {
        Crowd::AgentSnapshot agent;
        CHECK(crowd.getAgent(id, agent));
        front = js::max(front, agent.position[2]);
        back = js::min(back, agent.position[2]);
    }
    const double length = front - back;
    std::printf("followers: follower %.2f m/s, behind %.2f m/s, 5 x 5 block %.1f m long after 4 s (4 m at the start)\n",
                followerSpeed, behindSpeed, length);
    CHECK(followerSpeed > 2.5);
    CHECK(behindSpeed > 2.9);
    CHECK(length < 8);
}

} // namespace

int main() {
    testGeometry();
    const Mesh mesh = createLevel();
    NavMesh solo;
    testSolo(mesh, solo);
    testCornerOffset(solo);
    testTiled(mesh);
    testCrowd(solo);
    testStaggeredPlanning(solo);
    testFollowers(solo);
    std::printf("smoke ok\n");
    return 0;
}
