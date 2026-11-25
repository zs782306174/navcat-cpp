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

/** finds a path with the sliced search and checks the straight path reaches the end */
void checkPath(const NavMesh& navMesh, const Vec3& start, const Vec3& end) {
    const Vec3 halfExtents{1, 1, 1};
    FindNearestPolyResult startPoly, endPoly;
    findNearestPoly(startPoly, navMesh, start, halfExtents, defaultQueryFilter());
    findNearestPoly(endPoly, navMesh, end, halfExtents, defaultQueryFilter());
    CHECK(startPoly.success && endPoly.success);

    SlicedNodePathQuery query;
    initSlicedFindNodePath(navMesh, query, startPoly.nodeRef, endPoly.nodeRef, startPoly.position, endPoly.position,
                           defaultQueryFilter());
    while (query.status & SlicedFindNodePathStatusFlags::IN_PROGRESS) updateSlicedFindNodePath(navMesh, query, 10);
    CHECK((query.status & SlicedFindNodePathStatusFlags::SUCCESS) != 0);

    SlicedFindNodePathResult nodePath;
    finalizeSlicedFindNodePath(navMesh, query, nodePath);
    CHECK(!nodePath.path.empty() && nodePath.path.back() == endPoly.nodeRef);

    FindStraightPathResult straightPath;
    findStraightPath(navMesh, startPoly.position, endPoly.position, nodePath.path.data(), int(nodePath.path.size()), -1, 0,
                     straightPath);
    CHECK(straightPath.success && straightPath.path.size() >= 3); // has to go around the wall
    CHECK(vec3::distance(straightPath.path.back().position, endPoly.position) < 1e-9);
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

} // namespace

int main() {
    testGeometry();
    const Mesh mesh = createLevel();
    NavMesh solo;
    testSolo(mesh, solo);
    testTiled(mesh);
    testCrowd(solo);
    std::printf("smoke ok\n");
    return 0;
}
