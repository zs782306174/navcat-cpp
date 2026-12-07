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

/** 40 x 40 floor with two walls that make an S: around the first wall's north end, then the second wall's south end */
Mesh createSLevel() {
    Mesh mesh;
    mesh.floor(-20, -20, 20, 20, 0);
    mesh.box(-7, -20, -5, 8, 3);
    mesh.box(5, -8, 7, 20, 3);
    return mesh;
}

/**
 * A room x < -8, closed but for a 4 m opening at z in [-2, 2], and from it a
 * channel east to x = 6 that turns north at x in [2, 6] up to z = 12, then open
 * ground. Both channel parts are 4 m between the walls (3.2 m after erosion).
 */
Mesh createChannelLevel() {
    Mesh mesh;
    mesh.floor(-20, -20, 20, 20, 0);
    mesh.box(-9, -20, -8, -2, 3);
    mesh.box(-9, 2, -8, 20, 3);
    mesh.box(-8, 2, 2, 3, 3);
    mesh.box(-8, -3, 7, -2, 3);
    mesh.box(1, 2, 2, 12, 3);
    mesh.box(6, -3, 7, 12, 3);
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

double length2D(double x, double z) { return std::sqrt(x * x + z * z); }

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

    // both legs pass 2 m from the wall corner, on the gap side: the first leg runs from the agent to the turn point,
    // the second one 2 m out alongside the path leg between the wall's two corners
    std::vector<StraightPathPoint> offset;
    CHECK(path_corridor::findCorners(corridor, navMesh, 3, offset, scratch, 2));
    CHECK(offset.size() == 2);
    CHECK(std::fabs(distanceToLine(plain[0].position, start, offset[0].position) - 2) < 1e-6);
    CHECK(std::fabs(distanceToLine(offset[0].position, plain[0].position, plain[1].position) - 2) < 1e-6);
    CHECK(std::fabs(distanceToLine(offset[1].position, plain[0].position, plain[1].position) - 2) < 1e-6);
    CHECK(offset[0].position[2] > plain[0].position[2] + 1 && offset[1].position[2] > plain[1].position[2] + 1);

    // wider than the gap: the corners sit on the gap's centreline
    std::vector<StraightPathPoint> wide;
    CHECK(path_corridor::findCorners(corridor, navMesh, 3, wide, scratch, 10));
    CHECK(wide.size() == 2 && std::fabs(wide[0].position[2] - 17) < 0.3 && std::fabs(wide[1].position[2] - 17) < 0.3);
    std::printf("corner offset: z %.2f -> %.2f (2 m), %.2f (10 m)\n", plain[0].position[2], offset[0].position[2],
                wide[0].position[2]);
}

/**
 * 80 agents drain from the room through the L-shaped channel along one flow
 * field. With CrowdUpdateFlags::LIQUID they pack instead of making room for each
 * other and get through much sooner; agents with an A* target are not affected.
 */
void testLiquidChannel() {
    const Mesh mesh = createChannelLevel();
    NavMesh navMesh;
    BuildContext ctx;
    CHECK(generateSoloNavMesh(mesh.positions.data(), int(mesh.positions.size()), mesh.indices.data(), int(mesh.indices.size()),
                              createOptions<SoloNavMeshOptions>(), navMesh, ctx));
    FindNearestPolyResult target;
    findNearestPoly(target, navMesh, {15, 0, 16}, {1, 1, 1}, defaultQueryFilter());
    CHECK(target.success);

    constexpr int TEAM = 80;
    const uint32_t flags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                           CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE;
    const auto createTeam = [&](Crowd& crowd, uint32_t updateFlags, bool flowField) {
        AgentParams params;
        params.radius = 0.4;
        params.height = 1.8;
        params.maxAcceleration = 10;
        params.maxSpeed = 3.5;
        params.collisionQueryRange = 3;
        params.separationWeight = 2;
        params.updateFlags = updateFlags;
        params.obstacleAvoidance.velBias = 0.5;
        params.obstacleAvoidance.adaptiveDivs = 5;
        params.obstacleAvoidance.adaptiveRings = 2;
        params.obstacleAvoidance.adaptiveDepth = 1;
        params.obstacleAvoidanceUpdateInterval = 6;
        std::vector<int32_t> ids;
        // 10 abreast, 8 deep in the room
        for (int i = 0; i < TEAM; i++) {
            const int32_t id = crowd.addAgent(navMesh, {-18.0 + (i % 10) * 0.9, 0, -3.6 + (i / 10) * 0.9}, params);
            CHECK(flowField ? crowd.requestMoveFlowField(id, target.nodeRef, target.position)
                            : crowd.requestMoveTarget(id, target.nodeRef, target.position));
            ids.push_back(id);
        }
        return ids;
    };
    /** seconds until every agent is out of the room and the channel, and how many are still in the room after 10 s */
    const auto drain = [&](uint32_t updateFlags, double& seconds, int& inRoomAfter10) {
        Crowd crowd(0.4);
        const std::vector<int32_t> ids = createTeam(crowd, updateFlags, true);
        seconds = -1;
        for (int frame = 1; frame <= 30 * 120 && seconds < 0; frame++) {
            crowd.update(navMesh, 1.0 / 30);
            int inside = 0;
            int inRoom = 0;
            for (const int32_t id : ids) {
                Crowd::AgentSnapshot agent;
                crowd.getAgent(id, agent);
                const double x = agent.position[0];
                const double z = agent.position[2];
                inRoom += x < -8 ? 1 : 0;
                inside += x < -8 || (x < 7 && z > -3 && z < 3) || (x > 1 && x < 7 && z > -3 && z < 12) ? 1 : 0;
            }
            if (frame == 30 * 10) inRoomAfter10 = inRoom;
            if (inside == 0) seconds = frame / 30.0;
        }
    };

    double plainSeconds = 0, liquidSeconds = 0;
    int plainInRoom = 0, liquidInRoom = 0;
    drain(flags, plainSeconds, plainInRoom);
    drain(flags | CrowdUpdateFlags::LIQUID, liquidSeconds, liquidInRoom);
    std::printf("liquid: %d agents through the channel in %.1f s (%d still in the room after 10 s), %.1f s (%d) without LIQUID\n",
                TEAM, liquidSeconds, liquidInRoom, plainSeconds, plainInRoom);
    CHECK(plainSeconds > 0 && liquidSeconds > 0);
    CHECK(liquidSeconds < plainSeconds * 0.8);
    CHECK(liquidInRoom < plainInRoom);
    // keeping abreast costs a liquid team little in the channel
    double abreastSeconds = 0;
    int abreastInRoom = 0;
    drain(flags | CrowdUpdateFlags::LIQUID | CrowdUpdateFlags::ABREAST, abreastSeconds, abreastInRoom);
    std::printf("liquid + abreast: through the channel in %.1f s\n", abreastSeconds);
    CHECK(abreastSeconds > 0 && abreastSeconds < liquidSeconds * 1.3);

    // the flag does nothing for agents with an A* target
    Crowd plain(0.4), liquid(0.4);
    const std::vector<int32_t> plainIds = createTeam(plain, flags, false);
    const std::vector<int32_t> liquidIds = createTeam(liquid, flags | CrowdUpdateFlags::LIQUID, false);
    for (int frame = 0; frame < 150; frame++) {
        plain.update(navMesh, 1.0 / 30);
        liquid.update(navMesh, 1.0 / 30);
    }
    for (int i = 0; i < TEAM; i++) {
        Crowd::AgentSnapshot a, b;
        CHECK(plain.getAgent(plainIds[size_t(i)], a) && liquid.getAgent(liquidIds[size_t(i)], b));
        CHECK(a.position == b.position);
    }
}

/**
 * Teams walk around the wall into a rectangle rotated by 30 degrees on the other
 * side and fill it from the far end, a flow-field team with LIQUID and an A* team;
 * a team larger than the area waits outside it and moves in as slots free up.
 */
void testAreaArrival(const NavMesh& navMesh) {
    AgentParams params;
    params.radius = 0.4;
    params.height = 1.6;
    params.maxAcceleration = 10;
    params.maxSpeed = 3.5;
    params.collisionQueryRange = 3;
    params.separationWeight = 2;
    params.updateFlags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                         CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE | CrowdUpdateFlags::LIQUID;
    TargetArea area;
    area.center = {12, 0, -6};
    area.halfWidth = 2.5;
    area.halfDepth = 4;
    area.angle = PI / 6;
    const auto insideArea = [](const TargetArea& rectangle, const Vec3& p, double margin) {
        const double x = p[0] - rectangle.center[0];
        const double z = p[2] - rectangle.center[2];
        const double cosine = js::cos(rectangle.angle);
        const double sine = js::sin(rectangle.angle);
        return std::fabs(x * cosine - z * sine) <= rectangle.halfWidth + margin &&
               std::fabs(x * sine + z * cosine) <= rectangle.halfDepth + margin;
    };

    for (const bool flowField : {true, false}) {
        Crowd crowd(0.4);
        std::vector<int32_t> ids;
        for (int i = 0; i < 30; i++) {
            const int32_t id = crowd.addAgent(navMesh, {-16.0 + (i % 6) * 0.9, 0, -3.0 + (i / 6) * 0.9}, params);
            CHECK(crowd.requestMoveArea(id, area, flowField));
            ids.push_back(id);
        }
        for (int frame = 0; frame < 30 * 40; frame++) crowd.update(navMesh, 1.0 / 30);

        const crowd::AreaEntry* entry = crowd.agentArea(ids[0]);
        CHECK(entry && entry->slotsBuilt && entry->slots.size() >= 30 && entry->freeSlots == int32_t(entry->slots.size()) - 30);
        // rows across the width axis, from the edge across it further from the team: the team comes from the west
        // (-x), and the width axis (cos 30, -sin 30) points east, so the fill runs along it from its east edge back
        CHECK(std::fabs(entry->fillDirection[0] - js::cos(area.angle)) < 1e-12 &&
              std::fabs(entry->fillDirection[1] + js::sin(area.angle)) < 1e-12);
        double slotDistance = 0;
        for (const int32_t id : ids) {
            int32_t phase = -1, slot = -1;
            CHECK(crowd.agentArea(id, &phase, &slot) == entry && phase == crowd::AreaPhase::SLOT && slot >= 0);
            CHECK(entry->slotOwners[size_t(slot)] == id);
            Crowd::AgentSnapshot agent;
            CHECK(crowd.getAgent(id, agent));
            CHECK(insideArea(area, agent.position, 0.4));
            slotDistance += vec3::distance(agent.position, entry->slots[size_t(slot)]) / double(ids.size());
        }
        // filled from the far end: no free slot is in a deeper row than a taken one
        int32_t deepestFree = INT32_MAX;
        int32_t shallowestTaken = 0;
        for (size_t i = 0; i < entry->slots.size(); i++) {
            if (entry->slotOwners[i] < 0)
                deepestFree = js::min(double(deepestFree), double(entry->slotRows[i]));
            else
                shallowestTaken = int32_t(js::max(double(shallowestTaken), double(entry->slotRows[i])));
        }
        CHECK(shallowestTaken <= deepestFree);
        CHECK(slotDistance < 0.5);
        std::printf("area arrival (%s): 30 agents in %zu slots, %.2f m from their slot on average, rows 0..%d taken\n",
                    flowField ? "flow field" : "A*", entry->slots.size(), slotDistance, shallowestTaken);
    }

    // a 2 x 2 m area holds a few agents; the others wait outside it and move in as slots free up
    TargetArea small = area;
    small.halfWidth = 1;
    small.halfDepth = 1;
    Crowd crowd(0.4);
    std::vector<int32_t> ids;
    for (int i = 0; i < 20; i++) {
        const int32_t id = crowd.addAgent(navMesh, {6.0 + (i % 5) * 0.9, 0, -12.0 + (i / 5) * 0.9}, params);
        CHECK(crowd.requestMoveArea(id, small, false));
        ids.push_back(id);
    }
    for (int frame = 0; frame < 30 * 20; frame++) crowd.update(navMesh, 1.0 / 30);
    const crowd::AreaEntry* entry = crowd.agentArea(ids[0]);
    const int32_t capacity = int32_t(entry->slots.size());
    CHECK(capacity > 2 && capacity < 20 && entry->freeSlots == 0);
    std::vector<int32_t> holders, waiting;
    for (const int32_t id : ids) {
        int32_t phase = -1;
        crowd.agentArea(id, &phase);
        Crowd::AgentSnapshot agent;
        crowd.getAgent(id, agent);
        if (phase == crowd::AreaPhase::SLOT) {
            holders.push_back(id);
        } else {
            CHECK(phase == crowd::AreaPhase::WAITING);
            // outside the area, near it, and standing
            CHECK(!insideArea(small, agent.position, 0) && insideArea(small, agent.position, 4));
            CHECK(length2D(agent.velocity[0], agent.velocity[2]) < 0.5);
            waiting.push_back(id);
        }
    }
    CHECK(int32_t(holders.size()) == capacity && int32_t(waiting.size()) == 20 - capacity);
    CHECK(crowd.requestMoveTarget(holders[0], crowd.agentArea(holders[1])->approachRef, {-15, 0, 0}) &&
          crowd.removeAgent(holders[1]));
    CHECK(entry->freeSlots == 2);
    crowd.update(navMesh, 1.0 / 30);
    CHECK(entry->freeSlots == 0);
    int moved = 0;
    for (const int32_t id : waiting) {
        int32_t phase = -1;
        crowd.agentArea(id, &phase);
        moved += phase == crowd::AreaPhase::SLOT ? 1 : 0;
    }
    CHECK(moved == 2);
    std::printf("area arrival: a %d-slot area, %zu waiting outside, 2 moved in when 2 slots were freed\n", capacity,
                waiting.size());
}

/**
 * A flow-field team of 30 (6 abreast, liquid, with wide turns) walks the S level. Without
 * ABREAST the inner side gets ahead in the turns; with it the inner side waits, so
 * the six agents first to pass a point of the middle leg pass it close together,
 * and the team still arrives.
 */
void testAbreast() {
    const Mesh mesh = createSLevel();
    NavMesh navMesh;
    BuildContext ctx;
    CHECK(generateSoloNavMesh(mesh.positions.data(), int(mesh.positions.size()), mesh.indices.data(), int(mesh.indices.size()),
                              createOptions<SoloNavMeshOptions>(), navMesh, ctx));
    Vec3 start{-15, 0, -15};
    Vec3 end{15, 0, 15};
    const std::vector<NodeRef> nodePath = findNodePath(navMesh, start, end);
    FindStraightPathResult straightPath;
    findStraightPath(navMesh, start, end, nodePath.data(), int(nodePath.size()), -1, 0, straightPath);
    Vec3 from{0, 0, 0}, to{0, 0, 0};
    double length = 0;
    for (size_t i = 2; i + 1 < straightPath.path.size(); i++) {
        const Vec3& a = straightPath.path[i - 1].position;
        const Vec3& b = straightPath.path[i].position;
        if (length2D(b[0] - a[0], b[2] - a[2]) <= length) continue;
        length = length2D(b[0] - a[0], b[2] - a[2]);
        from = a;
        to = b;
    }
    const double middleX = (to[0] - from[0]) / length;
    const double middleZ = (to[2] - from[2]) / length;
    FindNearestPolyResult target;
    findNearestPoly(target, navMesh, end, {1, 1, 1}, defaultQueryFilter());

    constexpr int TEAM = 30;
    const double halfWidth = std::sqrt(double(TEAM)) * 2.5 * 0.4 / 2;
    /** for each of 25 / 50 / 75 % of the middle leg, how far apart (at walking speed) the first 6 agents pass it */
    const auto walk = [&](uint32_t updateFlags, std::array<double, 3>& spreads, double& arrival) {
        Crowd crowd(0.4);
        AgentParams params;
        params.radius = 0.4;
        params.height = 1.8;
        params.maxAcceleration = 10;
        params.maxSpeed = 3.5;
        params.collisionQueryRange = 3;
        params.separationWeight = 2;
        params.cornerOffset = halfWidth;
        params.updateFlags = updateFlags;
        std::vector<int32_t> ids;
        // 6 abreast across x, 5 deep, facing the first leg (+z)
        for (int i = 0; i < TEAM; i++) {
            const int32_t id = crowd.addAgent(navMesh, {-17.2 + (i % 6) * 0.9, 0, -14.0 - (i / 6) * 0.9}, params);
            CHECK(crowd.requestMoveFlowField(id, target.nodeRef, target.position));
            ids.push_back(id);
        }
        std::array<std::vector<double>, 3> passTimes;
        std::vector<int> passed(ids.size(), 0);
        arrival = -1;
        for (int frame = 1; frame <= 30 * 60 && arrival < 0; frame++) {
            crowd.update(navMesh, 1.0 / 30);
            int near = 0;
            for (size_t i = 0; i < ids.size(); i++) {
                Crowd::AgentSnapshot agent;
                crowd.getAgent(ids[i], agent);
                const double x = agent.position[0] - from[0];
                const double z = agent.position[2] - from[2];
                const double along = (x * middleX + z * middleZ) / length;
                while (passed[i] < 3 && std::fabs(-x * middleZ + z * middleX) < 6 && along >= 0.25 * (passed[i] + 1)) {
                    passTimes[size_t(passed[i]++)].push_back(frame / 30.0);
                }
                near += vec3::distance(agent.position, target.position) < 4 ? 1 : 0;
            }
            if (near == TEAM) arrival = frame / 30.0;
        }
        for (size_t station = 0; station < 3; station++) {
            std::vector<double>& times = passTimes[station];
            CHECK(times.size() >= 6);
            std::sort(times.begin(), times.end());
            spreads[station] = (times[5] - times[0]) * params.maxSpeed;
        }
    };

    const uint32_t flags = CrowdUpdateFlags::ANTICIPATE_TURNS | CrowdUpdateFlags::OPTIMIZE_VIS | CrowdUpdateFlags::OPTIMIZE_TOPO |
                           CrowdUpdateFlags::SEPARATION | CrowdUpdateFlags::OBSTACLE_AVOIDANCE | CrowdUpdateFlags::LIQUID;
    std::array<double, 3> plain{}, abreast{};
    double plainArrival = 0, abreastArrival = 0;
    walk(flags, plain, plainArrival);
    walk(flags | CrowdUpdateFlags::ABREAST, abreast, abreastArrival);
    std::printf(
        "abreast: the first row passes 25 / 50 / 75 %% of the middle leg within %.2f / %.2f / %.2f m (%.2f / %.2f / %.2f m "
        "without), all arrived after %.1f s (%.1f s)\n",
        abreast[0], abreast[1], abreast[2], plain[0], plain[1], plain[2], abreastArrival, plainArrival);
    CHECK(plain[0] > 1.5 || plain[1] > 1.5 || plain[2] > 1.5);
    for (size_t station = 0; station < 3; station++) CHECK(abreast[station] < 1.5 && abreast[station] < plain[station] * 0.7);
    CHECK(plainArrival > 0 && abreastArrival > 0 && abreastArrival < plainArrival * 1.4);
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

/**
 * A flow field towards (15, 0, 0): every floor polygon gets a route around the
 * wall, the box top is unreachable, and crowd agents follow the field without a
 * path search, also after the nav mesh changes under them.
 */
void testFlowField(NavMesh& navMesh) {
    FindNearestPolyResult target, start, boxTop;
    findNearestPoly(target, navMesh, {15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    findNearestPoly(start, navMesh, {-15, 0, 0}, {1, 1, 1}, defaultQueryFilter());
    findNearestPoly(boxTop, navMesh, {-9, 2, -9}, {1, 1, 1}, defaultQueryFilter());
    CHECK(target.success && start.success && boxTop.success && boxTop.position[1] > 1.5);

    FlowField field;
    CHECK(!bakeFlowField(field, navMesh, INVALID_NODE_REF, target.position, defaultQueryFilter()) && field.reachable.empty());
    CHECK(bakeFlowField(field, navMesh, target.nodeRef, target.position, defaultQueryFilter()));
    CHECK(isFlowFieldCurrent(field, navMesh));
    CHECK(field.reachable[0] == int32_t(getNodeRefIndex(target.nodeRef)));
    CHECK(getFlowFieldCost(field, target.nodeRef) == 0 && getFlowFieldNext(field, target.nodeRef) == INVALID_NODE_REF);
    // the field reaches what a flood fill from the target reaches: the floor, not the wall and box tops
    FloodFillResult fill;
    floodFillNavMesh(navMesh, &target.nodeRef, 1, fill);
    CHECK(field.reachable.size() == fill.reachable.size() && !fill.unreachable.empty());
    CHECK(getFlowFieldCost(field, boxTop.nodeRef) == INF && getFlowFieldNext(field, boxTop.nodeRef) == INVALID_NODE_REF);
    std::vector<NodeRef> route;
    CHECK(!followFlowField(field, navMesh, boxTop.nodeRef, route) && route.empty());

    // costs grow in settle order, and every step of a route gets nearer to the target
    for (size_t i = 1; i < field.reachable.size(); i++) {
        const size_t index = size_t(field.reachable[i]);
        CHECK(field.costs[size_t(field.reachable[i - 1])] <= field.costs[index]);
        const NodeRef next = field.nextRefs[index];
        CHECK(next != INVALID_NODE_REF && getFlowFieldCost(field, next) <= field.costs[index]);
    }

    // the route from the far side goes around the wall, like the A* path
    CHECK(followFlowField(field, navMesh, start.nodeRef, route) && route.front() == start.nodeRef &&
          route.back() == target.nodeRef);
    FindStraightPathResult straightPath;
    findStraightPath(navMesh, start.position, target.position, route.data(), int(route.size()), -1, 0, straightPath);
    CHECK(straightPath.success && straightPath.path.size() >= 3);
    double routeLength = 0;
    for (size_t i = 1; i < straightPath.path.size(); i++) {
        routeLength += vec3::distance(straightPath.path[i - 1].position, straightPath.path[i].position);
    }
    CHECK(routeLength < 50); // 30 m straight through, about 44 m around the wall end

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
    std::vector<int32_t> ids;
    for (int i = 0; i < 12; i++) {
        const int32_t id = crowd.addAgent(navMesh, {-15.0 + (i % 4) * 1.2, 0, -3.0 + (i / 4) * 1.2}, params);
        CHECK(crowd.requestMoveFlowField(id, target.nodeRef, target.position));
        ids.push_back(id);
    }
    const int32_t stranded = crowd.addAgent(navMesh, boxTop.position, params);
    CHECK(crowd.requestMoveFlowField(stranded, target.nodeRef, target.position));
    CHECK(crowd.flowFieldCount() == 1 && crowd.agentFlowField(ids[0])->revision == 0);

    // the corridor of every agent is the field's route from its polygon
    const auto checkCorridorsFollowField = [&]() {
        const crowd::FlowFieldEntry* entry = crowd.agentFlowField(ids[0]);
        for (const int32_t id : ids) {
            CHECK(crowd.agentFlowField(id) == entry);
            const std::vector<NodeRef>& path = *crowd.agentCorridorPath(id);
            CHECK(followFlowField(entry->field, navMesh, path[0], route) && route == path);
        }
    };

    crowd.update(navMesh, 1.0 / 30);
    CHECK(crowd.agentFlowField(ids[0])->revision == 1);
    Crowd::AgentSnapshot agent;
    for (const int32_t id : ids) CHECK(crowd.getAgent(id, agent) && agent.targetState == AgentTargetState::VALID);
    CHECK(crowd.getAgent(stranded, agent) && agent.targetState == AgentTargetState::FAILED);
    checkCorridorsFollowField();

    // closing a polygon of the route (one that leaves the agents a way round) rebakes the field once,
    // and the agents take the new route; an agent standing on it steps off it first
    const std::vector<NodeRef> firstRoute = *crowd.agentCorridorPath(ids[0]);
    NodeRef closed = INVALID_NODE_REF;
    uint32_t closedFlags = 0;
    FlowField probe;
    for (size_t i = 1; i + 1 < firstRoute.size() && closed == INVALID_NODE_REF; i++) {
        const uint32_t flags = getNodeByRef(navMesh, firstRoute[i])->flags;
        CHECK(setPolyFlags(navMesh, firstRoute[i], 0));
        bakeFlowField(probe, navMesh, target.nodeRef, target.position, defaultQueryFilter());
        if (getFlowFieldCost(probe, firstRoute[0]) < INF) {
            closed = firstRoute[i];
            closedFlags = flags;
        } else {
            CHECK(setPolyFlags(navMesh, firstRoute[i], flags));
        }
    }
    CHECK(closed != INVALID_NODE_REF);
    crowd.update(navMesh, 1.0 / 30);
    CHECK(crowd.agentFlowField(ids[0])->revision == 2);
    CHECK(getFlowFieldCost(crowd.agentFlowField(ids[0])->field, closed) == INF);
    checkCorridorsFollowField();
    for (const int32_t id : ids) {
        const std::vector<NodeRef>& path = *crowd.agentCorridorPath(id);
        CHECK(crowd.getAgent(id, agent) && agent.targetState == AgentTargetState::VALID);
        for (size_t i = 1; i < path.size(); i++) CHECK(path[i] != closed);
    }
    CHECK(setPolyFlags(navMesh, closed, closedFlags));

    for (int frame = 0; frame < 1200; frame++) {
        crowd.update(navMesh, 1.0 / 30);
        for (const int32_t id : ids) {
            CHECK(crowd.getAgent(id, agent));
            CHECK(agent.targetState == AgentTargetState::VALID);
        }
        if (frame % 10 == 0) checkCorridorsFollowField();
    }
    CHECK(crowd.agentFlowField(ids[0])->revision == 3);
    int arrived = 0;
    for (const int32_t id : ids) {
        CHECK(crowd.getAgent(id, agent));
        if (vec3::distance(agent.position, target.position) < 4) arrived++;
    }
    CHECK(arrived == int(ids.size()));

    // a move target or a reset releases the field
    CHECK(crowd.requestMoveTarget(ids[0], target.nodeRef, target.position) && crowd.agentFlowField(ids[0]) == nullptr);
    CHECK(crowd.flowFieldCount() == 1);
    for (const int32_t id : ids) crowd.resetMoveTarget(id);
    CHECK(crowd.removeAgent(stranded) && crowd.flowFieldCount() == 0);
    std::printf("flow field: %d of %d polys reachable, %d agents arrived without a path search\n", int(field.reachable.size()),
                countPolys(navMesh), arrived);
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
    testFlowField(solo);
    testAreaArrival(solo);
    testLiquidChannel();
    testAbreast();
    std::printf("smoke ok\n");
    return 0;
}
