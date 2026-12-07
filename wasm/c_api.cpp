// C ABI exported to JavaScript. Handles are pointers into wasm memory;
// wasm/api.post.js wraps them in classes.
//
// Conventions:
//  - NodeRefs cross the boundary as doubles (exact for 52 bits), -1 = invalid.
//  - Fixed-size arguments are passed as pointers to packed double arrays, laid
//    out as documented at each function and mirrored in api.post.js.
//  - Variable-size results are written to a shared result buffer
//    (navcat_result_f64 / navcat_result_i32) that stays valid until the next
//    call that fills it; the function returns the element count.

#include <emscripten/emscripten.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "navcat/crowd.h"
#include "navcat/generate.h"
#include "navcat/generators.h"
#include "navcat/nav_mesh.h"

using namespace navcat;

namespace {

std::vector<double> g_resultF64;
std::vector<int32_t> g_resultI32;
std::vector<std::string> g_buildLog;
uint32_t g_nextFilterId = 1;

NodeRef refFromJs(double value) { return value < 0 || !std::isfinite(value) ? INVALID_NODE_REF : NodeRef(value); }

double refToJs(NodeRef ref) { return ref == INVALID_NODE_REF ? -1.0 : double(ref); }

Vec3 vec3At(const double* p) { return {p[0], p[1], p[2]}; }

void writeVec3(double* out, const Vec3& v) {
    out[0] = v[0];
    out[1] = v[1];
    out[2] = v[2];
}

const QueryFilter& filterOrDefault(const QueryFilter* filter) { return filter ? *filter : defaultQueryFilter(); }

void captureBuildLog(const BuildContext& ctx) {
    g_buildLog.clear();
    for (const BuildContextLog& log : ctx.logs) {
        const char* prefix = log.type == BuildContextLogType::ERROR     ? "error: "
                             : log.type == BuildContextLogType::WARNING ? "warn: "
                                                                        : "";
        g_buildLog.push_back(prefix + log.message);
    }
}

/**
 * Agent params layout (20 doubles):
 *  0 radius, 1 height, 2 maxAcceleration, 3 maxSpeed, 4 collisionQueryRange,
 *  5 pathOptimizationRange (NaN = default), 6 separationWeight, 7 updateFlags,
 *  8 obstacleAvoidanceUpdateInterval (NaN = default),
 *  9..18 obstacle avoidance: velBias, weightDesVel, weightCurVel, weightSide,
 *        weightToi, horizTime, gridSize, adaptiveDivs, adaptiveRings, adaptiveDepth,
 *  19 cornerOffset (NaN = 0)
 */
AgentParams readAgentParams(const double* p, const QueryFilter* filter) {
    AgentParams params;
    params.radius = p[0];
    params.height = p[1];
    params.maxAcceleration = p[2];
    params.maxSpeed = p[3];
    params.collisionQueryRange = p[4];
    params.pathOptimizationRange = p[5];
    params.separationWeight = p[6];
    params.updateFlags = js::toUint32(p[7]);
    params.obstacleAvoidanceUpdateInterval = p[8];
    params.obstacleAvoidance.velBias = p[9];
    params.obstacleAvoidance.weightDesVel = p[10];
    params.obstacleAvoidance.weightCurVel = p[11];
    params.obstacleAvoidance.weightSide = p[12];
    params.obstacleAvoidance.weightToi = p[13];
    params.obstacleAvoidance.horizTime = p[14];
    params.obstacleAvoidance.gridSize = p[15];
    params.obstacleAvoidance.adaptiveDivs = p[16];
    params.obstacleAvoidance.adaptiveRings = p[17];
    params.obstacleAvoidance.adaptiveDepth = p[18];
    params.cornerOffset = p[19];
    params.queryFilter = filterOrDefault(filter);
    return params;
}

} // namespace

extern "C" {

/* ---------------------------------------------------------------- shared */

EMSCRIPTEN_KEEPALIVE double* navcat_result_f64() { return g_resultF64.data(); }
EMSCRIPTEN_KEEPALIVE int32_t* navcat_result_i32() { return g_resultI32.data(); }

EMSCRIPTEN_KEEPALIVE int navcat_build_log_count() { return int(g_buildLog.size()); }
EMSCRIPTEN_KEEPALIVE const char* navcat_build_log_line(int index) { return g_buildLog[size_t(index)].c_str(); }

/* ---------------------------------------------------------- query filter */

/** areaCosts: 64 doubles or null */
EMSCRIPTEN_KEEPALIVE QueryFilter* navcat_filter_create(uint32_t includeFlags, uint32_t excludeFlags, const double* areaCosts) {
    QueryFilter* filter = new QueryFilter();
    filter->id = g_nextFilterId++;
    filter->includeFlags = includeFlags;
    filter->excludeFlags = excludeFlags;
    if (areaCosts) {
        filter->useAreaCosts = true;
        for (size_t i = 0; i < 64; i++) filter->areaCosts[i] = areaCosts[i];
    }
    return filter;
}

EMSCRIPTEN_KEEPALIVE uint32_t navcat_filter_id(const QueryFilter* filter) { return filter->id; }
EMSCRIPTEN_KEEPALIVE void navcat_filter_destroy(QueryFilter* filter) { delete filter; }

/* ------------------------------------------------------------- nav mesh */

EMSCRIPTEN_KEEPALIVE NavMesh* navcat_navmesh_create() { return new NavMesh(); }
EMSCRIPTEN_KEEPALIVE void navcat_navmesh_destroy(NavMesh* navMesh) { delete navMesh; }

EMSCRIPTEN_KEEPALIVE void navcat_navmesh_set_layout(NavMesh* navMesh, double ox, double oy, double oz, double tileWidth,
                                                    double tileHeight) {
    navMesh->origin = {ox, oy, oz};
    navMesh->tileWidth = tileWidth;
    navMesh->tileHeight = tileHeight;
}

/** out: origin xyz, tileWidth, tileHeight */
EMSCRIPTEN_KEEPALIVE void navcat_navmesh_get_layout(const NavMesh* navMesh, double* out) {
    writeVec3(out, navMesh->origin);
    out[3] = navMesh->tileWidth;
    out[4] = navMesh->tileHeight;
}

EMSCRIPTEN_KEEPALIVE double navcat_navmesh_revision(const NavMesh* navMesh) { return navMesh->revision; }

EMSCRIPTEN_KEEPALIVE int navcat_navmesh_tile_count(const NavMesh* navMesh) {
    int count = 0;
    for (const auto& tile : navMesh->tiles) count += tile ? 1 : 0;
    return count;
}

/** result_i32: tile ids in id order */
EMSCRIPTEN_KEEPALIVE int navcat_navmesh_tile_ids(const NavMesh* navMesh) {
    g_resultI32.clear();
    for (const auto& tile : navMesh->tiles) {
        if (tile) g_resultI32.push_back(tile->id);
    }
    return int(g_resultI32.size());
}

/**
 * out (14 doubles): tileX, tileY, tileLayer, bounds[6], vertexCount, polyCount,
 * polyVertCount, detailVertexCount, detailTriangleCount
 */
EMSCRIPTEN_KEEPALIVE void navcat_tile_header(const NavMesh* navMesh, int tileId, double* out) {
    const NavMeshTile* tile = navMesh->tile(tileId);
    if (!tile) {
        for (int i = 0; i < 14; i++) out[i] = 0;
        return;
    }
    out[0] = tile->tileX;
    out[1] = tile->tileY;
    out[2] = tile->tileLayer;
    for (int i = 0; i < 6; i++) out[3 + i] = tile->bounds[size_t(i)];
    out[9] = double(tile->vertices.size() / 3);
    out[10] = double(tile->polys.size());
    out[11] = double(tile->polyVerts.size());
    out[12] = double(tile->detailVertices.size() / 3);
    out[13] = double(tile->detailTriangles.size() / 4);
}

/**
 * Raw pointer to a tile array: 0 vertices (f64), 1 polys (NavMeshPoly, 4 x i32),
 * 2 polyVerts, 3 polyNeis, 4 detailMeshes (4 x i32), 5 detailVertices (f64),
 * 6 detailTriangles. Only valid until the nav mesh changes.
 */
EMSCRIPTEN_KEEPALIVE const void* navcat_tile_data(const NavMesh* navMesh, int tileId, int which) {
    static_assert(sizeof(NavMeshPoly) == 16, "NavMeshPoly layout is read as 4 int32 by api.post.js");
    static_assert(sizeof(NavMeshPolyDetail) == 16, "NavMeshPolyDetail layout is read as 4 int32 by api.post.js");
    const NavMeshTile* tile = navMesh->tile(tileId);
    if (!tile) return nullptr;
    switch (which) {
    case 0:
        return tile->vertices.data();
    case 1:
        return tile->polys.data();
    case 2:
        return tile->polyVerts.data();
    case 3:
        return tile->polyNeis.data();
    case 4:
        return tile->detailMeshes.data();
    case 5:
        return tile->detailVertices.data();
    case 6:
        return tile->detailTriangles.data();
    default:
        return nullptr;
    }
}

/** result_f64: node ref of every poly in the tile */
EMSCRIPTEN_KEEPALIVE int navcat_tile_poly_refs(const NavMesh* navMesh, int tileId) {
    g_resultF64.clear();
    const NavMeshTile* tile = navMesh->tile(tileId);
    if (!tile) return 0;
    for (int i = 0; i < int(tile->polys.size()); i++)
        g_resultF64.push_back(refToJs(getNodeByTileAndPoly(*navMesh, *tile, i).ref));
    return int(g_resultF64.size());
}

/** out: ref, x, y, z */
EMSCRIPTEN_KEEPALIVE int navcat_navmesh_find_nearest_poly(const NavMesh* navMesh, const double* center, const double* halfExtents,
                                                          const QueryFilter* filter, double* out) {
    FindNearestPolyResult result;
    findNearestPoly(result, *navMesh, vec3At(center), vec3At(halfExtents), filterOrDefault(filter));
    if (!result.success) return 0;
    out[0] = refToJs(result.nodeRef);
    writeVec3(out + 1, result.position);
    return 1;
}

EMSCRIPTEN_KEEPALIVE int navcat_navmesh_is_valid_ref(const NavMesh* navMesh, double ref) {
    return isValidNodeRef(*navMesh, refFromJs(ref)) ? 1 : 0;
}

/** -1 for an invalid ref */
EMSCRIPTEN_KEEPALIVE double navcat_navmesh_get_poly_flags(const NavMesh* navMesh, double ref) {
    const NodeRef nodeRef = refFromJs(ref);
    if (!isValidNodeRef(*navMesh, nodeRef)) return -1;
    return getNodeByRef(*navMesh, nodeRef)->flags;
}

EMSCRIPTEN_KEEPALIVE int navcat_navmesh_set_poly_flags(NavMesh* navMesh, double ref, uint32_t flags) {
    return setPolyFlags(*navMesh, refFromJs(ref), flags) ? 1 : 0;
}

/** out (i32): reachableCount, unreachableCount. result_f64: reachable refs, then unreachable refs */
EMSCRIPTEN_KEEPALIVE void navcat_navmesh_flood_fill(const NavMesh* navMesh, const double* startRefs, int startCount,
                                                    int32_t* out) {
    std::vector<NodeRef> refs(static_cast<size_t>(startCount));
    for (int i = 0; i < startCount; i++) refs[size_t(i)] = refFromJs(startRefs[i]);
    FloodFillResult result;
    floodFillNavMesh(*navMesh, refs.data(), startCount, result);
    g_resultF64.clear();
    for (NodeRef ref : result.reachable) g_resultF64.push_back(refToJs(ref));
    for (NodeRef ref : result.unreachable) g_resultF64.push_back(refToJs(ref));
    out[0] = int32_t(result.reachable.size());
    out[1] = int32_t(result.unreachable.size());
}

/**
 * params (15 doubles): bounds[6], tileX, tileY, tileLayer, borderSize, cellSize,
 * cellHeight, walkableHeight, walkableRadius, walkableClimb. Returns the tile id.
 */
EMSCRIPTEN_KEEPALIVE int navcat_navmesh_add_polygon_tile(NavMesh* navMesh, const double* positions, int positionCount,
                                                         const int32_t* polyVertCounts, const int32_t* polyVerts,
                                                         const uint32_t* polyFlags, const int32_t* polyAreas, int polyCount,
                                                         const double* params) {
    std::vector<ExternalPolygon> polygons(static_cast<size_t>(polyCount));
    int offset = 0;
    for (int i = 0; i < polyCount; i++) {
        ExternalPolygon& polygon = polygons[size_t(i)];
        polygon.vertices.assign(polyVerts + offset, polyVerts + offset + polyVertCounts[i]);
        polygon.flags = polyFlags[i];
        polygon.area = polyAreas[i];
        offset += polyVertCounts[i];
    }

    const Box3 bounds{params[0], params[1], params[2], params[3], params[4], params[5]};
    auto tile = std::make_unique<NavMeshTile>();
    polygonsToNavMeshTilePolys(polygons.data(), polyCount, positions, positionCount, params[9], bounds, *tile);
    polysToTileDetailMesh(*tile);
    tile->bounds = bounds;
    tile->tileX = int32_t(params[6]);
    tile->tileY = int32_t(params[7]);
    tile->tileLayer = int32_t(params[8]);
    tile->cellSize = params[10];
    tile->cellHeight = params[11];
    tile->walkableHeight = params[12];
    tile->walkableRadius = params[13];
    tile->walkableClimb = params[14];
    buildTile(*tile);
    return addTile(*navMesh, std::move(tile));
}

EMSCRIPTEN_KEEPALIVE int navcat_navmesh_remove_tile(NavMesh* navMesh, int x, int y, int layer) {
    return removeTile(*navMesh, x, y, layer) ? 1 : 0;
}

/* ----------------------------------------------------------- generation */

/** options: SoloNavMeshOptions fields in declaration order (17 doubles) */
EMSCRIPTEN_KEEPALIVE NavMesh* navcat_generate_solo(const double* positions, int positionCount, const uint32_t* indices,
                                                   int indexCount, const double* o) {
    SoloNavMeshOptions options;
    options.cellSize = o[0];
    options.cellHeight = o[1];
    options.walkableRadiusVoxels = o[2];
    options.walkableRadiusWorld = o[3];
    options.walkableClimbVoxels = o[4];
    options.walkableClimbWorld = o[5];
    options.walkableHeightVoxels = o[6];
    options.walkableHeightWorld = o[7];
    options.walkableSlopeAngleDegrees = o[8];
    options.borderSize = o[9];
    options.minRegionArea = o[10];
    options.mergeRegionArea = o[11];
    options.maxSimplificationError = o[12];
    options.maxEdgeLength = o[13];
    options.maxVerticesPerPoly = o[14];
    options.detailSampleDistance = o[15];
    options.detailSampleMaxError = o[16];

    auto navMesh = std::make_unique<NavMesh>();
    BuildContext ctx;
    const bool ok = generateSoloNavMesh(positions, positionCount, indices, indexCount, options, *navMesh, ctx);
    captureBuildLog(ctx);
    return ok ? navMesh.release() : nullptr;
}

/** options: the solo layout followed by tileSizeVoxels, tileSizeWorld (19 doubles) */
EMSCRIPTEN_KEEPALIVE NavMesh* navcat_generate_tiled(const double* positions, int positionCount, const uint32_t* indices,
                                                    int indexCount, const double* o) {
    TiledNavMeshOptions options;
    options.cellSize = o[0];
    options.cellHeight = o[1];
    options.walkableRadiusVoxels = o[2];
    options.walkableRadiusWorld = o[3];
    options.walkableClimbVoxels = o[4];
    options.walkableClimbWorld = o[5];
    options.walkableHeightVoxels = o[6];
    options.walkableHeightWorld = o[7];
    options.walkableSlopeAngleDegrees = o[8];
    options.borderSize = o[9];
    options.minRegionArea = o[10];
    options.mergeRegionArea = o[11];
    options.maxSimplificationError = o[12];
    options.maxEdgeLength = o[13];
    options.maxVerticesPerPoly = o[14];
    options.detailSampleDistance = o[15];
    options.detailSampleMaxError = o[16];
    options.tileSizeVoxels = o[17];
    options.tileSizeWorld = o[18];

    auto navMesh = std::make_unique<NavMesh>();
    BuildContext ctx;
    const bool ok = generateTiledNavMesh(positions, positionCount, indices, indexCount, options, *navMesh, ctx);
    captureBuildLog(ctx);
    return ok ? navMesh.release() : nullptr;
}

/**
 * table: per mesh 4 doubles (positions pointer, position count, indices pointer, index count).
 * out (i32): position count, index count. result_f64: positions, result_i32: indices.
 */
EMSCRIPTEN_KEEPALIVE void navcat_merge_positions_and_indices(const double* table, int meshCount, int32_t* out) {
    std::vector<MeshInput> meshes(static_cast<size_t>(meshCount));
    for (int i = 0; i < meshCount; i++) {
        MeshInput& mesh = meshes[size_t(i)];
        mesh.positions = reinterpret_cast<const double*>(uintptr_t(table[i * 4]));
        mesh.positionCount = int(table[i * 4 + 1]);
        mesh.indices = reinterpret_cast<const uint32_t*>(uintptr_t(table[i * 4 + 2]));
        mesh.indexCount = int(table[i * 4 + 3]);
    }
    std::vector<uint32_t> indices;
    mergePositionsAndIndices(meshes.data(), meshCount, g_resultF64, indices);
    g_resultI32.assign(indices.begin(), indices.end());
    out[0] = int32_t(g_resultF64.size());
    out[1] = int32_t(g_resultI32.size());
}

/* ---------------------------------------------------------------- crowd */

EMSCRIPTEN_KEEPALIVE Crowd* navcat_crowd_create(double maxAgentRadius) { return new Crowd(maxAgentRadius); }
EMSCRIPTEN_KEEPALIVE void navcat_crowd_destroy(Crowd* crowd) { delete crowd; }

/**
 * config (9 doubles): maxIterationsPerUpdate, maxIterationsPerAgent,
 * quickSearchIterations, maxObstacleAvoidanceNeighbors,
 * maxAvoidanceSamplesPerUpdate, agentPlacementHalfExtents xyz,
 * maxCollisionIterations
 */
EMSCRIPTEN_KEEPALIVE void navcat_crowd_get_config(const Crowd* crowd, double* out) {
    out[0] = crowd->maxIterationsPerUpdate;
    out[1] = crowd->maxIterationsPerAgent;
    out[2] = crowd->quickSearchIterations;
    out[3] = crowd->maxObstacleAvoidanceNeighbors;
    out[4] = crowd->maxAvoidanceSamplesPerUpdate;
    writeVec3(out + 5, crowd->agentPlacementHalfExtents);
    out[8] = crowd->maxCollisionIterations;
}

EMSCRIPTEN_KEEPALIVE void navcat_crowd_set_config(Crowd* crowd, const double* config) {
    crowd->maxIterationsPerUpdate = config[0];
    crowd->maxIterationsPerAgent = config[1];
    crowd->quickSearchIterations = config[2];
    crowd->maxObstacleAvoidanceNeighbors = config[3];
    crowd->maxAvoidanceSamplesPerUpdate = config[4];
    crowd->agentPlacementHalfExtents = vec3At(config + 5);
    crowd->maxCollisionIterations = config[8];
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_count(const Crowd* crowd) { return crowd->agentCount(); }

EMSCRIPTEN_KEEPALIVE int navcat_crowd_add_agent(Crowd* crowd, const NavMesh* navMesh, const double* position,
                                                const double* params, const QueryFilter* filter) {
    return crowd->addAgent(*navMesh, vec3At(position), readAgentParams(params, filter));
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_set_agent_params(Crowd* crowd, int id, const double* params, const QueryFilter* filter) {
    return crowd->setAgentParams(id, readAgentParams(params, filter)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_set_agent_position(Crowd* crowd, int id, const double* position) {
    return crowd->setAgentPosition(id, vec3At(position)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_remove_agent(Crowd* crowd, int id) { return crowd->removeAgent(id) ? 1 : 0; }

EMSCRIPTEN_KEEPALIVE int navcat_crowd_request_move_target(Crowd* crowd, int id, double targetRef, const double* position) {
    return crowd->requestMoveTarget(id, refFromJs(targetRef), vec3At(position)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_request_move_flow_field(Crowd* crowd, int id, double targetRef, const double* position) {
    return crowd->requestMoveFlowField(id, refFromJs(targetRef), vec3At(position)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_flow_field_count(const Crowd* crowd) { return crowd->flowFieldCount(); }

/** area (6 doubles): center xyz, halfWidth, halfDepth, angle */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_request_move_area(Crowd* crowd, int id, const double* area, int flowField) {
    TargetArea target;
    target.center = vec3At(area);
    target.halfWidth = area[3];
    target.halfDepth = area[4];
    target.angle = area[5];
    return crowd->requestMoveArea(id, target, flowField != 0) ? 1 : 0;
}

/**
 * out (8 doubles): center xyz, halfWidth, halfDepth, angle, phase (crowd::AreaPhase),
 * slot (-1 for none).
 * result_f64: xyz per slot (none until the first agent arrives), result_i32: the
 * agent id per slot, -1 while free.
 * Returns the slot count, -1 when the agent has no area target.
 */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_area(const Crowd* crowd, int id, double* out) {
    int32_t phase = 0;
    int32_t slot = -1;
    const crowd::AreaEntry* entry = crowd->agentArea(id, &phase, &slot);
    if (!entry) return -1;
    writeVec3(out, entry->area.center);
    out[3] = entry->area.halfWidth;
    out[4] = entry->area.halfDepth;
    out[5] = entry->area.angle;
    out[6] = phase;
    out[7] = slot;
    g_resultF64.clear();
    for (const Vec3& position : entry->slots) g_resultF64.insert(g_resultF64.end(), position.begin(), position.end());
    g_resultI32.assign(entry->slotOwners.begin(), entry->slotOwners.end());
    return int(entry->slots.size());
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_request_move_velocity(Crowd* crowd, int id, const double* velocity) {
    return crowd->requestMoveVelocity(id, vec3At(velocity)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE int navcat_crowd_reset_move_target(Crowd* crowd, int id) { return crowd->resetMoveTarget(id) ? 1 : 0; }

EMSCRIPTEN_KEEPALIVE void navcat_crowd_update(Crowd* crowd, const NavMesh* navMesh, double deltaTime) {
    crowd->update(*navMesh, deltaTime);
}

/** a non-finite threshold means "use the agent radius" */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_is_agent_at_target(const Crowd* crowd, int id, double threshold) {
    if (!std::isfinite(threshold)) return crowd->isAgentAtTarget(id) ? 1 : 0;
    return crowd->isAgentAtTarget(id, threshold) ? 1 : 0;
}

/**
 * out (31 doubles): 0 id, 1-3 position, 4-6 velocity, 7-9 desiredVelocity,
 * 10-12 newVelocity, 13-15 displacement, 16-18 targetPosition, 19 desiredSpeed,
 * 20 radius, 21 maxSpeed, 22 state, 23 targetState, 24 targetRef,
 * 25 targetRefIsNull, 26 targetReplan, 27 targetPathIsPartial,
 * 28 targetReached, 29 targetPathfindingTime, 30 topologyOptTime
 */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_get_agent(const Crowd* crowd, int id, double* out) {
    Crowd::AgentSnapshot agent;
    if (!crowd->getAgent(id, agent)) return 0;
    out[0] = agent.id;
    writeVec3(out + 1, agent.position);
    writeVec3(out + 4, agent.velocity);
    writeVec3(out + 7, agent.desiredVelocity);
    writeVec3(out + 10, agent.newVelocity);
    writeVec3(out + 13, agent.displacement);
    writeVec3(out + 16, agent.targetPosition);
    out[19] = agent.desiredSpeed;
    out[20] = agent.radius;
    out[21] = agent.maxSpeed;
    out[22] = agent.state;
    out[23] = agent.targetState;
    out[24] = agent.targetRefIsNull ? -1.0 : refToJs(agent.targetRef);
    out[25] = agent.targetRefIsNull ? 1 : 0;
    out[26] = agent.targetReplan ? 1 : 0;
    out[27] = agent.targetPathIsPartial ? 1 : 0;
    out[28] = agent.targetReached ? 1 : 0;
    out[29] = agent.targetPathfindingTime;
    out[30] = agent.topologyOptTime;
    return 1;
}

/** result_i32: agent ids in ascending order */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_ids(const Crowd* crowd) {
    crowd->getAgentIds(g_resultI32);
    return int(g_resultI32.size());
}

/** result_f64: corridor refs */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_path(const Crowd* crowd, int id) {
    g_resultF64.clear();
    const std::vector<NodeRef>* path = crowd->agentCorridorPath(id);
    if (!path) return 0;
    for (NodeRef ref : *path) g_resultF64.push_back(refToJs(ref));
    return int(g_resultF64.size());
}

/** result_f64: 5 doubles per corner (x, y, z, flags, ref) */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_corners(const Crowd* crowd, int id) {
    g_resultF64.clear();
    const std::vector<StraightPathPoint>* corners = crowd->agentCorners(id);
    if (!corners) return 0;
    for (const StraightPathPoint& corner : *corners) {
        g_resultF64.insert(g_resultF64.end(), corner.position.begin(), corner.position.end());
        g_resultF64.push_back(corner.flags);
        g_resultF64.push_back(refToJs(corner.nodeRef));
    }
    return int(corners->size());
}

/** result_f64: 2 doubles per neighbour (agent id, squared distance) */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_neighbors(const Crowd* crowd, int id) {
    std::vector<int32_t> ids;
    std::vector<double> distSqr;
    const int count = crowd->agentNeighbors(id, ids, distSqr);
    g_resultF64.clear();
    for (int i = 0; i < count; i++) {
        g_resultF64.push_back(ids[size_t(i)]);
        g_resultF64.push_back(distSqr[size_t(i)]);
    }
    return count;
}

/**
 * out (6 doubles): targetRef, target xyz, revision (bumped by every bake, 0 until an
 * update has baked the field), bakeMs.
 * result_f64: 6 doubles per reachable polygon, in order of increasing cost: ref,
 * cost, nextRef (-1 at the target), exit xyz.
 * Returns the polygon count, -1 when the agent follows no flow field.
 */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_agent_flow_field(const Crowd* crowd, int id, double* out) {
    const crowd::FlowFieldEntry* entry = crowd->agentFlowField(id);
    if (!entry) return -1;
    const FlowField& field = entry->field;
    out[0] = refToJs(field.targetRef);
    writeVec3(out + 1, field.targetPosition);
    out[4] = entry->revision;
    out[5] = entry->bakeMs;
    g_resultF64.clear();
    for (const int32_t index : field.reachable) {
        const size_t i = size_t(index);
        g_resultF64.push_back(refToJs(field.nodeRefs[i]));
        g_resultF64.push_back(field.costs[i]);
        g_resultF64.push_back(refToJs(field.nextRefs[i]));
        g_resultF64.insert(g_resultF64.end(), field.exits[i].begin(), field.exits[i].end());
    }
    return int(field.reachable.size());
}

/** result_f64: xyz per agent in slot order, result_i32: matching ids */
EMSCRIPTEN_KEEPALIVE int navcat_crowd_copy_positions(const Crowd* crowd) {
    const int count = crowd->agentCount();
    g_resultF64.resize(size_t(count) * 3);
    g_resultI32.resize(size_t(count));
    return crowd->copyPositions(g_resultF64.data(), g_resultI32.data(), count);
}

EMSCRIPTEN_KEEPALIVE void navcat_crowd_set_profile_enabled(Crowd* crowd, int enabled) { crowd->profile.enabled = enabled != 0; }

EMSCRIPTEN_KEEPALIVE void navcat_crowd_reset_profile(Crowd* crowd) { resetUpdateProfile(crowd->profile); }

/**
 * out (55 doubles): frameCount, totalMs[14], lastMs[14], calls[14], then
 * total/last pairs for avoidance samples, circles, segments, grid rebuilds,
 * grid candidate checks, grid accepted neighbours
 */
EMSCRIPTEN_KEEPALIVE void navcat_crowd_get_profile(const Crowd* crowd, double* out) {
    const CrowdUpdateProfile& p = crowd->profile;
    constexpr int stages = CrowdUpdateStage::COUNT;
    out[0] = p.frameCount;
    for (int i = 0; i < stages; i++) {
        out[1 + i] = p.totalMs[size_t(i)];
        out[1 + stages + i] = p.lastMs[size_t(i)];
        out[1 + stages * 2 + i] = p.calls[size_t(i)];
    }
    double* counters = out + 1 + stages * 3;
    counters[0] = p.totalAvoidanceSamples;
    counters[1] = p.lastAvoidanceSamples;
    counters[2] = p.totalAvoidanceCircles;
    counters[3] = p.lastAvoidanceCircles;
    counters[4] = p.totalAvoidanceSegments;
    counters[5] = p.lastAvoidanceSegments;
    counters[6] = p.totalGridRebuilds;
    counters[7] = p.lastGridRebuilds;
    counters[8] = p.totalGridCandidateChecks;
    counters[9] = p.lastGridCandidateChecks;
    counters[10] = p.totalGridAcceptedNeighbors;
    counters[11] = p.lastGridAcceptedNeighbors;
}

} // extern "C"
