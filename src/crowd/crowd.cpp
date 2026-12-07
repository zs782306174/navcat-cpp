
#include "navcat/crowd.h"

#include <algorithm>
#include <chrono>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

namespace navcat {

namespace {

constexpr int CHECK_LOOKAHEAD = 10;
constexpr double TARGET_REPLAN_DELAY_SECONDS = 1.0;
constexpr double CORNER_RECOMPUTE_MIN_DISTANCE = 0.05;
constexpr double VISIBILITY_OPTIMIZATION_INTERVAL = 0.1;
constexpr double CORRIDOR_MOVE_EPSILON_SQR = 1e-12;
/** seconds */
constexpr double OPT_TIME_THR = 0.5;
constexpr double COLLISION_EPSILON = 1e-6;
/** Grids with more cells are treated as degenerate: such sizes give NaN dims (no neighbours) or an allocation that cannot
 * succeed. */
constexpr double MAX_GRID_CELLS = double(1 << 28);
/** Cap for the normalized avoidance neighbour count; anything near this cannot be allocated. */
constexpr double MAX_AVOIDANCE_NEIGHBORS = double(1 << 30);
constexpr int OBSTACLE_AVOIDANCE_SEGMENTS = 32;
/** neighbour search: the agent's own cell first, then the 8 around it */
constexpr int32_t BLOCK_CELL_X[9] = {0, -1, 0, 1, -1, 1, -1, 0, 1};
constexpr int32_t BLOCK_CELL_Z[9] = {0, -1, -1, -1, 0, 0, 1, 1, 1};
/** collision pairs: the 4 cells of the 3x3 block after a cell, so each pair of cells is visited once */
constexpr int32_t FORWARD_CELL_X[4] = {1, -1, 0, 1};
constexpr int32_t FORWARD_CELL_Z[4] = {0, 1, 1, 1};

/** performance.now(): milliseconds */
double now() {
#ifdef __EMSCRIPTEN__
    return emscripten_get_now();
#else
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double, std::milli>(clock::now().time_since_epoch()).count();
#endif
}

/** sqrt(x * x + z * z): deterministic, and cheaper than the exact js::hypot this code does not need */
inline double length2D(double x, double z) { return std::sqrt(x * x + z * z); }

double normalizeMaxAvoidanceSamples(double value) { return js::isFinite(value) ? js::max(0, std::floor(value)) : INF; }

double normalizeMaxObstacleAvoidanceNeighbors(double value) {
    return js::isFinite(value) ? js::max(0, std::floor(value)) : crowd::DEFAULT_MAX_OBSTACLE_AVOIDANCE_NEIGHBORS;
}

int32_t avoidanceNeighborLimit(double value) {
    const double normalized = normalizeMaxObstacleAvoidanceNeighbors(value);
    return int32_t(normalized > MAX_AVOIDANCE_NEIGHBORS ? MAX_AVOIDANCE_NEIGHBORS : normalized);
}

/** maxCollisionIterations: non-finite → the default, else max(0, floor) */
int collisionIterationLimit(double value) {
    if (!js::isFinite(value)) return int(crowd::DEFAULT_MAX_COLLISION_ITERATIONS);
    if (!(value > 0)) return 0;
    return value >= 2147483647.0 ? 2147483647 : int(std::floor(value));
}

double normalizeObstacleAvoidanceUpdateInterval(double value) { return js::isFinite(value) ? js::max(1, std::floor(value)) : 1; }

/** `pathOptimizationRange` if set, else `radius * 30.0`; a negative or NaN value means unset */
double resolvePathOptimizationRange(const AgentParams& params) {
    return params.pathOptimizationRange >= 0 ? params.pathOptimizationRange : params.radius * 30.0;
}

double normalizeCornerOffset(double value) { return js::isFinite(value) && value > 0 ? value : 0; }

/**
 * maxIterations is a double (possibly fractional or huge). Returns the int
 * limit with the same effect as `itersDone < maxIterations` for a non-negative
 * integer counter.
 */
int iterationLimit(double maxIterations) {
    if (!(maxIterations > 0)) return 0;
    if (maxIterations >= 2147483647.0) return 2147483647;
    return int(std::ceil(maxIterations));
}

void recordProfileStage(CrowdUpdateProfile& profile, int32_t stage, double start) {
    const double elapsed = now() - start;
    profile.lastMs[size_t(stage)] = elapsed;
    profile.totalMs[size_t(stage)] += elapsed;
    profile.calls[size_t(stage)]++;
}

void fillInt(std::vector<int32_t>& values, int32_t start, int32_t end, int32_t value) {
    for (int32_t i = start; i < end; i++) values[size_t(i)] = value;
}

void fillDouble(std::vector<double>& values, int32_t start, int32_t end, double value) {
    for (int32_t i = start; i < end; i++) values[size_t(i)] = value;
}

/** CrowdUpdateFlags::LIQUID applies to agents that follow a flow field or move into an area */
bool isLiquid(const crowd::AgentStore& store, size_t slot) {
    return (store.updateFlags[slot] & CrowdUpdateFlags::LIQUID) != 0 && (store.flowField[slot] >= 0 || store.area[slot] >= 0);
}

/** the agents of one area, or (without areas) of one flow field, are a team that packs with LIQUID */
bool sameTeam(const crowd::AgentStore& store, size_t a, size_t b) {
    if (store.area[a] >= 0 || store.area[b] >= 0) return store.area[a] == store.area[b];
    return store.flowField[a] >= 0 && store.flowField[a] == store.flowField[b];
}

/** slots of an area are this many agent diameters apart, so packed agents nearly touch */
constexpr double AREA_SLOT_SPACING = 1.05;
/** an agent this close to a waiting one (in sums of radii) joins the queue outside a full area */
constexpr double AREA_QUEUE_CONTACT = 1.25;

/* CrowdUpdateFlags::ABREAST */
/** a team's front part: its agents within this distance of its leader, along its way */
constexpr double ABREAST_FRONT_DEPTH = 3.0;
/** the front line is measured in bands this many agent radii (maxAgentRadius) wide across the way */
constexpr double ABREAST_BAND = 2.5;
/** an agent behind the front follows a teammate ahead within atan(0.58), 30 degrees, of its way */
constexpr double ABREAST_FOLLOW_CONE = 0.58;
/** ... that is less than this far away (between their circles) */
constexpr double ABREAST_FOLLOW_RANGE = 1.0;
/** ... and closes up to this gap, at most (gap - ABREAST_FOLLOW_GAP) / ABREAST_FOLLOW_TIME faster than it */
constexpr double ABREAST_FOLLOW_GAP = 0.1;
constexpr double ABREAST_FOLLOW_TIME = 0.5;
/** how far ahead of the front line an agent can be without slowing down */
constexpr double ABREAST_TOLERANCE = 0.3;
/** ahead of the line by this much more, the agent walks at ABREAST_MIN_FACTOR of its speed */
constexpr double ABREAST_RANGE = 1.0;
/** the slowest an agent walks while it waits for the front line */
constexpr double ABREAST_MIN_FACTOR = 0.25;

} // namespace

/* ----------------------------------------------------------------- profile */

CrowdUpdateProfile createUpdateProfile() {
    CrowdUpdateProfile profile;
    profile.enabled = true;
    return profile;
}

void resetUpdateProfile(CrowdUpdateProfile& profile) {
    profile.frameCount = 0;
    profile.totalMs.fill(0);
    profile.lastMs.fill(0);
    profile.calls.fill(0);
    profile.totalAvoidanceSamples = 0;
    profile.lastAvoidanceSamples = 0;
    profile.totalAvoidanceCircles = 0;
    profile.lastAvoidanceCircles = 0;
    profile.totalAvoidanceSegments = 0;
    profile.lastAvoidanceSegments = 0;
    profile.totalGridRebuilds = 0;
    profile.lastGridRebuilds = 0;
    profile.totalGridCandidateChecks = 0;
    profile.lastGridCandidateChecks = 0;
    profile.totalGridAcceptedNeighbors = 0;
    profile.lastGridAcceptedNeighbors = 0;
}

/* ------------------------------------------------------------ construction */

Crowd::Crowd(double radius) : maxAgentRadius(radius), agentPlacementHalfExtents{radius, radius, radius} {
    crowd::createAgentSoA(store_);
    avoidanceQuery_ = obstacle_avoidance::createObstacleAvoidanceQuery(avoidanceNeighborLimit(maxObstacleAvoidanceNeighbors),
                                                                       OBSTACLE_AVOIDANCE_SEGMENTS);
}

int32_t Crowd::slotOf(int32_t id) const {
    if (id < 0 || size_t(id) >= store_.slotById.size()) return -1;
    return store_.slotById[size_t(id)];
}

Vec3 Crowd::storePosition(int32_t slot) const {
    const size_t s = size_t(slot);
    return {store_.positionX[s], store_.positionY[s], store_.positionZ[s]};
}

Vec3 Crowd::storeTargetPosition(int32_t slot) const {
    const size_t s = size_t(slot);
    return {store_.targetPositionX[s], store_.targetPositionY[s], store_.targetPositionZ[s]};
}

/* ------------------------------------------------------------- public API */

int32_t Crowd::addAgent(const NavMesh& navMesh, const Vec3& position, const AgentParams& params) {
    const int32_t agentId = agentIdCounter_++;
    const Vec3 initialPosition = position;

    crowd::AgentData agent;
    agent.height = params.height;
    agent.pathOptimizationRange = resolvePathOptimizationRange(params);
    agent.cornerOffset = normalizeCornerOffset(params.cornerOffset);
    agent.queryFilter = params.queryFilter;
    agent.obstacleAvoidance = params.obstacleAvoidance;
    agent.syncedUpdateFlags = params.updateFlags;

    // registerAgent copies the initial Agent (original position, WALKING) into the store
    const int32_t slot = crowd::registerAgent(store_, agentId, initialPosition, params);
    agents_.push_back(std::move(agent));
    corridors_.emplace_back();
    crowd::AgentData& added = agents_[size_t(slot)];
    store_.avoidanceUpdateInterval[size_t(slot)] =
        normalizeObstacleAvoidanceUpdateInterval(params.obstacleAvoidanceUpdateInterval);

    // find nearest position on navmesh and place the agent there
    findNearestPoly(nearestPolyResult_, navMesh, initialPosition, agentPlacementHalfExtents, added.queryFilter);

    Vec3 nearestPos = initialPosition;
    NodeRef nearestRef = INVALID_NODE_REF;

    if (nearestPolyResult_.success) {
        nearestPos = nearestPolyResult_.position;
        nearestRef = nearestPolyResult_.nodeRef;
    }

    // reset corridor with the found (or invalid) reference. The position goes
    // straight into the store.
    const size_t s = size_t(slot);
    store_.positionX[s] = nearestPos[0];
    store_.positionY[s] = nearestPos[1];
    store_.positionZ[s] = nearestPos[2];
    path_corridor::reset(corridors_[size_t(slot)], nearestRef, nearestPos);

    // set agent state based on whether we found a valid polygon
    // (registerAgent already marked the active lists dirty)
    store_.state[s] = nearestRef != INVALID_NODE_REF ? AgentState::WALKING : AgentState::INVALID;

    return agentId;
}

bool Crowd::removeAgent(int32_t id) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    releaseFlowField(slot);
    releaseArea(slot);
    // unregisterAgent moves the last slot into the removed one; the corridors follow
    const size_t lastSlot = corridors_.size() - 1;
    if (size_t(slot) != lastSlot) corridors_[size_t(slot)] = std::move(corridors_[lastSlot]);
    corridors_.pop_back();
    return crowd::unregisterAgent(store_, agents_, id);
}

bool Crowd::requestMoveTarget(int32_t id, NodeRef targetRef, const Vec3& targetPos) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    releaseFlowField(slot);
    releaseArea(slot);
    setMoveTarget(slot, targetRef, targetPos);
    return true;
}

void Crowd::setMoveTarget(int32_t slot, NodeRef targetRef, const Vec3& targetPos) {
    crowd::AgentData& agent = agents_[size_t(slot)];
    const size_t s = size_t(slot);

    store_.targetRef[s] = targetRef;
    store_.targetPositionX[s] = targetPos[0];
    store_.targetPositionY[s] = targetPos[1];
    store_.targetPositionZ[s] = targetPos[2];
    // the legs kept for the old path's corners
    agent.cornerLegs.count = 0;

    // if the agent already has a corridor path, this is a replan
    agent.targetReplan = false;
    store_.targetState[s] = AgentTargetState::REQUESTING;
    store_.targetPathIsPartial[s] = 0;
    store_.targetReached[s] = 0;
    store_.targetPathfindingTime[s] = 0; // reset timer for new request
}

bool Crowd::requestMoveFlowField(int32_t id, NodeRef targetRef, const Vec3& targetPos) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    releaseArea(slot);
    setMoveFlowField(slot, targetRef, targetPos);
    return true;
}

void Crowd::setMoveFlowField(int32_t slot, NodeRef targetRef, const Vec3& targetPos) {
    // acquired before the agent's current field is released, so re-requesting the
    // same target keeps the baked field
    const int32_t fieldIndex = acquireFlowField(agents_[size_t(slot)].queryFilter, targetRef, targetPos);
    releaseFlowField(slot);
    setMoveTarget(slot, targetRef, targetPos);
    store_.flowField[size_t(slot)] = fieldIndex;
}

bool Crowd::requestMoveArea(int32_t id, const TargetArea& area, bool flowField) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    const size_t s = size_t(slot);
    crowd::AgentData& agent = agents_[s];
    // acquired before the agent's current area is released, so re-requesting the same area keeps its slots
    const int32_t areaIndex = acquireArea(area, agent.queryFilter);
    releaseArea(slot);
    releaseFlowField(slot);
    store_.area[s] = areaIndex;
    agent.areaPhase = crowd::AreaPhase::REQUESTED;
    agent.areaSlot = -1;
    agent.areaFlowField = flowField;
    // updateAreaAgents finds the walkable point to head for before anything reads the target
    setMoveTarget(slot, crowd::NULL_NODE_REF, area.center);
    return true;
}

void Crowd::requestMoveTargetReplan(int32_t slot) {
    // re-requests the current target: targetRef and targetPosition stay as they are
    crowd::AgentData& agent = agents_[size_t(slot)];
    agent.targetReplan = true;
    store_.targetState[size_t(slot)] = AgentTargetState::REQUESTING;
    store_.targetReached[size_t(slot)] = 0;
}

bool Crowd::requestMoveVelocity(int32_t id, const Vec3& velocity) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    crowd::AgentData& agent = agents_[size_t(slot)];
    const size_t s = size_t(slot);
    releaseFlowField(slot);
    releaseArea(slot);

    store_.targetPositionX[s] = velocity[0];
    store_.targetPositionY[s] = velocity[1];
    store_.targetPositionZ[s] = velocity[2];
    store_.targetState[s] = AgentTargetState::VELOCITY;
    agent.targetReplan = false;
    store_.targetRef[s] = INVALID_NODE_REF;
    store_.targetReached[s] = 0;

    return true;
}

bool Crowd::resetMoveTarget(int32_t id) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    crowd::AgentData& agent = agents_[size_t(slot)];
    const size_t s = size_t(slot);
    releaseFlowField(slot);
    releaseArea(slot);

    store_.targetRef[s] = crowd::NULL_NODE_REF;
    store_.targetPositionX[s] = 0;
    store_.targetPositionY[s] = 0;
    store_.targetPositionZ[s] = 0;
    // agent.desiredVelocity: the store value is overwritten by steering before
    // anything reads it; the frozen copy is what a non-walking agent publishes
    store_.desiredVelocityX[s] = 0;
    store_.desiredVelocityY[s] = 0;
    store_.desiredVelocityZ[s] = 0;
    vec3::set(agent.frozenMotion.desiredVelocity, 0, 0, 0);
    agent.targetReplan = false;
    store_.targetState[s] = AgentTargetState::NONE;
    store_.targetPathIsPartial[s] = 0;
    store_.targetReached[s] = 0;

    return true;
}

bool Crowd::setAgentParams(int32_t id, const AgentParams& params) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    crowd::AgentData& agent = agents_[size_t(slot)];
    const size_t s = size_t(slot);

    store_.radius[s] = params.radius;
    store_.maxAcceleration[s] = params.maxAcceleration;
    store_.maxSpeed[s] = params.maxSpeed;
    store_.collisionQueryRange[s] = params.collisionQueryRange;
    store_.separationWeight[s] = params.separationWeight;
    if (store_.updateFlags[s] != params.updateFlags) {
        // syncActiveSlots detects the difference by comparing against syncedUpdateFlags
        store_.updateFlags[s] = params.updateFlags;
        updateFlagsChanged_ = true;
    }

    agent.height = params.height;
    agent.pathOptimizationRange = resolvePathOptimizationRange(params);
    const double cornerOffset = normalizeCornerOffset(params.cornerOffset);
    if (agent.cornerOffset != cornerOffset) {
        agent.cornerOffset = cornerOffset;
        // recompute the corners on the next update, the first leg for the new offset
        store_.cornerCorridorRevision[s] = -1;
        agent.cornerLegs.count = 0;
    }
    agent.queryFilter = params.queryFilter;
    agent.obstacleAvoidance = params.obstacleAvoidance;
    store_.avoidanceUpdateInterval[s] = normalizeObstacleAvoidanceUpdateInterval(params.obstacleAvoidanceUpdateInterval);
    // a flow field is baked for one filter: take the route again from the field for the new one
    const int32_t fieldIndex = store_.flowField[s];
    if (fieldIndex >= 0 && flowFields_[size_t(fieldIndex)].field.filter.id != agent.queryFilter.id &&
        store_.targetState[s] != AgentTargetState::NONE) {
        requestMoveTargetReplan(slot);
    }
    return true;
}

bool Crowd::setAgentPosition(int32_t id, const Vec3& position) {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    const size_t s = size_t(slot);
    store_.positionX[s] = position[0];
    store_.positionY[s] = position[1];
    store_.positionZ[s] = position[2];
    return true;
}

bool Crowd::isAgentAtTarget(int32_t id, double threshold) const {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    const crowd::AgentData& agent = agents_[size_t(slot)];

    // must have a valid target
    if (store_.targetState[size_t(slot)] != AgentTargetState::VALID) return false;

    // check if we have corners and the last corner is marked as END
    if (agent.corners.empty()) return false;

    const StraightPathPoint& endPosition = agent.corners.back();
    const bool isEndOfPath = (endPosition.flags & StraightPathPointFlags::END) != 0;

    if (!isEndOfPath) return false;

    // check distance to the end point
    const double dist = vec3::distance(storePosition(slot), endPosition.position);

    return dist <= threshold;
}

bool Crowd::isAgentAtTarget(int32_t id) const {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    return isAgentAtTarget(id, store_.radius[size_t(slot)]);
}

/* ------------------------------------------------------------- read access */

void Crowd::getAgentIds(std::vector<int32_t>& out) const {
    out.clear();
    for (size_t id = 0; id < store_.slotById.size(); id++) {
        if (store_.slotById[id] >= 0) out.push_back(int32_t(id));
    }
}

bool Crowd::getAgent(int32_t id, AgentSnapshot& out) const {
    const int32_t slot = slotOf(id);
    if (slot < 0) return false;
    const crowd::AgentData& agent = agents_[size_t(slot)];
    const size_t s = size_t(slot);

    out.id = id;
    out.position = storePosition(slot);
    if (store_.state[s] == AgentState::WALKING) {
        out.desiredSpeed = store_.desiredSpeed[s];
        out.desiredVelocity = {store_.desiredVelocityX[s], store_.desiredVelocityY[s], store_.desiredVelocityZ[s]};
        out.newVelocity = {store_.newVelocityX[s], store_.newVelocityY[s], store_.newVelocityZ[s]};
        out.velocity = {store_.velocityX[s], store_.velocityY[s], store_.velocityZ[s]};
        out.displacement = {store_.displacementX[s], store_.displacementY[s], store_.displacementZ[s]};
    } else {
        out.desiredSpeed = agent.frozenMotion.desiredSpeed;
        out.desiredVelocity = agent.frozenMotion.desiredVelocity;
        out.newVelocity = agent.frozenMotion.newVelocity;
        out.velocity = agent.frozenMotion.velocity;
        out.displacement = agent.frozenMotion.displacement;
    }
    out.targetPosition = storeTargetPosition(slot);
    out.radius = store_.radius[s];
    out.height = agent.height;
    out.maxAcceleration = store_.maxAcceleration[s];
    out.maxSpeed = store_.maxSpeed[s];
    out.collisionQueryRange = store_.collisionQueryRange[s];
    out.pathOptimizationRange = agent.pathOptimizationRange;
    out.separationWeight = store_.separationWeight[s];
    out.updateFlags = store_.updateFlags[s];
    out.state = store_.state[s];
    out.targetState = store_.targetState[s];
    out.targetRefIsNull = store_.targetRef[s] == crowd::NULL_NODE_REF;
    out.targetRef = out.targetRefIsNull ? INVALID_NODE_REF : store_.targetRef[s];
    out.targetReplan = agent.targetReplan;
    out.targetPathIsPartial = store_.targetPathIsPartial[s] != 0;
    out.targetReached = store_.targetReached[s] != 0;
    out.targetPathfindingTime = store_.targetPathfindingTime[s];
    out.topologyOptTime = store_.topologyOptTime[s];
    out.obstacleAvoidanceUpdateInterval = store_.avoidanceUpdateInterval[s];
    return true;
}

const path_corridor::PathCorridor* Crowd::agentCorridor(int32_t id) const {
    const int32_t slot = slotOf(id);
    return slot < 0 ? nullptr : &corridors_[size_t(slot)];
}

const std::vector<NodeRef>* Crowd::agentCorridorPath(int32_t id) const {
    const int32_t slot = slotOf(id);
    return slot < 0 ? nullptr : &corridors_[size_t(slot)].path;
}

const std::vector<StraightPathPoint>* Crowd::agentCorners(int32_t id) const {
    const int32_t slot = slotOf(id);
    return slot < 0 ? nullptr : &agents_[size_t(slot)].corners;
}

const local_boundary::LocalBoundary* Crowd::agentBoundary(int32_t id) const {
    const int32_t slot = slotOf(id);
    return slot < 0 ? nullptr : &agents_[size_t(slot)].boundary;
}

const crowd::FlowFieldEntry* Crowd::agentFlowField(int32_t id) const {
    const int32_t slot = slotOf(id);
    if (slot < 0 || store_.flowField[size_t(slot)] < 0) return nullptr;
    return &flowFields_[size_t(store_.flowField[size_t(slot)])];
}

int Crowd::flowFieldCount() const {
    int count = 0;
    for (const crowd::FlowFieldEntry& entry : flowFields_) count += entry.users > 0 ? 1 : 0;
    return count;
}

const crowd::AreaEntry* Crowd::agentArea(int32_t id, int32_t* phase, int32_t* slot) const {
    const int32_t agentSlot = slotOf(id);
    if (agentSlot < 0 || store_.area[size_t(agentSlot)] < 0) return nullptr;
    const crowd::AgentData& agent = agents_[size_t(agentSlot)];
    if (phase) *phase = agent.areaPhase;
    if (slot) *slot = agent.areaSlot;
    return &areas_[size_t(store_.area[size_t(agentSlot)])];
}

int Crowd::agentNeighbors(int32_t id, std::vector<int32_t>& ids, std::vector<double>& distSqr) const {
    // The CSR only changes together with a revision bump, so reading it
    // directly gives the list at the current neighborRevision (including the
    // stale range a freshly registered slot inherits until the next update).
    ids.clear();
    distSqr.clear();
    const int32_t slot = slotOf(id);
    if (slot < 0) return 0;

    const int32_t start = store_.neighborStarts[size_t(slot)];
    const int32_t count = store_.neighborCounts[size_t(slot)];
    for (int32_t i = 0; i < count; i++) {
        const size_t neighborIndex = size_t(start + i);
        if (neighborIndex >= store_.neighborSlots.size()) break;
        const size_t neighborSlot = size_t(store_.neighborSlots[neighborIndex]);
        ids.push_back(neighborSlot < store_.ids.size() ? store_.ids[neighborSlot] : -1);
        distSqr.push_back(store_.neighborDistances[neighborIndex]);
    }
    return int(ids.size());
}

int Crowd::copyPositions(double* out, int32_t* outIds, int capacity) const {
    const int count = store_.count < capacity ? store_.count : (capacity > 0 ? capacity : 0);
    for (int slot = 0; slot < count; slot++) {
        const size_t s = size_t(slot);
        out[s * 3] = store_.positionX[s];
        out[s * 3 + 1] = store_.positionY[s];
        out[s * 3 + 2] = store_.positionZ[s];
        if (outIds) outIds[s] = store_.ids[s];
    }
    return count;
}

/* ------------------------------------------------------- shared path cache */

crowd::SharedPathCache& Crowd::getSharedPathCache(const NavMesh& navMesh) {
    crowd::SharedPathCache& cache = sharedPathCache_;
    if (cache.navMesh != &navMesh) {
        cache.navMesh = &navMesh;
        cache.entryCount = 0;
        cache.entries.clear();
    }
    return cache;
}

const std::vector<NodeRef>* Crowd::getSharedPath(const NavMesh& navMesh, const QueryFilter& filter, NodeRef startRef,
                                                 NodeRef targetRef, const Vec3& targetPosition) {
    crowd::SharedPathCache& cache = getSharedPathCache(navMesh);
    const auto it = cache.entries.find(crowd::SharedPathKey{filter.id, targetRef, startRef});
    if (it == cache.entries.end()) return nullptr;
    const crowd::SharedPathEntry& entry = it->second;
    if (entry.targetPosition[0] != targetPosition[0] || entry.targetPosition[1] != targetPosition[1] ||
        entry.targetPosition[2] != targetPosition[2]) {
        return nullptr;
    }

    for (const NodeRef nodeRef : entry.path) {
        if (!isValidNodeRef(navMesh, nodeRef) || !filter.passFilter(nodeRef, navMesh)) {
            cache.entries.erase(it);
            cache.entryCount--;
            return nullptr;
        }
    }
    return &entry.path;
}

void Crowd::cacheSharedPath(const NavMesh& navMesh, const QueryFilter& filter, NodeRef startRef, NodeRef targetRef,
                            const Vec3& targetPosition, const std::vector<NodeRef>& path) {
    crowd::SharedPathCache& cache = getSharedPathCache(navMesh);
    if (cache.entryCount >= crowd::MAX_SHARED_PATHS) {
        cache.entries.clear();
        cache.entryCount = 0;
    }

    const crowd::SharedPathKey key{filter.id, targetRef, startRef};
    auto it = cache.entries.find(key);
    if (it == cache.entries.end()) {
        cache.entryCount++;
        it = cache.entries.emplace(key, crowd::SharedPathEntry{}).first;
    }
    it->second.targetPosition = targetPosition;
    it->second.path = path;
}

/* ------------------------------------------------------------ flow fields */

int32_t Crowd::acquireFlowField(const QueryFilter& filter, NodeRef targetRef, const Vec3& targetPos) {
    for (size_t index = 0; index < flowFields_.size(); index++) {
        crowd::FlowFieldEntry& entry = flowFields_[index];
        const FlowField& field = entry.field;
        if (entry.users > 0 && field.filter.id == filter.id && field.targetRef == targetRef &&
            field.targetPosition[0] == targetPos[0] && field.targetPosition[1] == targetPos[1] &&
            field.targetPosition[2] == targetPos[2]) {
            entry.users++;
            return int32_t(index);
        }
    }

    const int32_t index = flowFieldPool_.request();
    if (size_t(index) >= flowFields_.size()) flowFields_.resize(size_t(index) + 1);
    crowd::FlowFieldEntry& entry = flowFields_[size_t(index)];
    entry.users = 1;
    entry.revision = 0;
    entry.bakeMs = 0;
    entry.field.targetRef = targetRef;
    entry.field.targetPosition = targetPos;
    entry.field.filter = filter;
    // baked by the next update; a reused entry keeps its array capacity
    entry.field.navMesh = nullptr;
    entry.field.reachable.clear();
    return index;
}

void Crowd::releaseFlowField(int32_t slot) {
    const int32_t index = store_.flowField[size_t(slot)];
    if (index < 0) return;
    store_.flowField[size_t(slot)] = -1;
    if (--flowFields_[size_t(index)].users == 0) flowFieldPool_.release(index);
}

void Crowd::bakeFlowFieldEntry(crowd::FlowFieldEntry& entry, const NavMesh& navMesh) {
    const double start = now();
    // bakeFlowField writes these fields of the entry, so pass copies
    const NodeRef targetRef = entry.field.targetRef;
    const Vec3 targetPosition = entry.field.targetPosition;
    const QueryFilter filter = entry.field.filter;
    bakeFlowField(entry.field, navMesh, targetRef, targetPosition, filter);
    entry.revision++;
    entry.bakeMs = now() - start;
}

void Crowd::updateFlowFieldAgents(const NavMesh& navMesh) {
    if (flowFields_.empty()) return;
    crowd::AgentStore& store = store_;

    bool rebaked = false;
    for (crowd::FlowFieldEntry& entry : flowFields_) {
        if (entry.users > 0 && entry.revision > 0 && !isFlowFieldCurrent(entry.field, navMesh)) {
            bakeFlowFieldEntry(entry, navMesh);
            rebaked = true;
        }
    }

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        const int32_t fieldIndex = store.flowField[s];
        if (fieldIndex < 0 || store.state[s] == AgentState::INVALID) continue;
        const int32_t targetState = store.targetState[s];
        // after a rebake the agents still walking an old route take the new one
        if (targetState == AgentTargetState::REQUESTING ||
            (rebaked && targetState == AgentTargetState::VALID &&
             agents_[s].flowFieldRevision != flowFields_[size_t(fieldIndex)].revision)) {
            applyFlowFieldPath(slot, navMesh);
        }
    }
}

void Crowd::applyFlowFieldPath(int32_t slot, const NavMesh& navMesh) {
    const size_t s = size_t(slot);
    crowd::AgentData& agent = agents_[s];
    const NodeRef targetRef = store_.targetRef[s];
    const Vec3 targetPosition = storeTargetPosition(slot);

    // checkPathValidity may have moved the target, and setAgentParams changed the filter
    const FlowField& requested = flowFields_[size_t(store_.flowField[s])].field;
    if (requested.filter.id != agent.queryFilter.id || requested.targetRef != targetRef ||
        requested.targetPosition[0] != targetPosition[0] || requested.targetPosition[1] != targetPosition[1] ||
        requested.targetPosition[2] != targetPosition[2]) {
        const int32_t fieldIndex = acquireFlowField(agent.queryFilter, targetRef, targetPosition);
        releaseFlowField(slot);
        store_.flowField[s] = fieldIndex;
    }

    // (taken after acquireFlowField, which may grow flowFields_)
    crowd::FlowFieldEntry& entry = flowFields_[size_t(store_.flowField[s])];
    if (!isFlowFieldCurrent(entry.field, navMesh)) bakeFlowFieldEntry(entry, navMesh);

    path_corridor::PathCorridor& corridor = corridors_[s];
    agent.flowFieldRevision = entry.revision;
    agent.targetReplan = false;
    store_.targetPathfindingTime[s] = 0;
    store_.targetPathIsPartial[s] = 0;

    if (!followFlowField(entry.field, navMesh, corridor.firstRef, mergedPath_)) {
        // the agent's polygon cannot reach the target
        path_corridor::reset(corridor, corridor.firstRef, storePosition(slot));
        store_.targetState[s] = AgentTargetState::FAILED;
        return;
    }
    path_corridor::setPath(corridor, targetPosition, mergedPath_);
    store_.targetState[s] = AgentTargetState::VALID;
}

/* ------------------------------------------------------------------ areas */

int32_t Crowd::acquireArea(const TargetArea& area, const QueryFilter& filter) {
    for (size_t index = 0; index < areas_.size(); index++) {
        crowd::AreaEntry& entry = areas_[index];
        const TargetArea& other = entry.area;
        if (entry.users > 0 && entry.filter.id == filter.id && other.center == area.center && other.halfWidth == area.halfWidth &&
            other.halfDepth == area.halfDepth && other.angle == area.angle) {
            entry.users++;
            return int32_t(index);
        }
    }

    const int32_t index = areaPool_.request();
    if (size_t(index) >= areas_.size()) areas_.resize(size_t(index) + 1);
    crowd::AreaEntry& entry = areas_[size_t(index)];
    entry.area = area;
    entry.filter = filter;
    entry.users = 1;
    // resolved on the nav mesh by the next update; a reused entry keeps its array capacity
    entry.navMesh = nullptr;
    entry.navMeshRevision = -1;
    entry.approachRef = INVALID_NODE_REF;
    entry.slotsBuilt = false;
    entry.slots.clear();
    entry.slotRefs.clear();
    entry.slotRows.clear();
    entry.slotOwners.clear();
    entry.freeSlots = 0;
    return index;
}

void Crowd::releaseArea(int32_t slot) {
    const size_t s = size_t(slot);
    const int32_t index = store_.area[s];
    if (index < 0) return;
    crowd::AgentData& agent = agents_[s];
    crowd::AreaEntry& entry = areas_[size_t(index)];
    if (agent.areaSlot >= 0 && size_t(agent.areaSlot) < entry.slotOwners.size() &&
        entry.slotOwners[size_t(agent.areaSlot)] == store_.ids[s]) {
        entry.slotOwners[size_t(agent.areaSlot)] = -1;
        entry.freeSlots++;
    }
    agent.areaSlot = -1;
    store_.area[s] = -1;
    if (--entry.users == 0) areaPool_.release(index);
}

void Crowd::buildAreaSlots(crowd::AreaEntry& entry, const NavMesh& navMesh, const Vec3& from) {
    const TargetArea& area = entry.area;
    const double cosine = js::cos(area.angle);
    const double sine = js::sin(area.angle);

    // fill along the width axis, from the one of the two edges across it that is further from where the
    // first agent comes in
    const double alongWidth = (area.center[0] - from[0]) * cosine - (area.center[2] - from[2]) * sine;
    const double sign = alongWidth >= 0 ? 1 : -1;
    const double fillX = cosine * sign;
    const double fillZ = -sine * sign;
    const double fillExtent = area.halfWidth;
    const double crossExtent = area.halfDepth;
    entry.fillDirection = {fillX, fillZ};
    // (-z, x) is right of (x, z)
    const double crossX = -fillZ;
    const double crossZ = fillX;

    // hexagonally packed rows, the far one first; a side shorter than an agent holds one row or column
    const double radius = maxAgentRadius;
    const double spacing = 2 * radius * AREA_SLOT_SPACING;
    const double rowSpacing = spacing * std::sqrt(3.0) * 0.5;
    const double depthReach = js::max(0, fillExtent - radius);
    const double crossReach = js::max(0, crossExtent - radius);
    const int32_t rows = int32_t(std::floor(2 * depthReach / rowSpacing)) + 1;
    const int32_t columns = int32_t(std::floor(2 * crossReach / spacing)) + 1;

    // only slots that can be reached from the approach point
    FlowField& reach = areaReach_;
    bakeFlowField(reach, navMesh, entry.approachRef, entry.approachPosition, entry.filter);

    entry.slots.clear();
    entry.slotRefs.clear();
    entry.slotRows.clear();
    entry.slotOwners.clear();
    const Vec3 searchHalfExtents{radius * 0.5, agentPlacementHalfExtents[1], radius * 0.5};
    for (int32_t row = 0; row < rows; row++) {
        const double depth = depthReach - row * rowSpacing;
        // every other row is shifted by half a spacing and loses the slot that would stick out
        const double shift = (row & 1) != 0 ? spacing * 0.5 : 0;
        for (int32_t column = 0; column < columns; column++) {
            const double lateral = -(columns - 1) * spacing * 0.5 + column * spacing + shift;
            if (lateral > crossReach + EPSILON) continue;
            const Vec3 point{area.center[0] + fillX * depth + crossX * lateral, area.center[1],
                             area.center[2] + fillZ * depth + crossZ * lateral};
            const FindNearestPolyResult& nearest =
                findNearestPoly(nearestPolyResult_, navMesh, point, searchHalfExtents, entry.filter);
            if (!nearest.success || length2D(nearest.position[0] - point[0], nearest.position[2] - point[2]) > radius * 0.25 ||
                !(getFlowFieldCost(reach, nearest.nodeRef) < INF)) {
                continue;
            }
            entry.slots.push_back(nearest.position);
            entry.slotRefs.push_back(nearest.nodeRef);
            entry.slotRows.push_back(row);
            entry.slotOwners.push_back(-1);
        }
    }
    entry.freeSlots = int32_t(entry.slots.size());
    entry.slotsBuilt = true;
}

bool Crowd::claimAreaSlot(int32_t slot, const NavMesh& navMesh) {
    const size_t s = size_t(slot);
    crowd::AgentData& agent = agents_[s];
    crowd::AreaEntry& entry = areas_[size_t(store_.area[s])];
    const Vec3 position = storePosition(slot);
    if (!entry.slotsBuilt) buildAreaSlots(entry, navMesh, position);

    // the deepest row with a free slot (rows are in order), in it the slot nearest to the agent across the fill direction
    const double crossX = -entry.fillDirection[1];
    const double crossZ = entry.fillDirection[0];
    const double lateral = position[0] * crossX + position[2] * crossZ;
    int32_t best = -1;
    double bestOffset = INF;
    for (size_t i = 0; i < entry.slots.size(); i++) {
        if (best >= 0 && entry.slotRows[i] > entry.slotRows[size_t(best)]) break;
        if (entry.slotOwners[i] >= 0) continue;
        const double offset = std::fabs(entry.slots[i][0] * crossX + entry.slots[i][2] * crossZ - lateral);
        if (best < 0 || offset < bestOffset) {
            best = int32_t(i);
            bestOffset = offset;
        }
    }
    if (best < 0) return false;

    entry.slotOwners[size_t(best)] = store_.ids[s];
    entry.freeSlots--;
    agent.areaSlot = best;
    agent.areaPhase = crowd::AreaPhase::SLOT;
    // the slot is near: its own path, not the shared flow field
    releaseFlowField(slot);
    setMoveTarget(slot, entry.slotRefs[size_t(best)], entry.slots[size_t(best)]);
    return true;
}

void Crowd::updateAreaAgents(const NavMesh& navMesh) {
    if (areas_.empty()) return;
    crowd::AgentStore& store = store_;

    // resolve the areas on this nav mesh; on a changed one the slots are built again and the agents walk in again
    for (size_t index = 0; index < areas_.size(); index++) {
        crowd::AreaEntry& entry = areas_[index];
        if (entry.users == 0 || (entry.navMesh == &navMesh && entry.navMeshRevision == int64_t(navMesh.revision))) continue;
        const bool changed = entry.navMesh != nullptr;
        entry.navMesh = &navMesh;
        entry.navMeshRevision = int64_t(navMesh.revision);
        const double reach = js::max(entry.area.halfWidth, entry.area.halfDepth) + maxAgentRadius;
        const FindNearestPolyResult& nearest = findNearestPoly(nearestPolyResult_, navMesh, entry.area.center,
                                                               {reach, agentPlacementHalfExtents[1], reach}, entry.filter);
        entry.approachRef = nearest.success ? nearest.nodeRef : INVALID_NODE_REF;
        entry.approachPosition = nearest.success ? nearest.position : entry.area.center;
        entry.slotsBuilt = false;
        entry.slots.clear();
        entry.slotRefs.clear();
        entry.slotRows.clear();
        entry.slotOwners.clear();
        entry.freeSlots = 0;
        if (!changed) continue;
        for (int32_t slot = 0; slot < store.count; slot++) {
            if (store.area[size_t(slot)] != int32_t(index)) continue;
            agents_[size_t(slot)].areaPhase = crowd::AreaPhase::REQUESTED;
            agents_[size_t(slot)].areaSlot = -1;
        }
    }

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        const int32_t index = store.area[s];
        if (index < 0 || store.state[s] == AgentState::INVALID) continue;
        crowd::AgentData& agent = agents_[s];
        // (no area is added in this loop, so the reference stays valid)
        const crowd::AreaEntry& entry = areas_[size_t(index)];

        // an agent pushed off its slot by the ones still coming in walks back, so the area keeps its fill
        if (agent.areaPhase == crowd::AreaPhase::SLOT) {
            const Vec3& slotPosition = entry.slots[size_t(agent.areaSlot)];
            const double holdDistance = 2 * store.radius[s];
            if (store.targetReached[s] != 0 &&
                length2D(store.positionX[s] - slotPosition[0], store.positionZ[s] - slotPosition[2]) > holdDistance) {
                store.targetReached[s] = 0;
            }
            continue;
        }

        if (agent.areaPhase == crowd::AreaPhase::REQUESTED) {
            if (entry.approachRef == INVALID_NODE_REF) {
                // nowhere walkable in or near the area
                store.targetState[s] = AgentTargetState::FAILED;
                continue;
            }
            if (agent.areaFlowField) {
                setMoveFlowField(slot, entry.approachRef, entry.approachPosition);
            } else {
                setMoveTarget(slot, entry.approachRef, entry.approachPosition);
            }
            agent.areaPhase = crowd::AreaPhase::APPROACHING;
        }
        // a waiting agent has arrived already and moves in as soon as a slot is free
        if (agent.areaPhase == crowd::AreaPhase::WAITING) {
            if (entry.freeSlots > 0) claimAreaSlot(slot, navMesh);
            continue;
        }
        if (agent.areaPhase != crowd::AreaPhase::APPROACHING) continue;

        // with every slot taken, an agent that walks into the ones waiting joins them, so the queue does not
        // push them into the area
        bool joinsQueue = false;
        if (entry.slotsBuilt && entry.freeSlots == 0) {
            const int32_t neighborStart = store.neighborStarts[s];
            for (int32_t i = neighborStart; i < neighborStart + store.neighborCounts[s] && !joinsQueue; i++) {
                const size_t other = size_t(store.neighborSlots[size_t(i)]);
                const double contact = (store.radius[s] + store.radius[other]) * AREA_QUEUE_CONTACT;
                joinsQueue =
                    store.area[other] == index && agents_[other].areaPhase == crowd::AreaPhase::WAITING &&
                    length2D(store.positionX[s] - store.positionX[other], store.positionZ[s] - store.positionZ[other]) <= contact;
            }
        }

        // arrived: inside the area grown by 2 * maxAgentRadius
        const TargetArea& area = entry.area;
        const double x = store.positionX[s] - area.center[0];
        const double z = store.positionZ[s] - area.center[2];
        const double margin = 2 * maxAgentRadius;
        const double cosine = js::cos(area.angle);
        const double sine = js::sin(area.angle);
        if (!joinsQueue && (std::fabs(x * cosine - z * sine) > area.halfWidth + margin ||
                            std::fabs(x * sine + z * cosine) > area.halfDepth + margin)) {
            continue;
        }
        if (!joinsQueue && claimAreaSlot(slot, navMesh)) continue;
        // every slot is taken: stop here, outside the area, until one is free
        agent.areaPhase = crowd::AreaPhase::WAITING;
        releaseFlowField(slot);
        setMoveTarget(slot, corridors_[s].firstRef, storePosition(slot));
    }
}

/* ---------------------------------------------------------- path handling */

bool Crowd::applyCompletedPath(int32_t slot, const NavMesh& navMesh, const std::vector<NodeRef>& newPath, bool partial) {
    crowd::AgentData& agent = agents_[size_t(slot)];
    const std::vector<NodeRef>& currentPath = corridors_[size_t(slot)].path;
    const size_t currentPathCount = currentPath.size();

    if (currentPathCount == 0 || newPath.empty() || currentPath[currentPathCount - 1] != newPath[0]) {
        return false;
    }

    std::vector<NodeRef>& mergedPath = mergedPath_;
    if (currentPathCount > 1) {
        mergedPath.assign(currentPath.begin(), currentPath.end() - 1);
        mergedPath.insert(mergedPath.end(), newPath.begin(), newPath.end());

        for (int64_t index = 1; index + 1 < int64_t(mergedPath.size()); index++) {
            if (mergedPath[size_t(index - 1)] == mergedPath[size_t(index + 1)]) {
                mergedPath.erase(mergedPath.begin() + std::ptrdiff_t(index - 1), mergedPath.begin() + std::ptrdiff_t(index + 1));
                index = index - 2 > 0 ? index - 2 : 0;
            }
        }
    } else {
        mergedPath.assign(newPath.begin(), newPath.end());
    }

    Vec3 targetPosition = storeTargetPosition(slot);
    if (mergedPath.back() != store_.targetRef[size_t(slot)]) {
        GetClosestPointOnPolyResult closestPointResult;
        const GetClosestPointOnPolyResult& closestPoint =
            getClosestPointOnPoly(closestPointResult, navMesh, mergedPath.back(), storeTargetPosition(slot));
        if (!closestPoint.success) return false;
        targetPosition = closestPoint.position;
        partial = true;
    }

    path_corridor::setPath(corridors_[size_t(slot)], targetPosition, mergedPath);
    store_.targetState[size_t(slot)] = AgentTargetState::VALID;
    store_.targetPathfindingTime[size_t(slot)] = 0;
    store_.targetPathIsPartial[size_t(slot)] = partial ? 1 : 0;
    agent.targetReplan = false;
    store_.targetReached[size_t(slot)] = 0;
    return true;
}

void Crowd::retryOrFailPath(int32_t slot) {
    const size_t s = size_t(slot);
    if (store_.targetRef[s] != crowd::NULL_NODE_REF) {
        store_.targetState[s] = AgentTargetState::REQUESTING;
    } else {
        store_.targetState[s] = AgentTargetState::FAILED;
        store_.targetPathfindingTime[s] = 0;
        store_.targetPathIsPartial[s] = 0;
    }
}

/* ------------------------------------------------------------------ stages */

void Crowd::syncActiveSlots() {
    // Rebuild the active slots when the store is dirty or a slot's updateFlags
    // changed. States only change inside update (and in addAgent, which marks
    // the store dirty). updateFlags change through setAgentParams and are
    // compared against the value at the last sync.
    bool activeChanged = store_.activeSlotsDirty;
    if (updateFlagsChanged_) {
        for (int32_t slot = 0; slot < store_.count; slot++) {
            crowd::AgentData& agent = agents_[size_t(slot)];
            const uint32_t flags = store_.updateFlags[size_t(slot)];
            if (flags != agent.syncedUpdateFlags) activeChanged = true;
            agent.syncedUpdateFlags = flags;
        }
        updateFlagsChanged_ = false;
    }
    if (activeChanged) crowd::rebuildActiveSlots(store_);
}

void Crowd::checkPathValidity(const NavMesh& navMesh, double deltaTime) {
    crowd::AgentStore& store = store_;
    const int64_t navMeshRevision = int64_t(navMesh.revision);
    // A path is checked when its agent plans. After a navmesh change every path
    // is checked in the same update, so no agent keeps walking on a removed polygon.
    const bool navMeshChanged = checkedNavMesh_ != &navMesh || checkedNavMeshRevision_ != navMeshRevision;
    checkedNavMesh_ = &navMesh;
    checkedNavMeshRevision_ = navMeshRevision;

    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const int32_t slot = store.walkingSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);

        store.targetPathfindingTime[s] += deltaTime;
        if (!navMeshChanged && store.planning[s] == 0) continue;

        crowd::AgentData& agent = agents_[s];
        bool replan = false;

        // first check that the current location is valid
        const NodeRef agentNodeRef = corridors_[s].path.empty() ? INVALID_NODE_REF : corridors_[s].path[0];

        if (!isValidNodeRef(navMesh, agentNodeRef)) {
            const Vec3 position = storePosition(slot);
            const FindNearestPolyResult& nearestPolyResult =
                findNearestPoly(nearestPolyResult_, navMesh, position, agentPlacementHalfExtents, agent.queryFilter);

            if (!nearestPolyResult.success) {
                // The agent keeps the motion it had when it left the
                // walking set; the store matches it at this point.
                crowd::AgentMotion& frozen = agent.frozenMotion;
                frozen.desiredSpeed = store.desiredSpeed[s];
                frozen.desiredVelocity = {store.desiredVelocityX[s], store.desiredVelocityY[s], store.desiredVelocityZ[s]};
                frozen.newVelocity = {store.newVelocityX[s], store.newVelocityY[s], store.newVelocityZ[s]};
                frozen.velocity = {store.velocityX[s], store.velocityY[s], store.velocityZ[s]};
                frozen.displacement = {store.displacementX[s], store.displacementY[s], store.displacementZ[s]};

                // mark the agent INVALID in the store and flag the active
                // set for a rebuild
                store.state[s] = AgentState::INVALID;
                store.activeSlotsDirty = true;
                path_corridor::reset(corridors_[s], INVALID_NODE_REF, position);
                local_boundary::resetLocalBoundary(agent.boundary);

                continue;
            }

            path_corridor::fixPathStart(corridors_[s], nearestPolyResult.nodeRef, nearestPolyResult.position);
            local_boundary::resetLocalBoundary(agent.boundary);
            store.positionX[s] = nearestPolyResult.position[0];
            store.positionY[s] = nearestPolyResult.position[1];
            store.positionZ[s] = nearestPolyResult.position[2];

            replan = true;
        }

        // if the agent doesn't have a move target, or is controlled by velocity, no need to recover the target or replan
        if (store.targetState[s] == AgentTargetState::NONE || store.targetState[s] == AgentTargetState::VELOCITY) {
            continue;
        }

        // try to recover move request position
        if (store.targetState[s] != AgentTargetState::NONE && store.targetState[s] != AgentTargetState::FAILED) {
            const NodeRef targetRef = store.targetRef[s];
            if (targetRef == crowd::NULL_NODE_REF || !isValidNodeRef(navMesh, targetRef) ||
                !agent.queryFilter.passFilter(targetRef, navMesh)) {
                // current target is not valid, try to reposition
                const FindNearestPolyResult& nearestPolyResult = findNearestPoly(
                    nearestPolyResult_, navMesh, storeTargetPosition(slot), agentPlacementHalfExtents, agent.queryFilter);

                if (!nearestPolyResult.success) {
                    // could not find location in navmesh, set agent state to invalid
                    store.targetState[s] = AgentTargetState::NONE;
                    store.targetRef[s] = crowd::NULL_NODE_REF;
                    releaseFlowField(slot);
                    releaseArea(slot);
                    path_corridor::reset(corridors_[s], INVALID_NODE_REF, storePosition(slot));
                } else {
                    // target poly became invalid, update to nearest valid poly
                    store.targetRef[s] = nearestPolyResult.nodeRef;
                    store.targetPositionX[s] = nearestPolyResult.position[0];
                    store.targetPositionY[s] = nearestPolyResult.position[1];
                    store.targetPositionZ[s] = nearestPolyResult.position[2];
                    replan = true;
                }
            }
        }

        // Revalidate the look-ahead only when the corridor/NavMesh changed, or
        // until an invalid corridor has been repaired. This avoids scanning up
        // to CHECK_LOOKAHEAD nodes on every frame for stable paths.
        const int64_t corridorRevision = corridors_[s].revision;
        const bool validationIsCurrent = store.pathValidationCorridorRevision[s] == corridorRevision &&
                                         store.pathValidationNavMeshRevision[s] == navMeshRevision &&
                                         store.pathValidationFilters[s] == int64_t(agent.queryFilter.id) &&
                                         store.pathValidationValid[s] != 0;

        if (!validationIsCurrent) {
            const bool corridorValid = path_corridor::corridorIsValid(corridors_[s], CHECK_LOOKAHEAD, navMesh, agent.queryFilter);
            store.pathValidationCorridorRevision[s] = corridorRevision;
            store.pathValidationNavMeshRevision[s] = navMeshRevision;
            store.pathValidationFilters[s] = int64_t(agent.queryFilter.id);
            store.pathValidationValid[s] = corridorValid ? 1 : 0;
            if (!corridorValid) {
                replan = true;
            }
        }

        // if the end of the path is near and it is not the requested location, replan
        if (store.targetState[s] == AgentTargetState::VALID) {
            const std::vector<NodeRef>& path = corridors_[s].path;
            if (store.targetPathfindingTime[s] > TARGET_REPLAN_DELAY_SECONDS && path.size() < size_t(CHECK_LOOKAHEAD) &&
                (path.empty() || path.back() != store.targetRef[s])) {
                replan = true;
            }
        }

        // try to replan path to goal
        if (replan && store.targetState[s] != AgentTargetState::NONE) {
            requestMoveTargetReplan(slot);
        }
    }
}

void Crowd::updateTopologyOptimization(const NavMesh& navMesh, double deltaTime) {
    // iterates the (possibly stale) walking list built at frame start
    int32_t selectedSlot = -1;
    double selectedTime = -INF;

    for (int32_t activeIndex = 0; activeIndex < store_.walkingCount; activeIndex++) {
        const int32_t slot = store_.walkingSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);
        if (store_.targetState[s] == AgentTargetState::NONE || store_.targetState[s] == AgentTargetState::VELOCITY) continue;
        if ((store_.updateFlags[s] & CrowdUpdateFlags::OPTIMIZE_TOPO) == 0) continue;
        // a flow-field route is already the cheapest one
        if (store_.flowField[s] >= 0) continue;

        store_.topologyOptTime[s] += deltaTime;

        if (store_.topologyOptTime[s] >= OPT_TIME_THR && store_.topologyOptTime[s] > selectedTime) {
            selectedSlot = slot;
            selectedTime = store_.topologyOptTime[s];
        }
    }

    if (selectedSlot >= 0) {
        crowd::AgentData& selectedAgent = agents_[size_t(selectedSlot)];
        path_corridor::optimizePathTopology(corridors_[size_t(selectedSlot)], navMesh, selectedAgent.queryFilter,
                                            corridorScratch_);
        store_.topologyOptTime[size_t(selectedSlot)] = 0;
    }
}

void Crowd::updateMoveRequests(const NavMesh& navMesh, double deltaTime) {
    crowd::AgentStore& store = store_;

    // flow-field agents take their route from a baked field instead of a search
    updateFlowFieldAgents(navMesh);

    // Initial searches and continued searches share one budget. This bounds the
    // request-frame cost when a large group receives a target at once.
    double remainingIterations = js::max(0, maxIterationsPerUpdate);
    bool hasContinuedSearch = false;

    for (int32_t slot = 0; slot < store.count; slot++) {
        const int32_t targetState = store.targetState[size_t(slot)];
        // checkPathValidity already advances this timer once for every walking
        // agent. Only sliced searches that remain queued need an additional
        // increment here, matching the legacy update order without making a
        // newly requested target age twice in a single frame.
        if (targetState == AgentTargetState::WAITING_FOR_PATH) {
            store.targetPathfindingTime[size_t(slot)] += deltaTime;
        }
        if (targetState == AgentTargetState::WAITING_FOR_QUEUE || targetState == AgentTargetState::WAITING_FOR_PATH) {
            hasContinuedSearch = true;
        }
    }

    // Once continued searches exist, reserve half of the frame budget for them.
    // This prevents a continuous stream of new targets from starving older A* jobs.
    double requestIterations = hasContinuedSearch ? std::ceil(remainingIterations / 2) : remainingIterations;

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        if (store.state[s] == AgentState::INVALID || store.targetState[s] == AgentTargetState::NONE ||
            store.targetState[s] == AgentTargetState::VELOCITY || store.targetRef[s] == crowd::NULL_NODE_REF ||
            store.flowField[s] >= 0) {
            continue;
        }

        if (store.targetState[s] == AgentTargetState::REQUESTING) {
            const NodeRef startRef = corridors_[s].path.empty() ? INVALID_NODE_REF : corridors_[s].path[0];
            const Vec3 targetPosition = storeTargetPosition(slot);
            const std::vector<NodeRef>* sharedPath =
                getSharedPath(navMesh, agent.queryFilter, startRef, store.targetRef[s], targetPosition);
            if (sharedPath) {
                path_corridor::setPath(corridors_[s], targetPosition, *sharedPath);
                store.targetState[s] = AgentTargetState::VALID;
                store.targetPathfindingTime[s] = 0;
                store.targetPathIsPartial[s] = 0;
                agent.targetReplan = false;
                continue;
            }

            if (requestIterations <= 0) continue;

            const Vec3 position = storePosition(slot);

            // init the pathfinding query and state
            initSlicedFindNodePath(navMesh, agent.slicedQuery, startRef, store.targetRef[s], position, targetPosition,
                                   agent.queryFilter);

            // quick search
            const double quickIterations = js::min(quickSearchIterations, requestIterations);
            const int iterationsPerformed = updateSlicedFindNodePath(navMesh, agent.slicedQuery, iterationLimit(quickIterations));
            requestIterations -= iterationsPerformed;
            remainingIterations -= iterationsPerformed;

            // finalize the partial path from quick search
            if (agent.targetReplan) {
                finalizeSlicedFindNodePathPartial(navMesh, agent.slicedQuery, corridors_[s].path.data(),
                                                  int(corridors_[s].path.size()), pathResult_);
            } else {
                finalizeSlicedFindNodePath(navMesh, agent.slicedQuery, pathResult_);
            }

            std::vector<NodeRef>& reqPath = pathResult_.path;
            const size_t reqPathCount = reqPath.size();
            Vec3 reqPos = targetPosition;

            // if we got a path from the quick search
            if (reqPathCount > 0) {
                // check if this is a partial path (didn't reach target)
                if (reqPath[reqPathCount - 1] != store.targetRef[s]) {
                    // partial path - constrain target position inside the last polygon
                    GetClosestPointOnPolyResult closestPointResult;
                    const GetClosestPointOnPolyResult& closestPoint =
                        getClosestPointOnPoly(closestPointResult, navMesh, reqPath[reqPathCount - 1], targetPosition);

                    if (closestPoint.success) {
                        reqPos = closestPoint.position;
                    } else {
                        // failed to constrain position, fall back to current position
                        reqPos = position;
                        reqPath[0] = corridors_[s].path[0];
                        reqPath.resize(1);
                    }
                }
            } else {
                // could not find any path, start the request from current location
                reqPos = position;
                reqPath.assign(1, corridors_[s].path.empty() ? INVALID_NODE_REF : corridors_[s].path[0]);
            }

            // immediately set the corridor with the partial path
            path_corridor::setPath(corridors_[s], reqPos, reqPath);
            // (reqPath may have been truncated, in which case the target was not reached)
            const bool quickSearchReachedTarget =
                reqPathCount > 0 && reqPathCount - 1 < reqPath.size() && reqPath[reqPathCount - 1] == store.targetRef[s];
            store.targetPathIsPartial[s] = reqPathCount > 0 && !quickSearchReachedTarget ? 1 : 0;

            // check if we reached the target with the quick search
            if (quickSearchReachedTarget) {
                // reached target - we're done!
                cacheSharedPath(navMesh, agent.queryFilter, startRef, store.targetRef[s], targetPosition, reqPath);
                store.targetState[s] = AgentTargetState::VALID;
                store.targetPathfindingTime[s] = 0;
                agent.targetReplan = false;
            } else {
                // partial path - queue for full pathfinding
                store.targetState[s] = AgentTargetState::WAITING_FOR_QUEUE;
            }
        }
    }

    // process agents in WAITING_FOR_QUEUE - transition all waiting agents to full pathfinding
    int32_t pathfindingAgentCount = 0;
    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        if (store.targetState[s] == AgentTargetState::WAITING_FOR_QUEUE) {
            // initialize the full pathfinding query once when entering WAITING_FOR_PATH
            // start from the last polygon in the corridor (where partial path ended)
            const std::vector<NodeRef>& corridorPath = corridors_[s].path;
            const NodeRef startRef = corridorPath.empty() ? INVALID_NODE_REF : corridorPath.back();

            const std::vector<NodeRef>* sharedPath =
                getSharedPath(navMesh, agent.queryFilter, startRef, store.targetRef[s], storeTargetPosition(slot));
            if (sharedPath) {
                if (!applyCompletedPath(slot, navMesh, *sharedPath, false)) retryOrFailPath(slot);
                continue;
            }

            initSlicedFindNodePath(navMesh, agent.slicedQuery, startRef, store.targetRef[s], corridors_[s].target,
                                   storeTargetPosition(slot), agent.queryFilter);

            store.targetState[s] = AgentTargetState::WAITING_FOR_PATH;
            store.pathfindingSlots[size_t(pathfindingAgentCount++)] = slot;
        } else if (store.targetState[s] == AgentTargetState::WAITING_FOR_PATH) {
            const std::vector<NodeRef>* sharedPath = getSharedPath(navMesh, agent.queryFilter, agent.slicedQuery.startNodeRef,
                                                                   store.targetRef[s], storeTargetPosition(slot));
            if (sharedPath) {
                if (!applyCompletedPath(slot, navMesh, *sharedPath, false)) retryOrFailPath(slot);
                continue;
            }
            store.pathfindingSlots[size_t(pathfindingAgentCount++)] = slot;
        }
    }

    // sort agents by targetReplanTime (longest waiting gets priority)
    for (int32_t index = 1; index < pathfindingAgentCount; index++) {
        const int32_t slot = store.pathfindingSlots[size_t(index)];
        const double time = store.targetPathfindingTime[size_t(slot)];
        int32_t insertAt = index;
        while (insertAt > 0 && store.targetPathfindingTime[size_t(store.pathfindingSlots[size_t(insertAt - 1)])] < time) {
            store.pathfindingSlots[size_t(insertAt)] = store.pathfindingSlots[size_t(insertAt - 1)];
            insertAt--;
        }
        store.pathfindingSlots[size_t(insertAt)] = slot;
    }

    for (int32_t index = 0; index < pathfindingAgentCount; index++) {
        const int32_t slot = store.pathfindingSlots[size_t(index)];
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        SlicedNodePathQuery& query = agent.slicedQuery;
        const std::vector<NodeRef>* sharedPath =
            getSharedPath(navMesh, query.filter, query.startNodeRef, query.endNodeRef, query.endPosition);
        if (sharedPath && applyCompletedPath(slot, navMesh, *sharedPath, false)) continue;

        if ((query.status & SlicedFindNodePathStatusFlags::IN_PROGRESS) != 0 && remainingIterations > 0) {
            // allocate iterations for this agent (minimum 1, maximum remaining)
            const double iterationsForAgent = js::min(maxIterationsPerAgent, remainingIterations);

            const int iterationsPerformed = updateSlicedFindNodePath(navMesh, query, iterationLimit(iterationsForAgent));
            remainingIterations -= iterationsPerformed;
        }

        if ((query.status & SlicedFindNodePathStatusFlags::FAILURE) != 0) {
            // pathfinding failed
            store.targetState[s] = AgentTargetState::FAILED;
            store.targetPathfindingTime[s] = 0;
            store.targetPathIsPartial[s] = 0;
        } else if ((query.status & SlicedFindNodePathStatusFlags::SUCCESS) != 0) {
            const bool partial = (query.status & SlicedFindNodePathStatusFlags::PARTIAL_RESULT) != 0;
            const NodeRef startRef = query.startNodeRef;
            const NodeRef targetRef = query.endNodeRef;
            const Vec3 targetPosition = query.endPosition;
            finalizeSlicedFindNodePath(navMesh, query, pathResult_);
            const std::vector<NodeRef>& newPath = pathResult_.path;

            if (!partial && !newPath.empty() && newPath.back() == targetRef) {
                cacheSharedPath(navMesh, query.filter, startRef, targetRef, targetPosition, newPath);
            }

            if (!applyCompletedPath(slot, navMesh, newPath, partial)) retryOrFailPath(slot);
        }
    }
}

void Crowd::selectPlanningAgents() {
    crowd::AgentStore& store = store_;

    for (int32_t slot = 0; slot < store.count; slot++) store.planning[size_t(slot)] = 1;
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        if ((store.updateFlags[s] & CrowdUpdateFlags::OBSTACLE_AVOIDANCE) == 0) continue;
        // a packed liquid agent on a held velocity would walk into the agents around it
        if (isLiquid(store, s)) continue;
        const double interval = store.avoidanceUpdateInterval[s];
        if (interval <= 1) continue;
        // one avoidance solve every `interval` updates, phased by the tick (which starts at the agent id)
        const double tick = store.avoidanceUpdateTick[s]++;
        store.planning[s] = tick - std::floor(tick / interval) * interval == 0 ? 1 : 0;
    }
}

void Crowd::updateNeighbours(int32_t maxNeighbors, double deltaTime, CrowdUpdateProfile* profile) {
    crowd::AgentStore& store = store_;

    // Uniform grid spatial partitioning. The CSR membership is reused while
    // agents remain in their cells; the nearest neighbours and collision pairs
    // are refreshed every frame for correct avoidance/collision response.
    double maxQueryRange = 0;
    double maxRadius = 0;
    double maxFrameTravel = 0;
    const double safeDeltaTime = js::isFinite(deltaTime) ? js::max(0, deltaTime) : 0;

    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        maxQueryRange = js::max(maxQueryRange, store.collisionQueryRange[s]);
        maxRadius = js::max(maxRadius, store.radius[s]);
        double possibleSpeed = js::max(store.maxSpeed[s], length2D(store.velocityX[s], store.velocityZ[s]));
        if (store.targetState[s] == AgentTargetState::VELOCITY) {
            possibleSpeed = js::max(possibleSpeed, length2D(store.targetPositionX[s], store.targetPositionZ[s]));
        }
        maxFrameTravel = js::max(maxFrameTravel, possibleSpeed * safeDeltaTime);
    }

    // Nearest-neighbour lists live at slot * maxNeighbors: an agent's list (and
    // separation push) is only rebuilt when it plans, and kept in between.
    if (store.neighborStride != maxNeighbors) {
        store.neighborStride = maxNeighbors;
        fillInt(store.neighborCounts, 0, store.count, 0);
    }
    for (int32_t slot = 0; slot < store.count; slot++) {
        if (store.state[size_t(slot)] == AgentState::WALKING) continue;
        store.neighborCounts[size_t(slot)] = 0;
        store.separationCount[size_t(slot)] = 0;
    }
    const auto clearNeighbours = [&store]() {
        fillInt(store.neighborCounts, 0, store.count, 0);
        fillDouble(store.separationCount, 0, store.count, 0);
        store.neighborCount = 0;
        store.collisionPairCount = 0;
        store.gridBuilt = false;
        store.neighborRevision++;
    };
    if (store.walkingCount == 0) {
        clearNeighbours();
        return;
    }

    // The public neighbour range may be smaller than an agent diameter. The
    // broad phase still has to cover every physically overlapping pair, which
    // the 3x3 cells around an agent do. Half the range keeps the first 3x3
    // block small in dense crowds, where it already holds the nearest neighbours.
    const double cellSize = js::max(maxQueryRange * 0.5, maxRadius * 2 + maxFrameTravel * 2);
    if (cellSize < 0.01) {
        clearNeighbours();
        return;
    }

    bool rebuildGrid = !store.gridBuilt || store.gridCellSize != cellSize;
    if (!rebuildGrid) {
        for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
            const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
            const double ix = std::floor((store.positionX[s] - store.gridMinX) / cellSize);
            const double iz = std::floor((store.positionZ[s] - store.gridMinZ) / cellSize);
            if (ix < 0 || iz < 0 || ix >= store.gridWidth || iz >= store.gridHeight) {
                rebuildGrid = true;
                break;
            }
            const double key = iz * store.gridWidth + ix;
            if (double(store.gridCellBySlot[s]) != key) {
                rebuildGrid = true;
                break;
            }
        }
    }

    if (rebuildGrid) {
        if (profile) {
            profile->lastGridRebuilds++;
            profile->totalGridRebuilds++;
        }
        double minX = INF;
        double minZ = INF;
        double maxX = -INF;
        double maxZ = -INF;
        for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
            const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
            const double x = store.positionX[s];
            const double z = store.positionZ[s];
            minX = js::min(minX, x);
            minZ = js::min(minZ, z);
            maxX = js::max(maxX, x);
            maxZ = js::max(maxZ, z);
        }

        const double gridWidthValue = std::ceil((maxX - minX) / cellSize) + 1;
        const double gridHeightValue = std::ceil((maxZ - minZ) / cellSize) + 1;
        if (!(gridWidthValue * gridHeightValue <= MAX_GRID_CELLS)) {
            // Degenerate grid: non-finite positions or a huge extent. There are
            // no neighbours or collision pairs this frame.
            clearNeighbours();
            return;
        }

        const int32_t gridWidth = int32_t(gridWidthValue);
        const int32_t gridHeight = int32_t(gridHeightValue);
        const int32_t gridSize = gridWidth * gridHeight;
        crowd::ensureGridCapacity(store, gridSize);
        store.gridMinX = minX;
        store.gridMinZ = minZ;
        store.gridCellSize = cellSize;
        store.gridWidth = gridWidth;
        store.gridHeight = gridHeight;
        fillInt(store.gridCounts, 0, gridSize, 0);

        for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
            const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
            const int32_t ix = int32_t(std::floor((store.positionX[s] - minX) / cellSize));
            const int32_t iz = int32_t(std::floor((store.positionZ[s] - minZ) / cellSize));
            const int32_t key = iz * gridWidth + ix;
            store.gridCellBySlot[s] = key;
            store.gridCounts[size_t(key)]++;
        }

        store.gridOffsets[0] = 0;
        for (int32_t cell = 0; cell < gridSize; cell++) {
            store.gridOffsets[size_t(cell + 1)] = store.gridOffsets[size_t(cell)] + store.gridCounts[size_t(cell)];
            store.gridCursors[size_t(cell)] = store.gridOffsets[size_t(cell)];
        }

        for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
            const int32_t slot = store.walkingSlots[size_t(activeIndex)];
            const int32_t key = store.gridCellBySlot[size_t(slot)];
            store.gridSlots[size_t(store.gridCursors[size_t(key)]++)] = slot;
        }
        store.gridBuilt = true;
    }

    const int32_t gridWidth = store.gridWidth;
    const int32_t gridHeight = store.gridHeight;
    const double minX = store.gridMinX;
    const double minZ = store.gridMinZ;

    // positions and radii in grid order, so the candidate loops read memory in sequence
    for (int32_t gridIndex = 0; gridIndex < store.walkingCount; gridIndex++) {
        const size_t o = size_t(store.gridSlots[size_t(gridIndex)]);
        store.gridPositionX[size_t(gridIndex)] = store.positionX[o];
        store.gridPositionY[size_t(gridIndex)] = store.positionY[o];
        store.gridPositionZ[size_t(gridIndex)] = store.positionZ[o];
        store.gridRadius[size_t(gridIndex)] = store.radius[o];
    }
    const int32_t* gridSlots = store.gridSlots.data();
    const int32_t* gridOffsets = store.gridOffsets.data();
    const double* gridX = store.gridPositionX.data();
    const double* gridY = store.gridPositionY.data();
    const double* gridZ = store.gridPositionZ.data();
    const double* gridRadius = store.gridRadius.data();

    crowd::ensureNeighborCapacity(store, int64_t(store.count) * maxNeighbors);
    neighbourScratch_.resize(size_t(maxNeighbors));
    // grid indices of the nearest neighbours of the current agent, sorted by distance
    int32_t* nearest = neighbourScratch_.data();
    double candidateCount = 0;

    // Collision pairs: every pair of agents in the same or adjacent cells, visited
    // once (cellSize covers the collision horizon). Collision candidates are
    // independent of the configurable neighbour range. Include the maximum
    // distance two agents can close during this frame so integration cannot
    // create an untracked one-frame overlap.
    int32_t pairCount = 0;
    int32_t* pairA = store.collisionPairA.data();
    int32_t* pairB = store.collisionPairB.data();
    int64_t pairCapacity = int64_t(store.collisionPairA.size());
    const double travel = maxFrameTravel * 2;
    for (int32_t cellZ = 0; cellZ < gridHeight; cellZ++) {
        for (int32_t cellX = 0; cellX < gridWidth; cellX++) {
            const size_t cellKey = size_t(cellZ * gridWidth + cellX);
            const int32_t cellStart = gridOffsets[cellKey];
            const int32_t cellEnd = gridOffsets[cellKey + 1];
            if (cellStart == cellEnd) continue;

            // the cells after this one in the 3x3 block: the cell itself (later
            // agents only), the next one in the row and the three in the next row
            int32_t rangeStart[4];
            int32_t rangeEnd[4];
            int32_t rangeCount = 0;
            int64_t candidates = cellEnd - cellStart;
            for (int32_t forward = 0; forward < 4; forward++) {
                const int32_t checkX = cellX + FORWARD_CELL_X[forward];
                const int32_t checkZ = cellZ + FORWARD_CELL_Z[forward];
                if (checkX < 0 || checkX >= gridWidth || checkZ >= gridHeight) continue;
                const size_t forwardKey = size_t(checkZ * gridWidth + checkX);
                if (gridOffsets[forwardKey] == gridOffsets[forwardKey + 1]) continue;
                rangeStart[rangeCount] = gridOffsets[forwardKey];
                rangeEnd[rangeCount] = gridOffsets[forwardKey + 1];
                candidates += rangeEnd[rangeCount] - rangeStart[rangeCount];
                rangeCount++;
            }
            if (pairCount + (cellEnd - cellStart) * candidates > pairCapacity) {
                store.collisionPairCount = pairCount;
                crowd::ensureCollisionPairCapacity(store, pairCount + (cellEnd - cellStart) * candidates);
                pairA = store.collisionPairA.data();
                pairB = store.collisionPairB.data();
                pairCapacity = int64_t(store.collisionPairA.size());
            }

            for (int32_t gridIndex = cellStart; gridIndex < cellEnd; gridIndex++) {
                const int32_t slot = gridSlots[gridIndex];
                const double x = gridX[gridIndex];
                const double y = gridY[gridIndex];
                const double z = gridZ[gridIndex];
                const double radius = gridRadius[gridIndex];
                const auto testPairs = [&](int32_t start, int32_t end) {
                    candidateCount += end - start;
                    for (int32_t other = start; other < end; other++) {
                        const double combinedRadius = radius + gridRadius[other];
                        const double diffY = y - gridY[other];
                        if (!(std::fabs(diffY) < combinedRadius)) continue;
                        const double diffX = x - gridX[other];
                        const double diffZ = z - gridZ[other];
                        const double collisionHorizon = combinedRadius + travel;
                        if (diffX * diffX + diffZ * diffZ < collisionHorizon * collisionHorizon) {
                            pairA[pairCount] = slot;
                            pairB[pairCount] = gridSlots[other];
                            pairCount++;
                        }
                    }
                };
                testPairs(gridIndex + 1, cellEnd);
                for (int32_t range = 0; range < rangeCount; range++) testPairs(rangeStart[range], rangeEnd[range]);
            }
        }
    }

    // Nearest neighbours of the planning agents, from the 3x3 cells around the
    // agent (own cell first) and, while they can hold a nearer agent within
    // range than the current furthest of the list, the rings around them.
    const int32_t gridRings = gridWidth > gridHeight ? gridWidth : gridHeight;
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const int32_t slot = store.walkingSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);
        // the agents that do not plan keep their last nearest list and separation push
        if (store.planning[s] == 0) continue;

        const double queryRange = store.collisionQueryRange[s];
        const double queryRangeSqr = queryRange * queryRange;
        const double x = store.positionX[s];
        const double y = store.positionY[s];
        const double z = store.positionZ[s];
        const int32_t cellX = int32_t(std::floor((x - minX) / cellSize));
        const int32_t cellZ = int32_t(std::floor((z - minZ) / cellSize));

        const size_t neighborStart = s * size_t(maxNeighbors);
        double* distances = store.neighborDistances.data() + neighborStart;
        int32_t count = 0;
        // a candidate joins the nearest list when it is nearer than this
        double limit = maxNeighbors > 0 ? queryRangeSqr : -INF;

        const auto scanCell = [&](int32_t cellStart, int32_t cellEnd) {
            candidateCount += cellEnd - cellStart;
            for (int32_t cellIndex = cellStart; cellIndex < cellEnd; cellIndex++) {
                const double diffX = x - gridX[cellIndex];
                const double diffY = y - gridY[cellIndex];
                const double diffZ = z - gridZ[cellIndex];
                const double distSqr = diffX * diffX + diffY * diffY + diffZ * diffZ;
                if (!(distSqr < limit) || gridSlots[cellIndex] == slot) continue;

                // insert into the sorted nearest list, dropping the furthest when full
                int32_t insertAt = count < maxNeighbors ? count++ : maxNeighbors - 1;
                while (insertAt > 0 && distSqr < distances[insertAt - 1]) {
                    distances[insertAt] = distances[insertAt - 1];
                    nearest[insertAt] = nearest[insertAt - 1];
                    insertAt--;
                }
                distances[insertAt] = distSqr;
                nearest[insertAt] = cellIndex;
                if (count == maxNeighbors) limit = distances[count - 1];
            }
        };

        for (int32_t cell = 0; cell < 9; cell++) {
            const int32_t checkX = cellX + BLOCK_CELL_X[cell];
            const int32_t checkZ = cellZ + BLOCK_CELL_Z[cell];
            if (checkX < 0 || checkX >= gridWidth || checkZ < 0 || checkZ >= gridHeight) continue;
            const size_t cellKey = size_t(checkZ * gridWidth + checkX);
            scanCell(gridOffsets[cellKey], gridOffsets[cellKey + 1]);
        }

        const double ringLimit = queryRange / cellSize;
        const int32_t maxRing = ringLimit > 1 ? int32_t(js::min(std::ceil(ringLimit), double(gridRings))) : 1;
        for (int32_t ring = 2; ring <= maxRing; ring++) {
            // every agent in this ring is at least (ring - 1) cells away
            const double ringDistance = (ring - 1) * cellSize;
            if (!(ringDistance * ringDistance < limit)) break;

            for (int32_t checkZ = cellZ - ring; checkZ <= cellZ + ring; checkZ++) {
                if (checkZ < 0 || checkZ >= gridHeight) continue;
                const bool edgeRow = checkZ == cellZ - ring || checkZ == cellZ + ring;
                for (int32_t checkX = cellX - ring; checkX <= cellX + ring; checkX += edgeRow ? 1 : ring * 2) {
                    if (checkX < 0 || checkX >= gridWidth) continue;
                    const size_t cellKey = size_t(checkZ * gridWidth + checkX);
                    const int32_t cellStart = gridOffsets[cellKey];
                    const int32_t cellEnd = gridOffsets[cellKey + 1];
                    if (cellStart == cellEnd) continue;

                    // skip cells with no point nearer than the limit
                    const double cellMinX = minX + checkX * cellSize;
                    const double cellMinZ = minZ + checkZ * cellSize;
                    const double gapX = js::max(0, js::max(cellMinX - x, x - (cellMinX + cellSize)));
                    const double gapZ = js::max(0, js::max(cellMinZ - z, z - (cellMinZ + cellSize)));
                    if (!(gapX * gapX + gapZ * gapZ < limit)) continue;
                    scanCell(cellStart, cellEnd);
                }
            }
        }

        // nearest list as slots, and the separation push from it (applied by steering)
        int32_t* slots = store.neighborSlots.data() + neighborStart;
        for (int32_t i = 0; i < count; i++) slots[i] = gridSlots[nearest[i]];

        double separationX = 0;
        double separationZ = 0;
        double separationCount = 0;
        if ((store.updateFlags[s] & CrowdUpdateFlags::SEPARATION) != 0) {
            const double invSeparationDist = 1.0 / queryRange;
            const double separationWeight = store.separationWeight[s];
            for (int32_t i = 0; i < count; i++) {
                const double diffX = x - gridX[nearest[i]];
                const double diffZ = z - gridZ[nearest[i]];
                const double distSqr = diffX * diffX + diffZ * diffZ;
                if (distSqr < 0.00001 || distSqr > queryRangeSqr) continue;

                const double dist = std::sqrt(distSqr);
                const double weight = separationWeight * (1.0 - dist * invSeparationDist * (dist * invSeparationDist));
                const double scale = weight / dist;
                separationX += diffX * scale;
                separationZ += diffZ * scale;
                separationCount += 1.0;
            }
        }
        store.separationX[s] = separationX;
        store.separationZ[s] = separationZ;
        store.separationCount[s] = separationCount;

        store.neighborStarts[s] = int32_t(neighborStart);
        store.neighborCounts[s] = count;
    }

    int32_t neighborCount = 0;
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        neighborCount += store.neighborCounts[size_t(store.walkingSlots[size_t(activeIndex)])];
    }

    store.collisionPairCount = pairCount;
    store.neighborCount = neighborCount;
    if (profile) {
        profile->lastGridCandidateChecks += candidateCount;
        profile->totalGridCandidateChecks += candidateCount;
        profile->lastGridAcceptedNeighbors += neighborCount;
        profile->totalGridAcceptedNeighbors += neighborCount;
    }
    store.neighborRevision++;
}

void Crowd::updateLocalBoundaries(const NavMesh& navMesh) {
    const int64_t navMeshRevision = int64_t(navMesh.revision);

    for (int32_t activeIndex = 0; activeIndex < store_.walkingCount; activeIndex++) {
        const int32_t slot = store_.walkingSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        if (store_.state[s] != AgentState::WALKING) continue;
        // the boundary segments are only read by the avoidance solve of a planning agent
        if (store_.planning[s] == 0) continue;
        if (corridors_[s].path.empty()) {
            continue;
        }

        // update boundary if agent has moved significantly or if boundary is invalid
        const Vec3 position = storePosition(slot);
        const double updateThreshold = store_.collisionQueryRange[s] * 0.25;
        const double movedDistance = vec3::distance(position, agent.boundary.center);

        const bool needsRefresh = movedDistance > updateThreshold || agent.boundary.navMeshRevision != navMeshRevision ||
                                  agent.boundary.queryFilterId != int64_t(agent.queryFilter.id) || agent.boundary.polys.empty();

        if (needsRefresh) {
            local_boundary::updateLocalBoundary(agent.boundary, corridors_[s].path[0], position, store_.collisionQueryRange[s],
                                                navMesh, agent.queryFilter, boundaryScratch_);
        }
    }
}

void Crowd::updateCorners(const NavMesh& navMesh, double deltaTime) {
    crowd::AgentStore& store = store_;

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        // The early exits only clear desiredVelocity for non-walking agents. For
        // WALKING agents the store value is overwritten by steering, so only the
        // frozen copy of a non-walking agent needs it.
        if (store.state[s] != AgentState::WALKING || store.targetState[s] == AgentTargetState::NONE ||
            store.targetState[s] == AgentTargetState::VELOCITY) {
            if (store.state[s] != AgentState::WALKING) vec3::set(agent.frozenMotion.desiredVelocity, 0, 0, 0);
            continue;
        }

        if (store.state[s] != AgentState::WALKING || store.targetState[s] != AgentTargetState::VALID) {
            continue;
        }

        // corners are only read by the steering of a planning agent
        if (store.planning[s] == 0) {
            if ((store.updateFlags[s] & CrowdUpdateFlags::OPTIMIZE_VIS) != 0) store.visibilityOptimizationTime[s] += deltaTime;
            continue;
        }

        const double cornerDeltaX = store.positionX[s] - store.cornerPositionX[s];
        const double cornerDeltaZ = store.positionZ[s] - store.cornerPositionZ[s];
        const double cornerRecomputeDistance = js::max(CORNER_RECOMPUTE_MIN_DISTANCE, store.radius[s] * 0.5);
        const bool cornerPositionDirty =
            cornerDeltaX * cornerDeltaX + cornerDeltaZ * cornerDeltaZ >= cornerRecomputeDistance * cornerRecomputeDistance;
        const bool corridorDirty = store.cornerCorridorRevision[s] != corridors_[s].revision;
        bool nearIntermediateCorner = false;
        if (!agent.corners.empty() && (agent.corners[0].flags & StraightPathPointFlags::END) == 0) {
            const Vec3& firstCorner = agent.corners[0].position;
            const double firstCornerDeltaX = firstCorner[0] - store.positionX[s];
            const double firstCornerDeltaZ = firstCorner[2] - store.positionZ[s];
            nearIntermediateCorner = firstCornerDeltaX * firstCornerDeltaX + firstCornerDeltaZ * firstCornerDeltaZ <=
                                     cornerRecomputeDistance * cornerRecomputeDistance;
        }

        if (agent.corners.empty() || cornerPositionDirty || corridorDirty || nearIntermediateCorner) {
            if (!path_corridor::findCorners(corridors_[s], navMesh, 3, agent.corners, corridorScratch_, agent.cornerOffset,
                                            agent.queryFilter, &agent.cornerLegs)) {
                store.cornerCorridorRevision[s] = -1;
                continue;
            }

            store.cornerPositionX[s] = store.positionX[s];
            store.cornerPositionZ[s] = store.positionZ[s];
            store.cornerCorridorRevision[s] = corridors_[s].revision;
        }

        // check to see if the corner after the next corner is directly visible, and short cut to there
        // (a flow-field route is kept as the field gives it)
        if ((store.updateFlags[s] & CrowdUpdateFlags::OPTIMIZE_VIS) != 0 && store.flowField[s] < 0 && !agent.corners.empty()) {
            store.visibilityOptimizationTime[s] += deltaTime;
            if (store.visibilityOptimizationTime[s] >= VISIBILITY_OPTIMIZATION_INTERVAL) {
                store.visibilityOptimizationTime[s] -= VISIBILITY_OPTIMIZATION_INTERVAL;
                const size_t targetIndex = agent.corners.size() > 1 ? 1 : 0;
                const Vec3 target = agent.corners[targetIndex].position;
                path_corridor::optimizePathVisibility(corridors_[s], target, agent.pathOptimizationRange, navMesh,
                                                      agent.queryFilter, corridorScratch_);
            }
        }
    }
}

void Crowd::updateOffMeshConnectionTriggers() {
    // Off-mesh connections are not supported, so no corner is ever an off-mesh
    // node and no agent is triggered. The active-slot rebuild point is kept.
    if (store_.activeSlotsDirty) crowd::rebuildActiveSlots(store_);
}

double Crowd::getDistanceToGoal(int32_t slot, double range) const {
    const std::vector<StraightPathPoint>& corners = agents_[size_t(slot)].corners;
    if (corners.empty()) return range;

    const StraightPathPoint& endPosition = corners.back();
    if ((endPosition.flags & StraightPathPointFlags::END) == 0) return range;

    const double dx = endPosition.position[0] - store_.positionX[size_t(slot)];
    const double dz = endPosition.position[2] - store_.positionZ[size_t(slot)];
    return js::min(range, std::sqrt(dx * dx + dz * dz));
}

void Crowd::stopAgentMotion(int32_t slot) {
    const size_t s = size_t(slot);
    store_.desiredSpeed[s] = 0;
    store_.desiredVelocityX[s] = 0;
    store_.desiredVelocityY[s] = 0;
    store_.desiredVelocityZ[s] = 0;
    store_.newVelocityX[s] = 0;
    store_.newVelocityY[s] = 0;
    store_.newVelocityZ[s] = 0;
    store_.velocityX[s] = 0;
    store_.velocityY[s] = 0;
    store_.velocityZ[s] = 0;
}

void Crowd::updateAbreastFronts() {
    crowd::AgentStore& store = store_;
    abreastTeams_.assign(size_t(store.count), -1);
    abreastProgress_.assign(size_t(store.count), -INF);
    abreastKeys_.clear();

    // the ABREAST agents walking to one target are a team; each walks towards its next corner
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        if ((store.updateFlags[s] & CrowdUpdateFlags::ABREAST) == 0 || store.targetState[s] != AgentTargetState::VALID ||
            store.targetReached[s] != 0 || agents_[s].corners.empty()) {
            continue;
        }
        const Vec3& corner = agents_[s].corners[0].position;
        const double length = length2D(corner[0] - store.positionX[s], corner[2] - store.positionZ[s]);
        if (length < EPSILON) continue;
        const crowd::AbreastKey key{store.targetRef[s],
                                    {store.targetPositionX[s], store.targetPositionY[s], store.targetPositionZ[s]}};
        size_t team = 0;
        while (team < abreastKeys_.size() && !(abreastKeys_[team] == key)) team++;
        if (team == abreastKeys_.size()) abreastKeys_.push_back(key);
        abreastTeams_[s] = int32_t(team);
    }
    const size_t teams = abreastKeys_.size();
    if (teams == 0) return;

    // a team stops keeping abreast once its first agent arrives: the others crowd in around the target as they come
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        if ((store.updateFlags[s] & CrowdUpdateFlags::ABREAST) == 0 || store.targetReached[s] == 0) continue;
        const crowd::AbreastKey key{store.targetRef[s],
                                    {store.targetPositionX[s], store.targetPositionY[s], store.targetPositionZ[s]}};
        for (size_t team = 0; team < teams; team++) {
            if (!(abreastKeys_[team] == key)) continue;
            for (int32_t& member : abreastTeams_) member = member == int32_t(team) ? -1 : member;
        }
    }

    // the team's way: the mean of its agents' ways, then of the ways of its front part, the agents within
    // ABREAST_FRONT_DEPTH of its leader along it (in a turn, the way the front walks)
    const auto direction = [&](size_t s) {
        const Vec3& corner = agents_[s].corners[0].position;
        const double x = corner[0] - store.positionX[s];
        const double z = corner[2] - store.positionZ[s];
        const double length = length2D(x, z);
        return Vec2{x / length, z / length};
    };
    std::vector<Vec2>& ways = abreastWays_;
    std::vector<double>& leaders = abreastLines_;
    for (int pass = 0; pass < 2; pass++) {
        std::vector<Vec2> sums(teams, Vec2{0, 0});
        for (size_t s = 0; s < abreastTeams_.size(); s++) {
            const int32_t team = abreastTeams_[s];
            if (team < 0 || (pass == 1 && !(abreastProgress_[s] >= leaders[size_t(team)] - ABREAST_FRONT_DEPTH))) continue;
            const Vec2 way = direction(s);
            sums[size_t(team)][0] += way[0];
            sums[size_t(team)][1] += way[1];
        }
        ways.assign(teams, Vec2{0, 0});
        for (size_t team = 0; team < teams; team++) {
            const double length = length2D(sums[team][0], sums[team][1]);
            if (length > EPSILON) ways[team] = {sums[team][0] / length, sums[team][1] / length};
        }
        leaders.assign(teams, -INF);
        for (size_t s = 0; s < abreastTeams_.size(); s++) {
            const int32_t team = abreastTeams_[s];
            if (team < 0) continue;
            abreastProgress_[s] = store.positionX[s] * ways[size_t(team)][0] + store.positionZ[s] * ways[size_t(team)][1];
            leaders[size_t(team)] = js::max(leaders[size_t(team)], abreastProgress_[s]);
        }
    }

    // the front line: across the way, bands ABREAST_BAND wide; the line is the furthest back of the bands' leaders
    std::vector<crowd::AbreastSample>& samples = abreastSamples_;
    samples.clear();
    for (size_t s = 0; s < abreastTeams_.size(); s++) {
        const int32_t team = abreastTeams_[s];
        if (team < 0 || !(abreastProgress_[s] >= leaders[size_t(team)] - ABREAST_FRONT_DEPTH)) continue;
        const Vec2& way = ways[size_t(team)];
        samples.push_back({team, int32_t(s), -store.positionX[s] * way[1] + store.positionZ[s] * way[0], abreastProgress_[s]});
    }
    std::sort(samples.begin(), samples.end(), [](const crowd::AbreastSample& a, const crowd::AbreastSample& b) {
        return a.team != b.team ? a.team < b.team : a.across < b.across;
    });
    const double band = maxAgentRadius * ABREAST_BAND;
    std::vector<double> lines(teams, INF);
    abreastLeads_.assign(size_t(store.count), 0);
    for (size_t i = 0; i < samples.size();) {
        const int32_t team = samples[i].team;
        const double bandEnd = samples[i].across + band;
        size_t bandLeader = i;
        for (; i < samples.size() && samples[i].team == team && samples[i].across < bandEnd; i++) {
            if (samples[i].progress > samples[bandLeader].progress) bandLeader = i;
        }
        abreastLeads_[size_t(samples[bandLeader].slot)] = 1;
        lines[size_t(team)] = js::min(lines[size_t(team)], samples[bandLeader].progress);
    }
    abreastLines_.swap(lines);
}

void Crowd::updateSteering() {
    crowd::AgentStore& store = store_;

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        if (store.targetState[s] == AgentTargetState::VELOCITY) {
            store.desiredVelocityX[s] = store.targetPositionX[s];
            store.desiredVelocityY[s] = store.targetPositionY[s];
            store.desiredVelocityZ[s] = store.targetPositionZ[s];
            continue;
        }

        if (store.targetReached[s] != 0) {
            stopAgentMotion(slot);
            continue;
        }

        const double positionX = store.positionX[s];
        const double positionZ = store.positionZ[s];
        const bool planning = store.planning[s] != 0;
        if (planning) {
            // whether the corridor ends at the target; between plans the last value is used
            const std::vector<NodeRef>& corridorPath = corridors_[s].path;
            const NodeRef targetRef = store.targetRef[s];
            store.finalGoal[s] = store.targetPathIsPartial[s] == 0 && targetRef != crowd::NULL_NODE_REF &&
                                         !corridorPath.empty() && corridorPath.back() == targetRef
                                     ? 1
                                     : 0;
        }
        const bool isFinalGoal = store.targetState[s] == AgentTargetState::VALID && store.finalGoal[s] != 0;
        double finalGoalDistance = INF;

        if (isFinalGoal) {
            finalGoalDistance = length2D(store.targetPositionX[s] - positionX, store.targetPositionZ[s] - positionZ);
            const double arrivalRadius = js::max(0.01, store.radius[s]);
            if (finalGoalDistance <= arrivalRadius) {
                store.targetReached[s] = 1;
                stopAgentMotion(slot);
                continue;
            }
        }

        // the desired velocity is only read by the avoidance solve of a planning agent
        if (!planning) continue;
        const std::vector<StraightPathPoint>& corners = agents_[s].corners;

        double desiredX = 0;
        double desiredZ = 0;

        // calculate steering direction
        if (!corners.empty()) {
            const Vec3& p0 = corners[0].position;
            double directionX = p0[0] - positionX;
            double directionZ = p0[2] - positionZ;

            // anticipate the turn after the next corner; a liquid agent does not, cutting towards that corner
            // would cross the agents beside it
            if ((store.updateFlags[s] & CrowdUpdateFlags::ANTICIPATE_TURNS) != 0 && !isLiquid(store, s)) {
                const Vec3& p1 = corners[corners.size() > 1 ? 1 : 0].position;
                double direction1X = p1[0] - positionX;
                double direction1Z = p1[2] - positionZ;
                const double length0 = std::sqrt(directionX * directionX + directionZ * directionZ);
                const double length1 = std::sqrt(direction1X * direction1X + direction1Z * direction1Z);

                if (length1 > 0.001) {
                    direction1X /= length1;
                    direction1Z /= length1;
                }

                directionX -= direction1X * length0 * 0.5;
                directionZ -= direction1Z * length0 * 0.5;
            }

            const double directionLength = std::sqrt(directionX * directionX + directionZ * directionZ);
            if (directionLength > 0) {
                const double speed = store.maxSpeed[s] / directionLength;
                desiredX = directionX * speed;
                desiredZ = directionZ * speed;
            }
        }

        // calculate speed scale, handles slowdown at the end of the path
        const double slowDownRadius = js::max(0.01, store.radius[s] * 2);
        const double speedScale = getDistanceToGoal(slot, slowDownRadius) / slowDownRadius;
        double allowedSpeed = store.maxSpeed[s] * speedScale;

        desiredX *= speedScale;
        desiredZ *= speedScale;

        if (isFinalGoal) {
            const double arrivalRadius = js::max(0.01, store.radius[s]);
            const double brakingDistance = js::max(0, finalGoalDistance - arrivalRadius);
            const double brakingSpeed = std::sqrt(2 * js::max(0, store.maxAcceleration[s]) * brakingDistance);
            allowedSpeed = js::min(allowedSpeed, brakingSpeed);
            const double speed = length2D(desiredX, desiredZ);
            if (speed > allowedSpeed && speed > 0) {
                const double scale = allowedSpeed / speed;
                desiredX *= scale;
                desiredZ *= scale;
            }
        }

        // keep abreast: an agent ahead of its team's front line slows down until the line is level with it
        if (s < abreastTeams_.size() && abreastTeams_[s] >= 0) {
            const int32_t team = abreastTeams_[s];
            const double ahead = abreastProgress_[s] - abreastLines_[size_t(team)] - ABREAST_TOLERANCE;
            if (ahead > 0) {
                const double factor = js::max(ABREAST_MIN_FACTOR, 1 - ahead / ABREAST_RANGE);
                desiredX *= factor;
                desiredZ *= factor;
                allowedSpeed *= factor;
            }
            // the rows behind keep their distance to a slower teammate right ahead, instead of closing up on a
            // waiting front (band leaders do not: a lagging one has to catch up)
            const double speed = length2D(desiredX, desiredZ);
            if (abreastLeads_[s] == 0 && speed > 0.001) {
                const double forwardX = desiredX / speed;
                const double forwardZ = desiredZ / speed;
                double cap = INF;
                const int32_t start = store.neighborStarts[s];
                for (int32_t i = start; i < start + store.neighborCounts[s]; i++) {
                    const size_t other = size_t(store.neighborSlots[size_t(i)]);
                    // only a teammate that waits for the front line holds the agents behind it back
                    if (abreastTeams_[other] != team ||
                        !(abreastProgress_[other] - abreastLines_[size_t(team)] - ABREAST_TOLERANCE > 0)) {
                        continue;
                    }
                    const double dx = store.positionX[other] - positionX;
                    const double dz = store.positionZ[other] - positionZ;
                    const double along = dx * forwardX + dz * forwardZ;
                    const double gap = along - store.radius[s] - store.radius[other];
                    if (along <= 0 || gap > ABREAST_FOLLOW_RANGE ||
                        std::fabs(-dx * forwardZ + dz * forwardX) > along * ABREAST_FOLLOW_CONE) {
                        continue;
                    }
                    const double otherSpeed = store.velocityX[other] * forwardX + store.velocityZ[other] * forwardZ;
                    cap = js::min(cap, js::max(0, otherSpeed + (gap - ABREAST_FOLLOW_GAP) / ABREAST_FOLLOW_TIME));
                }
                if (cap < speed) {
                    desiredX *= cap / speed;
                    desiredZ *= cap / speed;
                    allowedSpeed = js::min(allowedSpeed, cap);
                }
            }
        }

        store.desiredSpeed[s] = allowedSpeed;

        // separation, summed over the neighbours by updateNeighbours
        if ((store.updateFlags[s] & CrowdUpdateFlags::SEPARATION) != 0) {
            const double w = store.separationCount[s];
            if (w > 0.0001) {
                double pushX = store.separationX[s] / w;
                double pushZ = store.separationZ[s] / w;
                // The agents ahead do not push this one back along its walking direction:
                // the agents at the front are already at full speed, so only the back of a
                // group would be slowed, and with one top speed it never catches up again.
                const double walkSpeed = length2D(desiredX, desiredZ);
                if (walkSpeed > 0.001) {
                    const double forward = (pushX * desiredX + pushZ * desiredZ) / walkSpeed;
                    if (forward < 0) {
                        pushX -= forward * desiredX / walkSpeed;
                        pushZ -= forward * desiredZ / walkSpeed;
                    }
                }
                desiredX += pushX;
                desiredZ += pushZ;

                // clamp desired velocity to desired speed
                const double speedSqr = desiredX * desiredX + desiredZ * desiredZ;
                const double desiredSqr = allowedSpeed * allowedSpeed;
                if (speedSqr > desiredSqr && speedSqr > 0) {
                    const double scale = std::sqrt(desiredSqr / speedSqr);
                    desiredX *= scale;
                    desiredZ *= scale;
                }
            }
        }

        store.desiredVelocityX[s] = desiredX;
        store.desiredVelocityY[s] = 0;
        store.desiredVelocityZ[s] = desiredZ;
    }
}

void Crowd::updateVelocityPlanning(int32_t maxAvoidanceNeighbors, double maxAvoidanceSamples, CrowdUpdateProfile* profile) {
    crowd::AgentStore& store = store_;

    // Non-avoidance agents only copy desired velocity; keep the expensive
    // obstacle query loop limited to the dedicated active list.
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        if (store.state[s] != AgentState::WALKING) continue;
        if ((store.updateFlags[s] & CrowdUpdateFlags::OBSTACLE_AVOIDANCE) != 0) continue;
        store.newVelocityX[s] = store.desiredVelocityX[s];
        store.newVelocityY[s] = store.desiredVelocityY[s];
        store.newVelocityZ[s] = store.desiredVelocityZ[s];
    }

    double remainingSamples = maxAvoidanceSamples;
    for (int32_t activeIndex = 0; activeIndex < store.avoidanceCount; activeIndex++) {
        const int32_t slot = store.avoidanceSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);
        if (store.state[s] != AgentState::WALKING) continue;
        if (store.targetReached[s] != 0) {
            stopAgentMotion(slot);
            continue;
        }
        // reuse the last safe velocity between solves (see selectPlanningAgents)
        if (store.planning[s] == 0) continue;
        if (remainingSamples <= 0) continue;
        crowd::AgentData& agent = agents_[s];

        obstacle_avoidance::ObstacleAvoidanceQuery& query = avoidanceQuery_;
        if (query.maxCircles != maxAvoidanceNeighbors) {
            obstacle_avoidance::setObstacleAvoidanceCircleCapacity(query, maxAvoidanceNeighbors);
        }
        // reset obstacle query
        obstacle_avoidance::resetObstacleAvoidanceQuery(query);

        // add neighboring agents as circular obstacles; a liquid agent packs against the agents of its own flow field
        // (collisions keep them apart) and avoids only the others
        const int32_t neighborStart = store.neighborStarts[s];
        const int32_t neighborEnd = neighborStart + store.neighborCounts[s];
        const bool packs = isLiquid(store, s);
        for (int32_t neighborIndex = neighborStart; neighborIndex < neighborEnd; neighborIndex++) {
            const size_t neighborSlot = size_t(store.neighborSlots[size_t(neighborIndex)]);
            if (packs && sameTeam(store, s, neighborSlot)) continue;
            obstacle_avoidance::addCircleObstacleValues(
                query, store.positionX[neighborSlot], store.positionY[neighborSlot], store.positionZ[neighborSlot],
                store.radius[neighborSlot], store.velocityX[neighborSlot], store.velocityZ[neighborSlot],
                store.desiredVelocityX[neighborSlot], store.desiredVelocityZ[neighborSlot]);
        }

        // add boundary segments as obstacles
        for (int32_t segmentIndex = 0; segmentIndex < agent.boundary.segmentCount; segmentIndex++) {
            const std::array<double, 6>& seg = agent.boundary.segments[size_t(segmentIndex)].s;

            // only add segments that are in front of the agent
            const double triArea =
                (store.positionX[s] - seg[0]) * (seg[5] - seg[2]) - (store.positionZ[s] - seg[2]) * (seg[3] - seg[0]);

            if (triArea < 0.0) continue;

            obstacle_avoidance::addSegmentObstacleValues(query, seg[0], seg[2], seg[3], seg[5]);
        }

        const Vec3 position{store.positionX[s], store.positionY[s], store.positionZ[s]};
        const Vec3 velocity{store.velocityX[s], store.velocityY[s], store.velocityZ[s]};
        const Vec3 desiredVelocity{store.desiredVelocityX[s], store.desiredVelocityY[s], store.desiredVelocityZ[s]};
        Vec3 result{0, 0, 0};

        // sample safe velocity using adaptive sampling
        const int samples = obstacle_avoidance::sampleVelocityAdaptive(
            query, position, store.radius[s], store.maxSpeed[s], velocity, desiredVelocity, agent.obstacleAvoidance, result);
        remainingSamples -= samples;
        if (profile) {
            profile->lastAvoidanceSamples += samples;
            profile->totalAvoidanceSamples += samples;
            profile->lastAvoidanceCircles += query.circleCount;
            profile->totalAvoidanceCircles += query.circleCount;
            profile->lastAvoidanceSegments += query.segmentCount;
            profile->totalAvoidanceSegments += query.segmentCount;
        }
        store.newVelocityX[s] = result[0];
        store.newVelocityY[s] = result[1];
        store.newVelocityZ[s] = result[2];
    }
}

void Crowd::integrate(double deltaTime) {
    crowd::AgentStore& store = store_;

    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
        if (store.state[s] != AgentState::WALKING) continue;

        // fake dynamic constraint - limit acceleration
        const double maxDelta = store.maxAcceleration[s] * deltaTime;
        double deltaVelocityX = store.newVelocityX[s] - store.velocityX[s];
        double deltaVelocityY = store.newVelocityY[s] - store.velocityY[s];
        double deltaVelocityZ = store.newVelocityZ[s] - store.velocityZ[s];
        const double deltaSpeed =
            std::sqrt(deltaVelocityX * deltaVelocityX + deltaVelocityY * deltaVelocityY + deltaVelocityZ * deltaVelocityZ);

        if (deltaSpeed > maxDelta) {
            const double scale = maxDelta / deltaSpeed;
            deltaVelocityX *= scale;
            deltaVelocityY *= scale;
            deltaVelocityZ *= scale;
        }

        const double velocityX = store.velocityX[s] + deltaVelocityX;
        const double velocityY = store.velocityY[s] + deltaVelocityY;
        const double velocityZ = store.velocityZ[s] + deltaVelocityZ;
        const double speed = std::sqrt(velocityX * velocityX + velocityY * velocityY + velocityZ * velocityZ);

        // integrate position
        if (speed > 0.0001) {
            store.velocityX[s] = velocityX;
            store.velocityY[s] = velocityY;
            store.velocityZ[s] = velocityZ;
            store.positionX[s] += velocityX * deltaTime;
            store.positionY[s] += velocityY * deltaTime;
            store.positionZ[s] += velocityZ * deltaTime;
        } else {
            store.velocityX[s] = 0;
            store.velocityY[s] = 0;
            store.velocityZ[s] = 0;
        }
    }
}

void Crowd::handleCollisions(double deltaTime, int iterations) {
    crowd::AgentStore& store = store_;

    fillDouble(store.displacementX, 0, store.count, 0);
    fillDouble(store.displacementY, 0, store.count, 0);
    fillDouble(store.displacementZ, 0, store.count, 0);

    // Solve pairs in place (Gauss-Seidel). Averaging every pair correction
    // leaves visible penetration in dense groups because each correction is
    // divided by the number of neighbours.
    for (int iter = 0; iter < iterations; iter++) {
        double maxPenetration = 0;
        const bool reverse = (iter & 1) != 0;

        for (int32_t pairOffset = 0; pairOffset < store.collisionPairCount; pairOffset++) {
            const int32_t pairIndex = reverse ? store.collisionPairCount - 1 - pairOffset : pairOffset;
            const size_t a = size_t(store.collisionPairA[size_t(pairIndex)]);
            const size_t b = size_t(store.collisionPairB[size_t(pairIndex)]);
            double diffX = store.positionX[a] - store.positionX[b];
            double diffZ = store.positionZ[a] - store.positionZ[b];
            const double distSqr = diffX * diffX + diffZ * diffZ;
            const double combinedRadius = store.radius[a] + store.radius[b];

            if (distSqr >= combinedRadius * combinedRadius) continue;

            const double dist = std::sqrt(distSqr);
            const double penetration = combinedRadius - dist;
            maxPenetration = js::max(maxPenetration, penetration);

            if (dist < 0.0001) {
                // A velocity-derived direction is zero when two stationary
                // agents spawn at exactly the same point. Use a stable pair
                // direction so coincident agents can always be separated.
                const double phase =
                    std::fmod(double(store.ids[a]) * 0.7548776662466927 + double(store.ids[b]) * 0.5698402909980532, 1.0);
                const double angle = phase * PI * 2;
                diffX = js::cos(angle);
                diffZ = js::sin(angle);
            } else {
                const double inverseDistance = 1 / dist;
                diffX *= inverseDistance;
                diffZ *= inverseDistance;
            }

            const double correction = penetration * 0.5;
            const double correctionX = diffX * correction;
            const double correctionZ = diffZ * correction;
            store.positionX[a] += correctionX;
            store.positionZ[a] += correctionZ;
            store.positionX[b] -= correctionX;
            store.positionZ[b] -= correctionZ;
            store.displacementX[a] += correctionX;
            store.displacementZ[a] += correctionZ;
            store.displacementX[b] -= correctionX;
            store.displacementZ[b] -= correctionZ;
        }

        if (maxPenetration <= COLLISION_EPSILON) break;
    }

    // Collision projection changes the displacement that was actually
    // realised this frame. Feed that correction back into both the current
    // and cached planned velocities; otherwise the next frame starts with the
    // stale, penetrating velocity and immediately pushes the pair together
    // again. Clamp deep-spawn corrections so they cannot create an impulse
    // faster than the configured maximum speed.
    if (deltaTime > 0 && js::isFinite(deltaTime)) {
        const double inverseDeltaTime = 1 / deltaTime;
        for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
            const size_t s = size_t(store.walkingSlots[size_t(activeIndex)]);
            const double displacementX = store.displacementX[s];
            const double displacementZ = store.displacementZ[s];
            if (displacementX == 0 && displacementZ == 0) continue;

            double velocityX = store.velocityX[s] + displacementX * inverseDeltaTime;
            double velocityZ = store.velocityZ[s] + displacementZ * inverseDeltaTime;
            const double speed = length2D(velocityX, velocityZ);
            const double maxSpeed = store.maxSpeed[s];
            if (speed > maxSpeed && speed > 0) {
                const double scale = maxSpeed / speed;
                velocityX *= scale;
                velocityZ *= scale;
            }

            store.velocityX[s] = velocityX;
            store.velocityZ[s] = velocityZ;
            store.newVelocityX[s] = velocityX;
            store.newVelocityZ[s] = velocityZ;
        }
    }
}

void Crowd::updateCorridors(const NavMesh& navMesh) {
    crowd::AgentStore& store = store_;

    // update corridors for each agent
    for (int32_t activeIndex = 0; activeIndex < store.walkingCount; activeIndex++) {
        const int32_t slot = store.walkingSlots[size_t(activeIndex)];
        const size_t s = size_t(slot);
        crowd::AgentData& agent = agents_[s];
        if (store.state[s] != AgentState::WALKING) continue;

        // if not using path, truncate the corridor to one poly
        const bool doesNotUsePath =
            store.targetState[s] == AgentTargetState::NONE || store.targetState[s] == AgentTargetState::VELOCITY;

        path_corridor::PathCorridor& corridor = corridors_[s];
        const double moveX = store.positionX[s] - corridor.position[0];
        const double moveY = store.positionY[s] - corridor.position[1];
        const double moveZ = store.positionZ[s] - corridor.position[2];
        const bool moved = moveX * moveX + moveY * moveY + moveZ * moveZ > CORRIDOR_MOVE_EPSILON_SQR;

        // (the store already holds the published motion)

        if (doesNotUsePath) {
            const bool targetDiffersFromPosition = corridor.target[0] != corridor.position[0] ||
                                                   corridor.target[1] != corridor.position[1] ||
                                                   corridor.target[2] != corridor.position[2];
            if (moved || corridor.path.size() != 1 || targetDiffersFromPosition) {
                const NodeRef firstRef = corridor.path.empty() ? INVALID_NODE_REF : corridor.path[0];
                path_corridor::reset(corridor, firstRef, storePosition(slot));
            }
            continue;
        }

        if (moved) {
            const NodeRef firstRef = corridor.firstRef;
            path_corridor::movePosition(corridor, storePosition(slot), navMesh, agent.queryFilter, corridorScratch_);

            // a flow-field agent on a new polygon takes the field's route from there,
            // which also puts an agent pushed off its route back on the cheapest one
            const int32_t fieldIndex = store.flowField[s];
            if (fieldIndex >= 0 && corridor.firstRef != firstRef && store.targetState[s] == AgentTargetState::VALID &&
                followFlowField(flowFields_[size_t(fieldIndex)].field, navMesh, corridor.firstRef, mergedPath_)) {
                path_corridor::setPath(corridor, corridor.target, mergedPath_);
            }
        }

        // get valid constrained position back
        store.positionX[s] = corridor.position[0];
        store.positionY[s] = corridor.position[1];
        store.positionZ[s] = corridor.position[2];
    }
}

void Crowd::offMeshConnectionUpdate() {
    // Off-mesh connections are not supported: no agent ever has an off-mesh animation.
}

void Crowd::update(const NavMesh& navMesh, double deltaTime) {
    const int32_t maxNeighbors = avoidanceNeighborLimit(maxObstacleAvoidanceNeighbors);
    const double maxAvoidanceSamples = normalizeMaxAvoidanceSamples(maxAvoidanceSamplesPerUpdate);
    const int collisionIterations = collisionIterationLimit(maxCollisionIterations);
    const bool profiling = profile.enabled;
    if (profiling) profile.frameCount++;
    double stageStart = 0;

    // sync stage: decide whether the active slots need a rebuild, and which
    // agents plan this update (the others keep their last plan)
    if (profiling) stageStart = now();
    syncActiveSlots();
    selectPlanningAgents();
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::SYNC, stageStart);

    // walk area agents to their area and on arrival to a slot, then check whether agent paths are still valid
    if (profiling) stageStart = now();
    updateAreaAgents(navMesh);
    checkPathValidity(navMesh, deltaTime);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::PATH_VALIDITY, stageStart);

    // optimize path topology for agents periodically
    if (profiling) stageStart = now();
    updateTopologyOptimization(navMesh, deltaTime);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::TOPOLOGY, stageStart);

    // handle move requests since last update
    if (profiling) stageStart = now();
    updateMoveRequests(navMesh, deltaTime);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::PATHFINDING, stageStart);

    // the control fields are already in the store; states changed above marked
    // the store dirty.
    if (store_.activeSlotsDirty) crowd::rebuildActiveSlots(store_);

    if (profiling) {
        profile.lastGridRebuilds = 0;
        profile.lastGridCandidateChecks = 0;
        profile.lastGridAcceptedNeighbors = 0;
    }

    // update neighbour agents for each agent
    if (profiling) stageStart = now();
    updateNeighbours(maxNeighbors, deltaTime, profiling ? &profile : nullptr);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::NEIGHBOURS, stageStart);

    // update local boundary for each agent
    if (profiling) stageStart = now();
    updateLocalBoundaries(navMesh);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::LOCAL_BOUNDARY, stageStart);

    // update desired velocity based on steering to corners or velocity target
    if (profiling) stageStart = now();
    updateCorners(navMesh, deltaTime);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::CORNERS, stageStart);

    // trigger off mesh connections depending on next corners
    if (profiling) stageStart = now();
    updateOffMeshConnectionTriggers();
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::OFFMESH_TRIGGERS, stageStart);

    // calculate steering
    if (profiling) stageStart = now();
    updateAbreastFronts();
    updateSteering();
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::STEERING, stageStart);

    // obstacle avoidance with other agents and local boundary
    if (profiling) stageStart = now();
    if (profiling) {
        profile.lastAvoidanceSamples = 0;
        profile.lastAvoidanceCircles = 0;
        profile.lastAvoidanceSegments = 0;
    }
    updateVelocityPlanning(maxNeighbors, maxAvoidanceSamples, profiling ? &profile : nullptr);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::VELOCITY_PLANNING, stageStart);

    // integrate
    if (profiling) stageStart = now();
    integrate(deltaTime);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::INTEGRATE, stageStart);

    // handle agent x agent collisions
    if (profiling) stageStart = now();
    handleCollisions(deltaTime, collisionIterations);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::COLLISIONS, stageStart);

    // update corridors
    if (profiling) stageStart = now();
    updateCorridors(navMesh);
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::CORRIDOR, stageStart);

    // off mesh connection agent animations
    if (profiling) stageStart = now();
    offMeshConnectionUpdate();
    if (profiling) recordProfileStage(profile, CrowdUpdateStage::OFFMESH_UPDATE, stageStart);
}

} // namespace navcat
