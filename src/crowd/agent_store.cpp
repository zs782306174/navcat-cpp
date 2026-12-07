
#include "navcat/crowd.h"

namespace navcat::crowd {

namespace {

constexpr int32_t WALKING_STATE = AgentState::WALKING;
constexpr uint32_t OBSTACLE_AVOIDANCE_FLAG = CrowdUpdateFlags::OBSTACLE_AVOIDANCE;

/** resizes every per-agent array, zero filling the new entries */
void resizeAgentArrays(AgentStore& store, int32_t capacity) {
    const size_t n = size_t(capacity);
    store.ids.resize(n, 0);
    store.positionX.resize(n, 0.0);
    store.positionY.resize(n, 0.0);
    store.positionZ.resize(n, 0.0);
    store.desiredVelocityX.resize(n, 0.0);
    store.desiredVelocityY.resize(n, 0.0);
    store.desiredVelocityZ.resize(n, 0.0);
    store.newVelocityX.resize(n, 0.0);
    store.newVelocityY.resize(n, 0.0);
    store.newVelocityZ.resize(n, 0.0);
    store.velocityX.resize(n, 0.0);
    store.velocityY.resize(n, 0.0);
    store.velocityZ.resize(n, 0.0);
    store.displacementX.resize(n, 0.0);
    store.displacementY.resize(n, 0.0);
    store.displacementZ.resize(n, 0.0);
    store.targetPositionX.resize(n, 0.0);
    store.targetPositionY.resize(n, 0.0);
    store.targetPositionZ.resize(n, 0.0);
    store.radius.resize(n, 0.0);
    store.maxAcceleration.resize(n, 0.0);
    store.maxSpeed.resize(n, 0.0);
    store.collisionQueryRange.resize(n, 0.0);
    store.separationWeight.resize(n, 0.0);
    store.updateFlags.resize(n, 0);
    store.state.resize(n, 0);
    store.desiredSpeed.resize(n, 0.0);
    store.targetState.resize(n, 0);
    store.cornerPositionX.resize(n, 0.0);
    store.cornerPositionZ.resize(n, 0.0);
    store.cornerCorridorRevision.resize(n, 0);
    store.pathValidationCorridorRevision.resize(n, 0);
    store.pathValidationNavMeshRevision.resize(n, 0);
    store.pathValidationValid.resize(n, 0);
    store.pathValidationFilters.resize(n, -1);
    store.visibilityOptimizationTime.resize(n, 0.0);
    store.targetRef.resize(n, NULL_NODE_REF);
    store.targetReached.resize(n, 0);
    store.targetPathIsPartial.resize(n, 0);
    store.targetPathfindingTime.resize(n, 0.0);
    store.topologyOptTime.resize(n, 0.0);
    store.avoidanceUpdateInterval.resize(n, 1.0);
    store.avoidanceUpdateTick.resize(n, 0.0);
    store.finalGoal.resize(n, 0);
    store.flowField.resize(n, -1);
    store.area.resize(n, -1);
    store.planning.resize(n, 1);
    store.walkingSlots.resize(n, 0);
    store.avoidanceSlots.resize(n, 0);
    store.collisionSlots.resize(n, 0);
    store.neighborStarts.resize(n, 0);
    store.neighborCounts.resize(n, 0);
    store.separationX.resize(n, 0.0);
    store.separationZ.resize(n, 0.0);
    store.separationCount.resize(n, 0.0);
    store.pathfindingSlots.resize(n, 0);
    store.gridSlots.resize(n, 0);
    store.gridPositionX.resize(n, 0.0);
    store.gridPositionY.resize(n, 0.0);
    store.gridPositionZ.resize(n, 0.0);
    store.gridRadius.resize(n, 0.0);
    store.gridCellBySlot.resize(n, 0);
    store.capacity = capacity;
}

/** capacity doubling: `let capacity = current; while (capacity < required) capacity *= 2;` */
size_t grownCapacity(size_t current, int64_t required) {
    size_t capacity = current > 0 ? current : 1;
    while (int64_t(capacity) < required) capacity *= 2;
    return capacity;
}

void fill(std::vector<int32_t>& values, int32_t start, int32_t end, int32_t value) {
    for (int32_t i = start; i < end; i++) values[size_t(i)] = value;
}

} // namespace

void createAgentSoA(AgentStore& store, int32_t capacity) {
    store = AgentStore{};
    resizeAgentArrays(store, capacity);
    store.neighborSlots.assign(size_t(INITIAL_NEIGHBOR_CAPACITY), 0);
    store.neighborDistances.assign(size_t(INITIAL_NEIGHBOR_CAPACITY), 0.0);
    store.collisionPairA.assign(size_t(INITIAL_NEIGHBOR_CAPACITY), 0);
    store.collisionPairB.assign(size_t(INITIAL_NEIGHBOR_CAPACITY), 0);
    store.activeSlotsDirty = true;
}

void ensureAgentCapacity(AgentStore& store, int32_t required) {
    if (required <= store.capacity) return;

    int32_t capacity = store.capacity > 0 ? store.capacity : 1;
    while (capacity < required) capacity *= 2;

    resizeAgentArrays(store, capacity);
}

void ensureNeighborCapacity(AgentStore& store, int64_t required) {
    if (required <= int64_t(store.neighborSlots.size())) return;

    const size_t capacity = grownCapacity(store.neighborSlots.size(), required);
    store.neighborSlots.resize(capacity, 0);
    store.neighborDistances.resize(capacity, 0.0);
}

void ensureCollisionPairCapacity(AgentStore& store, int64_t required) {
    if (required <= int64_t(store.collisionPairA.size())) return;

    const size_t capacity = grownCapacity(store.collisionPairA.size(), required);
    store.collisionPairA.resize(capacity, 0);
    store.collisionPairB.resize(capacity, 0);
}

void ensureGridCapacity(AgentStore& store, int64_t cellCount) {
    if (int64_t(store.gridCounts.size()) >= cellCount && int64_t(store.gridOffsets.size()) >= cellCount + 1) return;

    size_t capacity = store.gridCounts.size() > 16 ? store.gridCounts.size() : 16;
    while (int64_t(capacity) < cellCount) capacity *= 2;
    // fresh (zeroed) arrays, without copying the old contents
    store.gridCounts.assign(capacity, 0);
    store.gridOffsets.assign(capacity + 1, 0);
    store.gridCursors.assign(capacity, 0);
}

void rebuildActiveSlots(AgentStore& store) {
    int32_t walkingCount = 0;
    int32_t avoidanceCount = 0;
    int32_t collisionCount = 0;

    for (int32_t slot = 0; slot < store.count; slot++) {
        const size_t s = size_t(slot);
        if (store.state[s] != WALKING_STATE) continue;
        store.walkingSlots[size_t(walkingCount++)] = slot;
        store.collisionSlots[size_t(collisionCount++)] = slot;
        if ((store.updateFlags[s] & OBSTACLE_AVOIDANCE_FLAG) != 0) store.avoidanceSlots[size_t(avoidanceCount++)] = slot;
    }

    store.walkingCount = walkingCount;
    store.avoidanceCount = avoidanceCount;
    store.collisionCount = collisionCount;
    store.activeSlotsDirty = false;
    store.gridBuilt = false;
}

int32_t registerAgent(AgentStore& store, int32_t id, const Vec3& position, const AgentParams& params) {
    ensureAgentCapacity(store, store.count + 1);
    const int32_t slot = store.count++;
    const size_t s = size_t(slot);
    store.ids[s] = id;
    if (size_t(id) >= store.slotById.size()) store.slotById.resize(size_t(id) + 1, -1);
    store.slotById[size_t(id)] = slot;

    // copyAgentToStore with the initial Agent values
    store.positionX[s] = position[0];
    store.positionY[s] = position[1];
    store.positionZ[s] = position[2];
    store.desiredVelocityX[s] = 0;
    store.desiredVelocityY[s] = 0;
    store.desiredVelocityZ[s] = 0;
    store.newVelocityX[s] = 0;
    store.newVelocityY[s] = 0;
    store.newVelocityZ[s] = 0;
    store.velocityX[s] = 0;
    store.velocityY[s] = 0;
    store.velocityZ[s] = 0;
    store.displacementX[s] = 0;
    store.displacementY[s] = 0;
    store.displacementZ[s] = 0;
    store.targetPositionX[s] = 0;
    store.targetPositionY[s] = 0;
    store.targetPositionZ[s] = 0;
    store.radius[s] = params.radius;
    store.maxAcceleration[s] = params.maxAcceleration;
    store.maxSpeed[s] = params.maxSpeed;
    store.collisionQueryRange[s] = params.collisionQueryRange;
    store.separationWeight[s] = params.separationWeight;
    store.updateFlags[s] = params.updateFlags;
    store.state[s] = AgentState::WALKING;
    store.desiredSpeed[s] = 0;
    store.targetState[s] = AgentTargetState::NONE;

    store.cornerPositionX[s] = INF;
    store.cornerPositionZ[s] = INF;
    store.cornerCorridorRevision[s] = -1;
    store.pathValidationCorridorRevision[s] = -1;
    store.pathValidationNavMeshRevision[s] = -1;
    store.pathValidationValid[s] = 0;
    store.pathValidationFilters[s] = -1;
    store.visibilityOptimizationTime[s] = double(id % 6) / 60;
    store.targetRef[s] = NULL_NODE_REF;
    store.targetReached[s] = 0;
    store.targetPathIsPartial[s] = 0;
    store.targetPathfindingTime[s] = 0;
    store.topologyOptTime[s] = 0;
    store.avoidanceUpdateInterval[s] = 1;
    // agents start at different points of the solve interval, so with an interval
    // of N each frame solves 1/N of the agents instead of all of them every Nth frame
    store.avoidanceUpdateTick[s] = id;
    store.finalGoal[s] = 0;
    store.flowField[s] = -1;
    store.area[s] = -1;
    store.planning[s] = 1;
    // the slot may have been freed by an unregister, which keeps its neighbour count
    store.neighborCounts[s] = 0;
    store.activeSlotsDirty = true;
    store.gridBuilt = false;
    store.neighborRevision++;
    return slot;
}

void copySlot(AgentStore& store, int32_t to, int32_t from) {
    const size_t t = size_t(to);
    const size_t f = size_t(from);
    store.ids[t] = store.ids[f];
    store.positionX[t] = store.positionX[f];
    store.positionY[t] = store.positionY[f];
    store.positionZ[t] = store.positionZ[f];
    store.desiredVelocityX[t] = store.desiredVelocityX[f];
    store.desiredVelocityY[t] = store.desiredVelocityY[f];
    store.desiredVelocityZ[t] = store.desiredVelocityZ[f];
    store.newVelocityX[t] = store.newVelocityX[f];
    store.newVelocityY[t] = store.newVelocityY[f];
    store.newVelocityZ[t] = store.newVelocityZ[f];
    store.velocityX[t] = store.velocityX[f];
    store.velocityY[t] = store.velocityY[f];
    store.velocityZ[t] = store.velocityZ[f];
    store.displacementX[t] = store.displacementX[f];
    store.displacementY[t] = store.displacementY[f];
    store.displacementZ[t] = store.displacementZ[f];
    store.targetPositionX[t] = store.targetPositionX[f];
    store.targetPositionY[t] = store.targetPositionY[f];
    store.targetPositionZ[t] = store.targetPositionZ[f];
    store.radius[t] = store.radius[f];
    store.maxAcceleration[t] = store.maxAcceleration[f];
    store.maxSpeed[t] = store.maxSpeed[f];
    store.collisionQueryRange[t] = store.collisionQueryRange[f];
    store.separationWeight[t] = store.separationWeight[f];
    store.updateFlags[t] = store.updateFlags[f];
    store.state[t] = store.state[f];
    store.desiredSpeed[t] = store.desiredSpeed[f];
    store.targetState[t] = store.targetState[f];
    store.cornerPositionX[t] = store.cornerPositionX[f];
    store.cornerPositionZ[t] = store.cornerPositionZ[f];
    store.cornerCorridorRevision[t] = store.cornerCorridorRevision[f];
    store.pathValidationCorridorRevision[t] = store.pathValidationCorridorRevision[f];
    store.pathValidationNavMeshRevision[t] = store.pathValidationNavMeshRevision[f];
    store.pathValidationValid[t] = store.pathValidationValid[f];
    store.pathValidationFilters[t] = store.pathValidationFilters[f];
    store.visibilityOptimizationTime[t] = store.visibilityOptimizationTime[f];
    store.targetRef[t] = store.targetRef[f];
    store.targetReached[t] = store.targetReached[f];
    store.targetPathIsPartial[t] = store.targetPathIsPartial[f];
    store.targetPathfindingTime[t] = store.targetPathfindingTime[f];
    store.topologyOptTime[t] = store.topologyOptTime[f];
    store.avoidanceUpdateInterval[t] = store.avoidanceUpdateInterval[f];
    store.avoidanceUpdateTick[t] = store.avoidanceUpdateTick[f];
    store.finalGoal[t] = store.finalGoal[f];
    store.flowField[t] = store.flowField[f];
    store.area[t] = store.area[f];
}

bool unregisterAgent(AgentStore& store, std::vector<AgentData>& agents, int32_t id) {
    if (id < 0 || size_t(id) >= store.slotById.size()) return false;
    const int32_t slot = store.slotById[size_t(id)];
    if (slot < 0) return false;

    const int32_t lastSlot = store.count - 1;
    store.slotById[size_t(id)] = -1;

    if (slot != lastSlot) {
        copySlot(store, slot, lastSlot);
        const int32_t movedId = store.ids[size_t(lastSlot)];
        store.ids[size_t(slot)] = movedId;
        agents[size_t(slot)] = std::move(agents[size_t(lastSlot)]);
        store.slotById[size_t(movedId)] = slot;
    }

    store.count = lastSlot;
    agents.resize(size_t(lastSlot));
    // (only slots [0, lastSlot) are cleared; the freed slot keeps its stale CSR range)
    fill(store.neighborCounts, 0, lastSlot, 0);
    store.neighborCount = 0;
    store.collisionPairCount = 0;
    store.activeSlotsDirty = true;
    store.gridBuilt = false;
    store.neighborRevision++;
    return true;
}

} // namespace navcat::crowd
