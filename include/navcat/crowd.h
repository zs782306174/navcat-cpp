#pragma once

#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "navcat/nav_mesh.h"
#include "navcat/query.h"

namespace navcat {

/* ------------------------------------------------------ obstacle avoidance */

namespace obstacle_avoidance {

/** Max number of adaptive divs */
constexpr int DT_MAX_PATTERN_DIVS = 32;
/** Max number of adaptive rings */
constexpr int DT_MAX_PATTERN_RINGS = 4;
/** (x, z) pairs for DT_MAX_PATTERN_DIVS * DT_MAX_PATTERN_RINGS + 1 samples */
constexpr int PATTERN_SIZE = (DT_MAX_PATTERN_DIVS * DT_MAX_PATTERN_RINGS + 1) * 2;

/** All fields are doubles, including the integer-looking ones. */
struct ObstacleAvoidanceParams {
    double velBias;
    double weightDesVel;
    double weightCurVel;
    double weightSide;
    double weightToi;
    double horizTime;
    /** for grid sampling */
    double gridSize;
    /** for adaptive sampling */
    double adaptiveDivs;
    /** for adaptive sampling */
    double adaptiveRings;
    /** for adaptive sampling */
    double adaptiveDepth;
};

/** Obstacle avoidance query state, stored as structure of arrays. */
struct ObstacleAvoidanceQuery {
    int32_t maxCircles = 0;
    int32_t maxSegments = 0;
    int32_t circleCount = 0;
    int32_t segmentCount = 0;

    /* circle obstacles, sized to the circle capacity (>= maxCircles) */
    std::vector<double> circlePositionX;
    std::vector<double> circlePositionY;
    std::vector<double> circlePositionZ;
    std::vector<double> circleVelocityX;
    std::vector<double> circleVelocityZ;
    std::vector<double> circleDesiredVelocityX;
    std::vector<double> circleDesiredVelocityZ;
    std::vector<double> circleRadius;
    /** direction to obstacle center (used for side selection during sampling) */
    std::vector<double> circleDirectionX;
    std::vector<double> circleDirectionZ;
    /** normal pointing away from velocity (used for side selection during sampling) */
    std::vector<double> circleNormalX;
    std::vector<double> circleNormalZ;
    /** per solve: circle position - agent position, and |offset|^2 - (agent radius + circle radius)^2 */
    std::vector<double> circleOffsetX;
    std::vector<double> circleOffsetZ;
    std::vector<double> circleDistanceTerm;
    /**
     * per solve: the relative velocity of a sample is sample * scale - own - circle
     * velocity. Reciprocal (scale 2, own = the agent's velocity) for most circles;
     * a plain velocity obstacle (scale 1, own 0) for a circle ahead that walks the
     * same way, since that agent does not make room for the agents behind it.
     */
    std::vector<double> circleVelocityScale;
    std::vector<double> circleOwnVelocityX;
    std::vector<double> circleOwnVelocityZ;

    /* segment obstacles, sized to maxSegments */
    std::vector<double> segmentStartX;
    std::vector<double> segmentStartZ;
    std::vector<double> segmentEndX;
    std::vector<double> segmentEndZ;
    /** 1 if the agent is very close to the segment */
    std::vector<uint8_t> segmentTouch;
    /** per solve: end - start, agent position - start, and their cross product */
    std::vector<double> segmentDirectionX;
    std::vector<double> segmentDirectionZ;
    std::vector<double> segmentOffsetX;
    std::vector<double> segmentOffsetZ;
    std::vector<double> segmentRayNumerator;

    /* internal state for sampling */
    ObstacleAvoidanceParams params{0.4, 2.0, 0.75, 0.75, 2.5, 2.5, 33, 7, 2, 5};
    double invHorizTime = 0;
    double vmax = 0;
    double invVmax = 0;

    /** adaptive sampling pattern, stored as float */
    std::array<float, PATTERN_SIZE> pattern{};
    int32_t patternCount = 0;
    double patternDirectionX = std::numeric_limits<double>::quiet_NaN();
    double patternDirectionZ = std::numeric_limits<double>::quiet_NaN();
    double patternDivs = 0;
    double patternRings = 0;
    double patternDepth = 0;
    /** cos / sin of the pattern's division angle and half of it, for patternTrigDivs divisions */
    double patternTrigDivs = std::numeric_limits<double>::quiet_NaN();
    double patternCos = 0;
    double patternSin = 0;
    double patternHalfCos = 0;
    double patternHalfSin = 0;
};

ObstacleAvoidanceQuery createObstacleAvoidanceQuery(int maxCircles, int maxSegments);

/** Changes the circle limit while retaining and reusing existing query storage. */
void setObstacleAvoidanceCircleCapacity(ObstacleAvoidanceQuery& query, double maxCircles);

void resetObstacleAvoidanceQuery(ObstacleAvoidanceQuery& query);

/** Adds a circular obstacle directly to the SoA buffers. */
void addCircleObstacleValues(ObstacleAvoidanceQuery& query, double positionX, double positionY, double positionZ, double radius,
                             double velocityX, double velocityZ, double desiredVelocityX, double desiredVelocityZ);

/** Adds a circular obstacle to the query. */
void addCircleObstacle(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, const Vec3& vel, const Vec3& dvel);

/** Adds a segment obstacle directly to the SoA buffers. */
void addSegmentObstacleValues(ObstacleAvoidanceQuery& query, double startX, double startZ, double endX, double endZ);

/** Adds a segment obstacle to the query. */
void addSegmentObstacle(ObstacleAvoidanceQuery& query, const Vec3& p, const Vec3& q);

/** Sample velocity using grid-based approach. Writes the velocity, returns the sample count. */
int sampleVelocityGrid(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, double vmax, const Vec3& vel, const Vec3& dvel,
                       const ObstacleAvoidanceParams& params, Vec3& outVelocity);

/** Sample velocity using adaptive approach. Writes the velocity, returns the sample count. */
int sampleVelocityAdaptive(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, double vmax, const Vec3& vel,
                           const Vec3& dvel, const ObstacleAvoidanceParams& params, Vec3& outVelocity);

} // namespace obstacle_avoidance

using ObstacleAvoidanceParams = obstacle_avoidance::ObstacleAvoidanceParams;

/** Sensible default obstacle avoidance parameters */
inline constexpr ObstacleAvoidanceParams DEFAULT_OBSTACLE_AVOIDANCE_PARAMS{
    0.4,  // velBias
    2.0,  // weightDesVel
    0.75, // weightCurVel
    0.75, // weightSide
    2.5,  // weightToi
    2.5,  // horizTime
    33,   // gridSize
    7,    // adaptiveDivs
    2,    // adaptiveRings
    5,    // adaptiveDepth
};

/* ---------------------------------------------------------- local boundary */

namespace local_boundary {

constexpr int MAX_LOCAL_SEGS = 8;
constexpr int MAX_LOCAL_POLYS = 16;

struct LocalBoundarySegment {
    /** segment start/end [x1, y1, z1, x2, y2, z2] */
    std::array<double, 6> s{0, 0, 0, 0, 0, 0};
    /** distance for pruning */
    double d = 0;
};

/** Local boundary data for avoiding collisions with nearby walls. */
struct LocalBoundary {
    Vec3 center{MAX_VALUE, MAX_VALUE, MAX_VALUE};
    /** segments[0, segmentCount), sorted by distance */
    std::array<LocalBoundarySegment, MAX_LOCAL_SEGS> segments{};
    int32_t segmentCount = 0;
    std::vector<NodeRef> polys;
    /** NavMesh revision used to build this boundary, -1 when reset */
    int64_t navMeshRevision = -1;
    /** QueryFilter::id used to build this boundary, -1 when reset */
    int64_t queryFilterId = -1;
};

/** Caller owned query buffers for updating a boundary. */
struct Scratch {
    FindLocalNeighbourhoodResult neighbourhood;
    PolyWallSegmentsResult wallSegments;
};

LocalBoundary create();

/** Resets the boundary data. */
void resetLocalBoundary(LocalBoundary& boundary);

/** Updates the local boundary data around the given position. */
void updateLocalBoundary(LocalBoundary& boundary, NodeRef nodeRef, const Vec3& position, double collisionQueryRange,
                         const NavMesh& navMesh, const QueryFilter& filter, Scratch& scratch);

/** Checks if the boundary data is still valid. */
bool isLocalBoundaryValid(const LocalBoundary& boundary, const NavMesh& navMesh, const QueryFilter& filter);

} // namespace local_boundary

/* ----------------------------------------------------------- path corridor */

namespace path_corridor {

struct PathCorridor {
    Vec3 position{0, 0, 0};
    Vec3 target{0, 0, 0};
    std::vector<NodeRef> path;
    /**
     * path[0], INVALID_NODE_REF for an empty path. Kept by the path_corridor
     * functions so the per-frame movePosition does not read the path array.
     */
    NodeRef firstRef = INVALID_NODE_REF;
    /** bumped whenever `path` (or the corridor as a whole) is replaced */
    int64_t revision = 0;
};

/**
 * Caller owned buffers for the per-call results and allocations
 * (optimizePathTopology's query, raycast results, merged
 * paths). Contents are not part of any corridor's state.
 */
struct Scratch {
    MoveAlongSurfaceResult moveAlongSurface;
    FindStraightPathResult straightPath;
    std::vector<NodeRef> mergedPath;
    SlicedNodePathQuery query;
    SlicedFindNodePathResult pathResult;
    RaycastResult raycast;
    FindNearestPolyResult nearestPoly;
};

PathCorridor create();

void reset(PathCorridor& corridor, NodeRef ref, const Vec3& position);

/** The path is copied into the corridor. */
void setPath(PathCorridor& corridor, const Vec3& target, const NodeRef* path, int pathCount);
void setPath(PathCorridor& corridor, const Vec3& target, const std::vector<NodeRef>& path);

/**
 * Writes the merged path to `out` and returns true; returns false (leaving
 * `out` untouched) when `currentPath` stays as it is.
 */
bool mergeStartMoved(std::vector<NodeRef>& out, const std::vector<NodeRef>& currentPath, const std::vector<NodeRef>& visited);

/** Same return convention as mergeStartMoved. */
bool mergeStartShortcut(std::vector<NodeRef>& out, const std::vector<NodeRef>& currentPath, const std::vector<NodeRef>& visited);

bool movePosition(PathCorridor& corridor, const Vec3& newPos, const NavMesh& navMesh, const QueryFilter& filter,
                  Scratch& scratch);

/**
 * findCorners with `outCorners` (the crowd form). Returns false when no corners
 * are found; `outCorners` is cleared when the straight path fails, and left as is
 * when the corridor path is empty.
 *
 * With cornerOffset > 0, every corner between two path points is pushed to the
 * outer side of its turn so that both legs pass cornerOffset away from the
 * original corner (turns sharper than 90 degrees count as 90). The push is
 * limited to half the free space on that side (raycast with `filter`), so a
 * passage narrower than 2 * cornerOffset puts the corner on its centreline.
 */
bool findCorners(const PathCorridor& corridor, const NavMesh& navMesh, int maxCorners, std::vector<StraightPathPoint>& outCorners,
                 Scratch& scratch, double cornerOffset = 0, const QueryFilter& filter = defaultQueryFilter());

bool corridorIsValid(const PathCorridor& corridor, int maxLookAhead, const NavMesh& navMesh, const QueryFilter& filter);

/** Keeps the Detour quirk of writing INVALID_NODE_REF into path[1]. */
bool fixPathStart(PathCorridor& corridor, NodeRef safeRef, const Vec3& safePos);

/** Attempts to optimize the path using a local area search (partial replanning). */
bool optimizePathTopology(PathCorridor& corridor, const NavMesh& navMesh, const QueryFilter& filter, Scratch& scratch);

/** Attempts to optimize the path if the specified point is visible from the current position. */
bool optimizePathVisibility(PathCorridor& corridor, const Vec3& next, double pathOptimizationRange, const NavMesh& navMesh,
                            const QueryFilter& filter, Scratch& scratch);

} // namespace path_corridor

/* ------------------------------------------------------------------ crowd */

namespace AgentState {
constexpr int32_t INVALID = 0;
constexpr int32_t WALKING = 1;
/** never entered (off-mesh connections are not supported) */
constexpr int32_t OFFMESH = 2;
} // namespace AgentState

namespace AgentTargetState {
constexpr int32_t NONE = 0;
constexpr int32_t FAILED = 1;
constexpr int32_t VALID = 2;
constexpr int32_t REQUESTING = 3;
constexpr int32_t WAITING_FOR_QUEUE = 4;
constexpr int32_t WAITING_FOR_PATH = 5;
constexpr int32_t VELOCITY = 6;
} // namespace AgentTargetState

namespace CrowdUpdateFlags {
constexpr uint32_t ANTICIPATE_TURNS = 1;
constexpr uint32_t OBSTACLE_AVOIDANCE = 2;
constexpr uint32_t SEPARATION = 4;
constexpr uint32_t OPTIMIZE_VIS = 8;
constexpr uint32_t OPTIMIZE_TOPO = 16;
} // namespace CrowdUpdateFlags

/** Numeric stages recorded by the optional crowd profiler. */
namespace CrowdUpdateStage {
constexpr int32_t PATH_VALIDITY = 0;
constexpr int32_t TOPOLOGY = 1;
constexpr int32_t PATHFINDING = 2;
constexpr int32_t SYNC = 3;
constexpr int32_t NEIGHBOURS = 4;
constexpr int32_t LOCAL_BOUNDARY = 5;
constexpr int32_t CORNERS = 6;
constexpr int32_t OFFMESH_TRIGGERS = 7;
constexpr int32_t STEERING = 8;
constexpr int32_t VELOCITY_PLANNING = 9;
constexpr int32_t INTEGRATE = 10;
constexpr int32_t COLLISIONS = 11;
constexpr int32_t CORRIDOR = 12;
constexpr int32_t OFFMESH_UPDATE = 13;
constexpr int32_t COUNT = 14;
} // namespace CrowdUpdateStage

/**
 * Per-stage timing and counters for Crowd::update. With `enabled = false` (the
 * default) no timer calls are made. Counters are doubles; `calls` wraps at 2^32.
 */
struct CrowdUpdateProfile {
    bool enabled = false;
    double frameCount = 0;
    std::array<double, CrowdUpdateStage::COUNT> totalMs{};
    std::array<double, CrowdUpdateStage::COUNT> lastMs{};
    /** wraps at 2^32 */
    std::array<uint32_t, CrowdUpdateStage::COUNT> calls{};
    double totalAvoidanceSamples = 0;
    double lastAvoidanceSamples = 0;
    double totalAvoidanceCircles = 0;
    double lastAvoidanceCircles = 0;
    double totalAvoidanceSegments = 0;
    double lastAvoidanceSegments = 0;
    double totalGridRebuilds = 0;
    double lastGridRebuilds = 0;
    double totalGridCandidateChecks = 0;
    double lastGridCandidateChecks = 0;
    double totalGridAcceptedNeighbors = 0;
    double lastGridAcceptedNeighbors = 0;
};

/** createUpdateProfile(): an enabled, zeroed profile */
CrowdUpdateProfile createUpdateProfile();

/** resetUpdateProfile: zeroes the counters, keeps `enabled` */
void resetUpdateProfile(CrowdUpdateProfile& profile);

struct AgentParams {
    /** Agent radius (in world units), used for collision detection and avoidance calculations */
    double radius = 0;
    /** Agent height (in world units), used for visualization and spatial queries */
    double height = 0;
    /** Maximum acceleration (in world units per second squared) */
    double maxAcceleration = 0;
    /** Maximum speed (in world units per second) */
    double maxSpeed = 0;
    /** Collision query range (in world units) for neighbouring agents and obstacles */
    double collisionQueryRange = 0;
    /** Path visibility optimization range. < 0 or NaN means unset: radius * 30 */
    double pathOptimizationRange = -1;
    /**
     * Separation weight, only applied with CrowdUpdateFlags::SEPARATION. Separation
     * pushes an agent away from its neighbours, but not back along its walking
     * direction, so the agents ahead do not slow down the back of a group.
     */
    double separationWeight = 0;
    /**
     * Pushes path corners this far (in world units) to the outer side of each
     * turn, e.g. half the width of a group walking together, so the group clears
     * the inner corner. Passages narrower than 2 * cornerOffset are walked on
     * their centreline. 0 (the default), negative or non-finite: shortest path
     * corners. @see path_corridor::findCorners
     */
    double cornerOffset = 0;
    /** @see CrowdUpdateFlags */
    uint32_t updateFlags = 0;
    /** copied by value; `queryFilter.id` identifies the filter */
    QueryFilter queryFilter{};
    ObstacleAvoidanceParams obstacleAvoidance = DEFAULT_OBSTACLE_AVOIDANCE_PARAMS;
    /**
     * Number of frames between obstacle-avoidance solves. Between solves the agent
     * keeps its last avoidance velocity, and its corners, steering, nearest
     * neighbours and local boundary (the inputs of the solve) are not updated.
     * Agents are staggered by id, so each frame about 1/interval of them solve.
     * Normalized: non-finite → 1, else max(1, floor)
     */
    double obstacleAvoidanceUpdateInterval = 1;
};

namespace crowd {

/**
 * Internal stand-in for "no target". Distinct from INVALID_NODE_REF (-1, set by
 * requestMoveVelocity); used by resetMoveTarget and failed target recovery. This
 * value never appears in a path and never reaches a query function.
 */
constexpr NodeRef NULL_NODE_REF = INVALID_NODE_REF - 1;

/** The motion fields of a public agent. */
struct AgentMotion {
    double desiredSpeed = 0;
    Vec3 desiredVelocity{0, 0, 0};
    Vec3 newVelocity{0, 0, 0};
    Vec3 velocity{0, 0, 0};
    Vec3 displacement{0, 0, 0};
};

/**
 * Cold per-agent state (everything that is not in the AgentSoA), slot ordered.
 * Each agent's data is large and scattered over many cache lines, so the
 * update stages that visit every agent read only the AgentStore; AgentData
 * is read for agents that plan, move along their corridor or search a path.
 */
struct AgentData {
    double height = 0;
    double pathOptimizationRange = 0;
    /** normalized AgentParams::cornerOffset, >= 0 */
    double cornerOffset = 0;
    QueryFilter queryFilter{};
    ObstacleAvoidanceParams obstacleAvoidance = DEFAULT_OBSTACLE_AVOIDANCE_PARAMS;

    local_boundary::LocalBoundary boundary;
    SlicedNodePathQuery slicedQuery;
    std::vector<StraightPathPoint> corners;

    bool targetReplan = false;

    /**
     * What the public agent shows for an agent that is not WALKING. Only the
     * dense motion of walking agents is published (updateCorridors), so a
     * non-walking agent's public motion stays as it was when it left the
     * walking set, apart from desiredVelocity being zeroed. Captured when the
     * agent becomes INVALID; WALKING agents read the store directly.
     */
    AgentMotion frozenMotion;

    /** store.updateFlags as of the last frame-start sync (compared against the public agent there) */
    uint32_t syncedUpdateFlags = 0;
};

struct AgentStore {
    int32_t count = 0;
    int32_t capacity = 0;
    std::vector<int32_t> ids;
    /** slot per agent id, -1 once removed. Ids are never reused. */
    std::vector<int32_t> slotById;

    std::vector<double> positionX, positionY, positionZ;
    std::vector<double> desiredVelocityX, desiredVelocityY, desiredVelocityZ;
    std::vector<double> newVelocityX, newVelocityY, newVelocityZ;
    std::vector<double> velocityX, velocityY, velocityZ;
    std::vector<double> displacementX, displacementY, displacementZ;
    std::vector<double> targetPositionX, targetPositionY, targetPositionZ;

    std::vector<double> radius;
    std::vector<double> maxAcceleration;
    std::vector<double> maxSpeed;
    std::vector<double> collisionQueryRange;
    std::vector<double> separationWeight;
    std::vector<uint32_t> updateFlags;
    std::vector<int32_t> state;
    std::vector<double> desiredSpeed;
    std::vector<int32_t> targetState;
    std::vector<double> cornerPositionX;
    std::vector<double> cornerPositionZ;
    std::vector<int64_t> cornerCorridorRevision;
    std::vector<int64_t> pathValidationCorridorRevision;
    std::vector<int64_t> pathValidationNavMeshRevision;
    std::vector<uint8_t> pathValidationValid;
    /** QueryFilter::id the path was last validated with, -1 when never validated */
    std::vector<int64_t> pathValidationFilters;
    std::vector<double> visibilityOptimizationTime;
    /** NULL_NODE_REF when there is no target */
    std::vector<NodeRef> targetRef;
    std::vector<uint8_t> targetReached;
    std::vector<uint8_t> targetPathIsPartial;
    std::vector<double> targetPathfindingTime;
    std::vector<double> topologyOptTime;
    /** normalized AgentParams::obstacleAvoidanceUpdateInterval, >= 1 */
    std::vector<double> avoidanceUpdateInterval;
    /** frame counter for the solve interval, starts at the agent id */
    std::vector<double> avoidanceUpdateTick;
    /** steering: the corridor ends at the final target; refreshed when the agent plans */
    std::vector<uint8_t> finalGoal;
    /**
     * 1 when the agent plans this update: corners, steering, nearest neighbours,
     * local boundary and avoidance. See AgentParams::obstacleAvoidanceUpdateInterval.
     */
    std::vector<uint8_t> planning;

    /** Dense slot lists used by the hot update stages. Kept in slot order. */
    bool activeSlotsDirty = true;
    std::vector<int32_t> walkingSlots;
    int32_t walkingCount = 0;
    std::vector<int32_t> avoidanceSlots;
    int32_t avoidanceCount = 0;
    std::vector<int32_t> collisionSlots;
    int32_t collisionCount = 0;

    /** nearest neighbours per slot (at most neighborStride, sorted by distance) at slot * neighborStride */
    std::vector<int32_t> neighborStarts;
    std::vector<int32_t> neighborCounts;
    std::vector<int32_t> neighborSlots;
    /** squared 3D distances */
    std::vector<double> neighborDistances;
    int32_t neighborCount = 0;
    int32_t neighborStride = 0;
    uint64_t neighborRevision = 0;
    /** separation push summed over the neighbours by updateNeighbours, read by steering */
    std::vector<double> separationX;
    std::vector<double> separationZ;
    std::vector<double> separationCount;
    std::vector<int32_t> collisionPairA;
    std::vector<int32_t> collisionPairB;
    int32_t collisionPairCount = 0;
    std::vector<int32_t> pathfindingSlots;

    std::vector<int32_t> gridCounts;
    std::vector<int32_t> gridOffsets;
    std::vector<int32_t> gridCursors;
    std::vector<int32_t> gridSlots;
    /** positions and radii of gridSlots, refreshed every update */
    std::vector<double> gridPositionX;
    std::vector<double> gridPositionY;
    std::vector<double> gridPositionZ;
    std::vector<double> gridRadius;
    std::vector<int32_t> gridCellBySlot;
    bool gridBuilt = false;
    double gridMinX = 0;
    double gridMinZ = 0;
    double gridCellSize = 0;
    int32_t gridWidth = 0;
    int32_t gridHeight = 0;
};

constexpr int32_t INITIAL_AGENT_CAPACITY = 16;
constexpr int32_t INITIAL_NEIGHBOR_CAPACITY = 64;

/* agent_store.cpp */
void createAgentSoA(AgentStore& store, int32_t capacity = INITIAL_AGENT_CAPACITY);
void ensureAgentCapacity(AgentStore& store, int32_t required);
void ensureNeighborCapacity(AgentStore& store, int64_t required);
void ensureCollisionPairCapacity(AgentStore& store, int64_t required);
void ensureGridCapacity(AgentStore& store, int64_t cellCount);
void rebuildActiveSlots(AgentStore& store);
/** registerAgent + copyAgentToStore: appends a slot holding the initial Agent values */
int32_t registerAgent(AgentStore& store, int32_t id, const Vec3& position, const AgentParams& params);
void copySlot(AgentStore& store, int32_t to, int32_t from);
/** swap-removes the slot in the store and in `agents` */
bool unregisterAgent(AgentStore& store, std::vector<AgentData>& agents, int32_t id);

struct SharedPathKey {
    uint32_t filterId;
    NodeRef targetRef;
    NodeRef startRef;
    bool operator==(const SharedPathKey& o) const {
        return filterId == o.filterId && targetRef == o.targetRef && startRef == o.startRef;
    }
};

struct SharedPathKeyHash {
    size_t operator()(const SharedPathKey& k) const {
        uint64_t h = (uint64_t(k.filterId) * 0x9E3779B97F4A7C15ull) ^ (k.targetRef * 0xC2B2AE3D27D4EB4Full) ^
                     (k.startRef * 0x165667B19E3779F9ull);
        return size_t(h ^ (h >> 29));
    }
};

struct SharedPathEntry {
    Vec3 targetPosition{0, 0, 0};
    std::vector<NodeRef> path;
};

/** Shared path cache, flattened: (filter, targetRef, startRef) -> entry */
struct SharedPathCache {
    /** identity of the nav mesh the cache was built for; the cache is cleared when it differs */
    const NavMesh* navMesh = nullptr;
    int32_t entryCount = 0;
    std::unordered_map<SharedPathKey, SharedPathEntry, SharedPathKeyHash> entries;
};

constexpr int32_t MAX_SHARED_PATHS = 4096;
constexpr double DEFAULT_MAX_OBSTACLE_AVOIDANCE_NEIGHBORS = 6;
constexpr double DEFAULT_MAX_COLLISION_ITERATIONS = 8;

} // namespace crowd

class Crowd {
public:
    /** maxAgentRadius sizes the default agent placement extents */
    explicit Crowd(double maxAgentRadius);

    /* public config */
    double maxAgentRadius;
    Vec3 agentPlacementHalfExtents;
    /**
     * Maximum nearest agents (within collisionQueryRange) kept per agent: they
     * are the obstacle-avoidance circles, push the agent away with SEPARATION
     * and are what agentNeighbors returns. Non-finite → 6, else max(0, floor).
     */
    double maxObstacleAvoidanceNeighbors = crowd::DEFAULT_MAX_OBSTACLE_AVOIDANCE_NEIGHBORS;
    /** Optional per-update sample budget. Non-finite → Infinity (full solve), else max(0, floor). */
    double maxAvoidanceSamplesPerUpdate = INF;
    /**
     * Passes over the overlapping agent pairs per update; stops early once no
     * pair overlaps. Dense crowds can need ~24 passes to separate within one
     * update, fewer passes leave the rest of the overlap to the next updates.
     * Non-finite → 8, else max(0, floor).
     */
    double maxCollisionIterations = crowd::DEFAULT_MAX_COLLISION_ITERATIONS;
    /** Maximum pathfinding iterations distributed across all agents per update. */
    double maxIterationsPerUpdate = 600;
    /** Maximum pathfinding iterations per agent per update. */
    double maxIterationsPerAgent = 200;
    /** Initial quick search iterations when a pathfinding request starts. */
    double quickSearchIterations = 20;

    /** Optional per-stage update profiler, see CrowdUpdateProfile::enabled */
    CrowdUpdateProfile profile;

    /** Adds an agent, snapping it to the nearest poly. Returns the agent id (monotonic from 0). */
    int32_t addAgent(const NavMesh& navMesh, const Vec3& position, const AgentParams& params);
    bool removeAgent(int32_t id);
    bool requestMoveTarget(int32_t id, NodeRef targetRef, const Vec3& targetPos);
    bool requestMoveVelocity(int32_t id, const Vec3& velocity);
    bool resetMoveTarget(int32_t id);

    /** Update the crowd simulation. */
    void update(const NavMesh& navMesh, double deltaTime);

    /** Whether the agent is at or near the end of its corridor. */
    bool isAgentAtTarget(int32_t id, double threshold) const;
    /** isAgentAtTarget with the agent radius as the threshold */
    bool isAgentAtTarget(int32_t id) const;

    /**
     * Replaces the agent's param fields between frames (picked up
     * by the next syncAgentsToSoA). pathOptimizationRange and
     * obstacleAvoidanceUpdateInterval are normalized as in addAgent.
     */
    bool setAgentParams(int32_t id, const AgentParams& params);

    /** Moves the agent between frames. */
    bool setAgentPosition(int32_t id, const Vec3& position);

    /* ---- read access */

    int agentCount() const { return store_.count; }
    bool hasAgent(int32_t id) const { return slotOf(id) >= 0; }

    /** Agent ids in ascending order (= creation order). */
    void getAgentIds(std::vector<int32_t>& out) const;

    /** What the public agent shows between updates. */
    struct AgentSnapshot {
        int32_t id = -1;
        Vec3 position{0, 0, 0};
        Vec3 velocity{0, 0, 0};
        Vec3 desiredVelocity{0, 0, 0};
        Vec3 newVelocity{0, 0, 0};
        Vec3 displacement{0, 0, 0};
        Vec3 targetPosition{0, 0, 0};
        double desiredSpeed = 0;
        double radius = 0;
        double height = 0;
        double maxAcceleration = 0;
        double maxSpeed = 0;
        double collisionQueryRange = 0;
        double pathOptimizationRange = 0;
        double separationWeight = 0;
        uint32_t updateFlags = 0;
        int32_t state = AgentState::INVALID;
        int32_t targetState = AgentTargetState::NONE;
        /** INVALID_NODE_REF when targetRefIsNull */
        NodeRef targetRef = INVALID_NODE_REF;
        bool targetRefIsNull = true;
        bool targetReplan = false;
        bool targetPathIsPartial = false;
        bool targetReached = false;
        double targetPathfindingTime = 0;
        double topologyOptTime = 0;
        double obstacleAvoidanceUpdateInterval = 1;
    };

    bool getAgent(int32_t id, AgentSnapshot& out) const;

    /* Pointers stay valid until the next addAgent / removeAgent / update. */
    const path_corridor::PathCorridor* agentCorridor(int32_t id) const;
    const std::vector<NodeRef>* agentCorridorPath(int32_t id) const;
    const std::vector<StraightPathPoint>* agentCorners(int32_t id) const;
    const local_boundary::LocalBoundary* agentBoundary(int32_t id) const;

    /** Neighbour list (agent ids and squared distances) in CSR order. Returns the count. */
    int agentNeighbors(int32_t id, std::vector<int32_t>& ids, std::vector<double>& distSqr) const;

    /**
     * Batch export in slot order for rendering: writes up to `capacity` agents
     * (3 doubles each to `out`, ids to `outIds` when not null) and returns the
     * number written.
     */
    int copyPositions(double* out, int32_t* outIds, int capacity) const;

    /** Read-only access to the dense store (slot order), for debugging and tests. */
    const crowd::AgentStore& agentStore() const { return store_; }

private:
    int32_t slotOf(int32_t id) const;
    Vec3 storePosition(int32_t slot) const;
    Vec3 storeTargetPosition(int32_t slot) const;

    /* update stages */
    void syncActiveSlots();
    void selectPlanningAgents();
    void checkPathValidity(const NavMesh& navMesh, double deltaTime);
    void updateTopologyOptimization(const NavMesh& navMesh, double deltaTime);
    void updateMoveRequests(const NavMesh& navMesh, double deltaTime);
    void updateNeighbours(int32_t maxNeighbors, double deltaTime, CrowdUpdateProfile* profile);
    void updateLocalBoundaries(const NavMesh& navMesh);
    void updateCorners(const NavMesh& navMesh, double deltaTime);
    void updateOffMeshConnectionTriggers();
    void updateSteering();
    void updateVelocityPlanning(int32_t maxAvoidanceNeighbors, double maxAvoidanceSamples, CrowdUpdateProfile* profile);
    void integrate(double deltaTime);
    void handleCollisions(double deltaTime, int iterations);
    void updateCorridors(const NavMesh& navMesh);
    void offMeshConnectionUpdate();

    void requestMoveTargetReplan(int32_t slot);
    bool applyCompletedPath(int32_t slot, const NavMesh& navMesh, const std::vector<NodeRef>& newPath, bool partial);
    void retryOrFailPath(int32_t slot);
    void stopAgentMotion(int32_t slot);
    double getDistanceToGoal(int32_t slot, double range) const;

    crowd::SharedPathCache& getSharedPathCache(const NavMesh& navMesh);
    const std::vector<NodeRef>* getSharedPath(const NavMesh& navMesh, const QueryFilter& filter, NodeRef startRef,
                                              NodeRef targetRef, const Vec3& targetPosition);
    void cacheSharedPath(const NavMesh& navMesh, const QueryFilter& filter, NodeRef startRef, NodeRef targetRef,
                         const Vec3& targetPosition, const std::vector<NodeRef>& path);

    int32_t agentIdCounter_ = 0;
    crowd::AgentStore store_;
    std::vector<crowd::AgentData> agents_;
    /** slot ordered like agents_; kept apart so the per-frame corridor update reads them in sequence */
    std::vector<path_corridor::PathCorridor> corridors_;
    crowd::SharedPathCache sharedPathCache_;
    /** set when setAgentParams changed a store updateFlags value since the last frame start */
    bool updateFlagsChanged_ = false;

    /* scratch, never part of agent state */
    path_corridor::Scratch corridorScratch_;
    local_boundary::Scratch boundaryScratch_;
    SlicedFindNodePathResult pathResult_;
    std::vector<NodeRef> mergedPath_;
    FindNearestPolyResult nearestPolyResult_;
    /** updateNeighbours: grid indices of one agent's nearest neighbours */
    std::vector<int32_t> neighbourScratch_;
    /** the obstacle-avoidance query of the agent being solved, shared so it stays in cache */
    obstacle_avoidance::ObstacleAvoidanceQuery avoidanceQuery_;
    /** navMesh revision at the last update, to check every path after a navmesh change */
    int64_t checkedNavMeshRevision_ = -1;
    const NavMesh* checkedNavMesh_ = nullptr;
};

} // namespace navcat
