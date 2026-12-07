#pragma once

#include <utility>
#include <vector>

#include "navcat/nav_mesh.h"

namespace navcat {

/* ------------------------------------------------------------- portals */

/** Left and right points of the portal between two linked nodes. */
bool getPortalPoints(const NavMesh& navMesh, NodeRef fromNodeRef, NodeRef toNodeRef, Vec3& outLeft, Vec3& outRight);

bool getEdgeMidPoint(const NavMesh& navMesh, NodeRef fromNodeRef, NodeRef toNodeRef, Vec3& outMidPoint);

/* ------------------------------------------------------- search nodes */

constexpr uint32_t NODE_FLAG_OPEN = 0x01;
constexpr uint32_t NODE_FLAG_CLOSED = 0x02;
/** parent of the node is not adjacent, found using raycast */
constexpr uint32_t NODE_FLAG_PARENT_DETACHED = 0x04;

struct SearchNode {
    Vec3 position{0, 0, 0};
    /** cost from the previous node to this node */
    double cost = 0;
    /** cost up to this node */
    double total = 0;
    /** INVALID_NODE_REF for null */
    NodeRef parentNodeRef = INVALID_NODE_REF;
    /** -1 for null */
    int32_t parentState = -1;
    int32_t state = 0;
    uint32_t flags = 0;
    NodeRef nodeRef = INVALID_NODE_REF;
};

/**
 * Pool of search nodes grouped by ref. Nodes with the same ref keep insertion
 * order, so `find` returns the earliest matching node. Indices stay valid until
 * clear(); references do not survive add(). clear() is O(1) and keeps all
 * capacity.
 */
class SearchNodePool {
public:
    void clear();
    /** index of the first node with this ref and state, or -1 */
    int32_t find(NodeRef nodeRef, int32_t state) const;
    /** index of the first node with this ref regardless of state, or -1 */
    int32_t findAnyState(NodeRef nodeRef) const;
    /** appends a node and returns its index */
    int32_t add(const SearchNode& node);

    SearchNode& operator[](int32_t index) { return nodes_[size_t(index)]; }
    const SearchNode& operator[](int32_t index) const { return nodes_[size_t(index)]; }
    size_t size() const { return nodes_.size(); }

private:
    std::vector<SearchNode> nodes_;
    /** next node index with the same ref, -1 terminates */
    std::vector<int32_t> nextSameRef_;
    /** open addressing table (linear probing) from ref to its node chain; a slot is live when its generation matches */
    struct Chain {
        uint32_t generation;
        int32_t first;
        int32_t last;
    };
    std::vector<Chain> chains_;
    uint32_t generation_ = 1;
    size_t chainCount_ = 0;

    size_t findSlot(NodeRef nodeRef) const;
    void growChains();
};

/* -------------------------------------------------------- sliced A* */

namespace SlicedFindNodePathStatusFlags {
constexpr uint32_t NOT_INITIALIZED = 0;
constexpr uint32_t IN_PROGRESS = 1;
constexpr uint32_t SUCCESS = 2;
constexpr uint32_t PARTIAL_RESULT = 4;
constexpr uint32_t FAILURE = 8;
constexpr uint32_t INVALID_PARAM = 16;
} // namespace SlicedFindNodePathStatusFlags

namespace SlicedFindNodePathInitFlags {
/** enable any-angle pathfinding with raycast optimisation */
constexpr uint32_t ANY_ANGLE = 1;
} // namespace SlicedFindNodePathInitFlags

struct SlicedNodePathQuery {
    uint32_t status = SlicedFindNodePathStatusFlags::NOT_INITIALIZED;

    /* search parameters */
    NodeRef startNodeRef = INVALID_NODE_REF;
    NodeRef endNodeRef = INVALID_NODE_REF;
    Vec3 startPosition{0, 0, 0};
    Vec3 endPosition{0, 0, 0};
    /** copied at init; filters are compared by `filter.id` */
    QueryFilter filter;

    /* search state, reused between searches */
    SearchNodePool nodes;
    /** binary heap of node indices, ordered by total cost */
    std::vector<int32_t> openList;
    /** -1 for null */
    int32_t lastBestNode = -1;
    double lastBestNodeCost = INF;

    /* raycast optimisation state; raycastLimitSqr is only valid when hasRaycastLimit is set */
    bool hasRaycastLimit = false;
    double raycastLimitSqr = 0;
};

uint32_t initSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, NodeRef startNodeRef, NodeRef endNodeRef,
                                const Vec3& startPosition, const Vec3& endPosition, const QueryFilter& filter,
                                uint32_t flags = 0);

/** returns the number of iterations performed */
int updateSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, int maxIterations);

struct SlicedFindNodePathResult {
    uint32_t status = SlicedFindNodePathStatusFlags::FAILURE;
    std::vector<NodeRef> path;
};

/** finalizeSlicedFindNodePath: `out.path` is cleared and refilled */
void finalizeSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, SlicedFindNodePathResult& out);

/** finalizeSlicedFindNodePathPartial */
void finalizeSlicedFindNodePathPartial(const NavMesh& navMesh, SlicedNodePathQuery& query, const NodeRef* existingPath,
                                       int existingPathCount, SlicedFindNodePathResult& out);

/* ---------------------------------------------------- move along surface */

struct MoveAlongSurfaceResult {
    bool success = false;
    Vec3 position{0, 0, 0};
    NodeRef nodeRef = INVALID_NODE_REF;
    std::vector<NodeRef> visited;
};

MoveAlongSurfaceResult& moveAlongSurface(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition,
                                         const Vec3& endPosition, const QueryFilter& filter, MoveAlongSurfaceResult& result);

/* -------------------------------------------------------------- raycast */

struct RaycastResult {
    /** hit parameter along the segment, MAX_VALUE when no wall was hit */
    double t = 0;
    Vec3 hitNormal{0, 0, 0};
    int hitEdgeIndex = -1;
    /** visited polygon refs */
    std::vector<NodeRef> path;
    /** only accumulated by raycastWithCosts */
    double pathCost = 0;
};

RaycastResult& raycast(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition, const Vec3& endPosition,
                       const QueryFilter& filter, RaycastResult& result);

RaycastResult& raycastWithCosts(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition, const Vec3& endPosition,
                                const QueryFilter& filter, NodeRef prevRef, RaycastResult& result);

/* -------------------------------------------------------- straight path */

namespace FindStraightPathOptions {
constexpr uint32_t ALL_CROSSINGS = 1;
constexpr uint32_t AREA_CROSSINGS = 2;
} // namespace FindStraightPathOptions

namespace StraightPathPointFlags {
constexpr uint32_t START = 0;
constexpr uint32_t END = 1;
constexpr uint32_t OFFMESH = 2;
} // namespace StraightPathPointFlags

namespace FindStraightPathResultFlags {
constexpr uint32_t NONE = 0;
constexpr uint32_t SUCCESS = 1 << 0;
constexpr uint32_t PARTIAL_PATH = 1 << 2;
constexpr uint32_t MAX_POINTS_REACHED = 1 << 3;
constexpr uint32_t INVALID_INPUT = 1 << 4;
} // namespace FindStraightPathResultFlags

struct StraightPathPoint {
    Vec3 position{0, 0, 0};
    NodeType type = NodeType::POLY;
    /** INVALID_NODE_REF for null */
    NodeRef nodeRef = INVALID_NODE_REF;
    /** StraightPathPointFlags */
    uint32_t flags = 0;
};

struct FindStraightPathResult {
    uint32_t flags = FindStraightPathResultFlags::NONE;
    bool success = false;
    std::vector<StraightPathPoint> path;
};

/** maxPoints < 0 means unlimited. `result.path` is cleared and refilled. */
FindStraightPathResult& findStraightPath(const NavMesh& navMesh, const Vec3& start, const Vec3& end, const NodeRef* pathNodeRefs,
                                         int pathCount, int maxPoints, uint32_t straightPathOptions,
                                         FindStraightPathResult& result);

/* ---------------------------------------------------- local neighbourhood */

struct FindLocalNeighbourhoodResult {
    bool success = false;
    /** polygons in the local neighbourhood, start polygon first */
    std::vector<NodeRef> nodeRefs;
    /** search nodes, parents included */
    SearchNodePool searchNodes;
    /* scratch */
    std::vector<int32_t> stack;
};

FindLocalNeighbourhoodResult& findLocalNeighbourhood(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& position,
                                                     double radius, const QueryFilter& filter, FindLocalNeighbourhoodResult& out);

struct PolyWallSegmentsResult {
    bool success = false;
    /** 6 doubles per segment: start xyz, end xyz */
    std::vector<double> segmentVerts;
    /** per segment, INVALID_NODE_REF for walls */
    std::vector<NodeRef> segmentRefs;
    /* scratch for interval sorting */
    struct Interval {
        NodeRef nodeRef;
        double tmin;
        double tmax;
    };
    std::vector<Interval> intervals;
};

PolyWallSegmentsResult& getPolyWallSegments(const NavMesh& navMesh, NodeRef nodeRef, const QueryFilter& filter,
                                            bool includePortals, PolyWallSegmentsResult& out);

/* ----------------------------------------------------------- flow field */

/**
 * The cheapest route from every polygon to one target, baked by a Dijkstra
 * search outwards from the target over the polygon links. Costs are the
 * filter's costs measured like the A* search: between portal midpoints, with
 * the last leg ending at the target position. The per-node arrays are indexed
 * by node index. A field belongs to one nav mesh revision, see isFlowFieldCurrent.
 */
struct FlowField {
    NodeRef targetRef = INVALID_NODE_REF;
    Vec3 targetPosition{0, 0, 0};
    /** copied by bakeFlowField */
    QueryFilter filter;
    /** the nav mesh and revision the field was baked for, null before the first bake */
    const NavMesh* navMesh = nullptr;
    int64_t navMeshRevision = -1;

    /** per node index: the node's ref at bake time, so a later node at the same index does not match */
    std::vector<NodeRef> nodeRefs;
    /** per node index: cost from the node's exit to the target, INF when the target cannot be reached */
    std::vector<double> costs;
    /** per node index: the next node towards the target, INVALID_NODE_REF at the target and when unreachable */
    std::vector<NodeRef> nextRefs;
    /** per node index: where the route leaves the node, the midpoint of the portal to the next node (the target position at the
     * target) */
    std::vector<Vec3> exits;
    /** node indices of the reachable nodes in order of increasing cost, the target first */
    std::vector<int32_t> reachable;

    /* scratch */
    /** open list of (cost, node index), a binary min-heap */
    std::vector<std::pair<double, int32_t>> open;
    std::vector<uint8_t> settled;
};

/**
 * Bakes the field towards targetRef / targetPosition. Returns false, leaving no
 * reachable node, when the target is invalid or does not pass the filter.
 */
bool bakeFlowField(FlowField& field, const NavMesh& navMesh, NodeRef targetRef, const Vec3& targetPosition,
                   const QueryFilter& filter);

/** whether the field was baked for this nav mesh at its current revision */
bool isFlowFieldCurrent(const FlowField& field, const NavMesh& navMesh);

/** cost from the node's exit to the target, INF when the node cannot reach the target */
double getFlowFieldCost(const FlowField& field, NodeRef nodeRef);

/**
 * Cost from `position` inside nodeRef to the target: the distance to the node's
 * exit plus the node's cost. INF when the node cannot reach the target.
 */
double getFlowFieldCostFrom(const FlowField& field, NodeRef nodeRef, const Vec3& position);

/** the next node towards the target, INVALID_NODE_REF at the target and when the node cannot reach it */
NodeRef getFlowFieldNext(const FlowField& field, NodeRef nodeRef);

/**
 * Writes the node path from startRef to the target (both included) to `out`.
 * A startRef outside the field (one that fails the filter) steps to the linked
 * node with the cheapest route first, as the A* search does not filter its start
 * node. Returns false, with `out` cleared, when startRef cannot reach the target.
 */
bool followFlowField(const FlowField& field, const NavMesh& navMesh, NodeRef startRef, std::vector<NodeRef>& out);

} // namespace navcat
