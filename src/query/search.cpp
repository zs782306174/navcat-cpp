#include <algorithm>
#include <utility>

#include "navcat/geometry.h"
#include "navcat/query.h"

namespace navcat {

/* ------------------------------------------------------ SearchNodePool */

namespace {

inline size_t hashNodeRef(NodeRef nodeRef) {
    uint64_t h = nodeRef * 0x9E3779B97F4A7C15ull;
    h ^= h >> 32;
    return size_t(h);
}

} // namespace

void SearchNodePool::clear() {
    nodes_.clear();
    nextSameRef_.clear();
    chainCount_ = 0;
    // bumping the generation empties every slot without touching the table
    generation_++;
    if (generation_ == 0) {
        for (Chain& chain : chains_) chain.generation = 0;
        generation_ = 1;
    }
}

size_t SearchNodePool::findSlot(NodeRef nodeRef) const {
    const size_t mask = chains_.size() - 1;
    size_t slot = hashNodeRef(nodeRef) & mask;
    while (chains_[slot].generation == generation_) {
        if (nodes_[size_t(chains_[slot].first)].nodeRef == nodeRef) return slot;
        slot = (slot + 1) & mask;
    }
    return slot;
}

void SearchNodePool::growChains() {
    std::vector<Chain> old;
    old.swap(chains_);
    chains_.assign(old.empty() ? 64 : old.size() * 2, Chain{0, -1, -1});
    for (const Chain& chain : old) {
        if (chain.generation != generation_) continue;
        chains_[findSlot(nodes_[size_t(chain.first)].nodeRef)] = chain;
    }
}

int32_t SearchNodePool::find(NodeRef nodeRef, int32_t state) const {
    if (chainCount_ == 0) return -1;
    const Chain& chain = chains_[findSlot(nodeRef)];
    if (chain.generation != generation_) return -1;
    for (int32_t i = chain.first; i != -1; i = nextSameRef_[size_t(i)]) {
        if (nodes_[size_t(i)].state == state) return i;
    }
    return -1;
}

int32_t SearchNodePool::findAnyState(NodeRef nodeRef) const {
    if (chainCount_ == 0) return -1;
    const Chain& chain = chains_[findSlot(nodeRef)];
    if (chain.generation != generation_) return -1;
    return chain.first;
}

int32_t SearchNodePool::add(const SearchNode& node) {
    // keep the load factor at or below 1/2
    if ((chainCount_ + 1) * 2 > chains_.size()) growChains();

    const int32_t index = int32_t(nodes_.size());
    nodes_.push_back(node);
    nextSameRef_.push_back(-1);

    Chain& chain = chains_[findSlot(node.nodeRef)];
    if (chain.generation != generation_) {
        chain.generation = generation_;
        chain.first = index;
        chain.last = index;
        chainCount_++;
    } else {
        nextSameRef_[size_t(chain.last)] = index;
        chain.last = index;
    }
    return index;
}

/* ------------------------------------------------------------ queue */

namespace {

constexpr double HEURISTIC_SCALE = 0.999; // Search heuristic scale

// The open list holds search node indices, ordered by SearchNode::total (binary min-heap).

void bubbleUpQueue(std::vector<int32_t>& queue, const SearchNodePool& pool, int i, int32_t node) {
    // note: (index > 0) means there is a parent. (i - 1) / 2 is only meaningful when i > 0
    int parent = (i - 1) / 2;

    while (i > 0 && pool[queue[size_t(parent)]].total > pool[node].total) {
        queue[size_t(i)] = queue[size_t(parent)];
        i = parent;
        parent = (i - 1) / 2;
    }

    queue[size_t(i)] = node;
}

void trickleDownQueue(std::vector<int32_t>& queue, const SearchNodePool& pool, int i, int32_t node) {
    const int count = int(queue.size());
    int child = 2 * i + 1;

    while (child < count) {
        // if there is a right child and it is smaller than the left child
        if (child + 1 < count && pool[queue[size_t(child + 1)]].total < pool[queue[size_t(child)]].total) child++;

        // if the current node is smaller than the smallest child, we are done
        if (pool[node].total <= pool[queue[size_t(child)]].total) break;

        // move the smallest child up
        queue[size_t(i)] = queue[size_t(child)];
        i = child;
        child = i * 2 + 1;
    }

    queue[size_t(i)] = node;
}

void pushNodeToQueue(std::vector<int32_t>& queue, const SearchNodePool& pool, int32_t node) {
    queue.push_back(node);
    bubbleUpQueue(queue, pool, int(queue.size()) - 1, node);
}

/** returns -1 for an empty queue */
int32_t popNodeFromQueue(std::vector<int32_t>& queue, const SearchNodePool& pool) {
    if (queue.empty()) return -1;

    const int32_t node = queue[0];
    const int32_t lastNode = queue.back();
    queue.pop_back();

    if (!queue.empty()) {
        queue[0] = lastNode;
        trickleDownQueue(queue, pool, 0, lastNode);
    }

    return node;
}

void reindexNodeInQueue(std::vector<int32_t>& queue, const SearchNodePool& pool, int32_t node) {
    const SearchNode& searchNode = pool[node];
    for (size_t i = 0; i < queue.size(); i++) {
        const SearchNode& queued = pool[queue[i]];
        if (queued.nodeRef == searchNode.nodeRef && queued.state == searchNode.state) {
            queue[i] = node;
            bubbleUpQueue(queue, pool, int(i), node);
            return;
        }
    }
}

} // namespace

/* ------------------------------------------------------------- portals */

bool getPortalPoints(const NavMesh& navMesh, NodeRef fromNodeRef, NodeRef toNodeRef, Vec3& outLeft, Vec3& outRight) {
    // find the link that points to the 'to' polygon.
    const NavMeshLink* toLink = nullptr;

    const NavMeshNode* fromNode = getNodeByRef(navMesh, fromNodeRef);
    if (!fromNode) return false;

    for (const int32_t linkIndex : fromNode->links) {
        const NavMeshLink& link = navMesh.links[size_t(linkIndex)];

        if (link.toNodeRef == toNodeRef) {
            // found the link to the target polygon.
            toLink = &link;
            break;
        }
    }

    // no link found to the target polygon.
    if (!toLink) return false;

    const NodeType fromNodeType = getNodeRefType(fromNodeRef);
    const NodeType toNodeType = getNodeRefType(toNodeRef);

    // handle from poly to poly
    if (fromNodeType == NodeType::POLY && toNodeType == NodeType::POLY) {
        // get the 'from' and 'to' tiles
        const NavMeshTile* fromTile = navMesh.tile(fromNode->tileId);
        if (!fromTile || fromNode->polyIndex < 0 || size_t(fromNode->polyIndex) >= fromTile->polys.size()) return false;
        const NavMeshPoly& fromPoly = fromTile->polys[size_t(fromNode->polyIndex)];
        const int32_t* fromPolyVertices = fromTile->polyVertsOf(fromPoly);

        // find portal vertices
        const int v0Index = fromPolyVertices[toLink->edge];
        const int v1Index = fromPolyVertices[(toLink->edge + 1) % fromPoly.vertCount];
        const int v0Offset = v0Index * 3;
        const int v1Offset = v1Index * 3;

        // if the link is at tile boundary, clamp the vertices to the link width.
        if (toLink->side != 0xff && (toLink->bmin != 0 || toLink->bmax != 255)) {
            // unpack portal limits and lerp
            const double s = 1.0 / 255.0;
            const double tmin = toLink->bmin * s;
            const double tmax = toLink->bmax * s;

            Vec3 start, end;
            vec3::fromBuffer(start, fromTile->vertices.data(), v0Offset);
            vec3::fromBuffer(end, fromTile->vertices.data(), v1Offset);
            vec3::lerp(outLeft, start, end, tmin);
            vec3::lerp(outRight, start, end, tmax);
        } else {
            // no clamping needed - direct copy
            vec3::fromBuffer(outLeft, fromTile->vertices.data(), v0Offset);
            vec3::fromBuffer(outRight, fromTile->vertices.data(), v1Offset);
        }

        return true;
    }

    // off-mesh connections are not ported: the poly <-> off-mesh branches fail like a missing connection
    return false;
}

bool getEdgeMidPoint(const NavMesh& navMesh, NodeRef fromNodeRef, NodeRef toNodeRef, Vec3& outMidPoint) {
    Vec3 left, right;
    if (!getPortalPoints(navMesh, fromNodeRef, toNodeRef, left, right)) return false;

    outMidPoint[0] = (left[0] + right[0]) * 0.5;
    outMidPoint[1] = (left[1] + right[1]) * 0.5;
    outMidPoint[2] = (left[2] + right[2]) * 0.5;

    return true;
}

/* ---------------------------------------------------------- sliced A* */

uint32_t initSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, NodeRef startNodeRef, NodeRef endNodeRef,
                                const Vec3& startPosition, const Vec3& endPosition, const QueryFilter& filter, uint32_t flags) {
    using namespace SlicedFindNodePathStatusFlags;

    // set search parameters
    query.startNodeRef = startNodeRef;
    query.endNodeRef = endNodeRef;
    query.startPosition = startPosition;
    query.endPosition = endPosition;
    query.filter = filter;

    // reset search state
    query.status = FAILURE;
    query.nodes.clear();
    query.openList.clear();
    query.lastBestNode = -1;
    query.lastBestNodeCost = INF;

    // validate input
    if (!isValidNodeRef(navMesh, startNodeRef) || !isValidNodeRef(navMesh, endNodeRef) || !vec3::finite(startPosition) ||
        !vec3::finite(endPosition)) {
        query.status = FAILURE | INVALID_PARAM;
        return query.status;
    }

    // handle raycast optimization
    if (flags & SlicedFindNodePathInitFlags::ANY_ANGLE) {
        // set raycast limit for any-angle pathfinding
        query.hasRaycastLimit = true;
        query.raycastLimitSqr = 25.0; // reasonable default value
    } else {
        // clear raycast optimization
        query.hasRaycastLimit = false;
        query.raycastLimitSqr = 0;
    }

    // start node
    SearchNode startNode;
    startNode.cost = 0;
    startNode.total = vec3::distance(startPosition, endPosition) * HEURISTIC_SCALE;
    startNode.parentNodeRef = INVALID_NODE_REF;
    startNode.parentState = -1;
    startNode.nodeRef = startNodeRef;
    startNode.state = 0;
    startNode.flags = NODE_FLAG_OPEN;
    startNode.position = startPosition;

    const int32_t startIndex = query.nodes.add(startNode);
    query.lastBestNode = startIndex;
    query.lastBestNodeCost = startNode.total;

    // early exit if the start poly is the end poly
    if (startNodeRef == endNodeRef) {
        query.status = SUCCESS;
        return query.status;
    }

    pushNodeToQueue(query.openList, query.nodes, startIndex);
    query.status = IN_PROGRESS;

    return query.status;
}

int updateSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, int maxIterations) {
    using namespace SlicedFindNodePathStatusFlags;

    static RaycastResult s_rayResult;

    int itersDone = 0;

    // check if query is in valid state
    if (!(query.status & IN_PROGRESS)) return itersDone;

    // validate refs are still valid
    if (!isValidNodeRef(navMesh, query.startNodeRef) || !isValidNodeRef(navMesh, query.endNodeRef)) {
        query.status = FAILURE;
        return itersDone;
    }

    const QueryFilter& filter = query.filter;
    SearchNodePool& nodes = query.nodes;

    while (itersDone < maxIterations && !query.openList.empty()) {
        itersDone++;

        // remove best node from open list and close it
        const int32_t bestIndex = popNodeFromQueue(query.openList, nodes);
        nodes[bestIndex].flags &= ~NODE_FLAG_OPEN;
        nodes[bestIndex].flags |= NODE_FLAG_CLOSED;

        // check if we've reached the goal
        if (nodes[bestIndex].nodeRef == query.endNodeRef) {
            query.lastBestNode = bestIndex;
            query.status = SUCCESS;
            return itersDone;
        }

        // get best node
        const NodeRef bestNodeRef = nodes[bestIndex].nodeRef;
        const NavMeshNode& bestNode = *getNodeByRef(navMesh, bestNodeRef);

        // get parent for backtracking prevention (INVALID_NODE_REF if there is none)
        const NodeRef parentNodeRef = nodes[bestIndex].parentNodeRef;

        // expand to neighbors
        for (const int32_t linkIndex : bestNode.links) {
            const NavMeshLink& link = navMesh.links[size_t(linkIndex)];
            const NodeRef neighbourNodeRef = link.toNodeRef;

            // skip parent nodes
            if (parentNodeRef != INVALID_NODE_REF && neighbourNodeRef == parentNodeRef) continue;

            // apply filter
            if (!filter.passFilter(neighbourNodeRef, navMesh)) continue;

            // handle tile boundary crossing
            int32_t state = 0;
            if (link.side != 0xff) state = link.side >> 1;

            // get or create neighbor node
            int32_t neighbourIndex = nodes.find(neighbourNodeRef, state);

            if (neighbourIndex == -1) {
                SearchNode neighbourSearchNode;
                neighbourSearchNode.cost = 0;
                neighbourSearchNode.total = 0;
                neighbourSearchNode.parentNodeRef = INVALID_NODE_REF;
                neighbourSearchNode.parentState = -1;
                neighbourSearchNode.nodeRef = neighbourNodeRef;
                neighbourSearchNode.state = state;
                neighbourSearchNode.flags = 0;
                neighbourSearchNode.position = {0, 0, 0};

                neighbourIndex = nodes.add(neighbourSearchNode);

                getEdgeMidPoint(navMesh, bestNodeRef, neighbourNodeRef, nodes[neighbourIndex].position);
            }

            // no nodes are added below, so these references stay valid for this link
            SearchNode& bestSearchNode = nodes[bestIndex];
            SearchNode& neighbourSearchNode = nodes[neighbourIndex];

            // calculate costs
            double cost = 0;
            double heuristic = 0;

            // check for raycast shortcut (if enabled)
            bool foundShortcut = false;
            if (query.hasRaycastLimit && query.raycastLimitSqr != 0 && bestSearchNode.parentNodeRef != INVALID_NODE_REF &&
                bestSearchNode.parentState != -1) {
                // get grandparent node for potential raycast shortcut
                const int32_t grandparentIndex = nodes.find(bestSearchNode.parentNodeRef, bestSearchNode.parentState);

                if (grandparentIndex != -1) {
                    const SearchNode& grandparentNode = nodes[grandparentIndex];
                    const double rayLength = vec3::distance(grandparentNode.position, neighbourSearchNode.position);

                    if (rayLength < std::sqrt(query.raycastLimitSqr)) {
                        // attempt raycast from grandparent to current neighbor
                        const RaycastResult& rayResult = raycastWithCosts(
                            navMesh, grandparentNode.nodeRef, grandparentNode.position, neighbourSearchNode.position, filter,
                            grandparentNode.parentNodeRef, // pass the great-grandparent for accurate cost calculations
                            s_rayResult);

                        // if the raycast didn't hit anything, we can take the shortcut
                        if (rayResult.t >= 1.0) {
                            foundShortcut = true;
                            cost = grandparentNode.cost + rayResult.pathCost;
                        }
                    }
                }
            }

            // normal cost calculation (if no shortcut found)
            if (!foundShortcut) {
                const double curCost = filter.getCost(bestSearchNode.position, neighbourSearchNode.position, navMesh,
                                                      parentNodeRef, bestNodeRef, neighbourNodeRef);
                cost = bestSearchNode.cost + curCost;
            }

            // special case for last node - add cost to reach end position
            if (neighbourNodeRef == query.endNodeRef) {
                const double endCost = filter.getCost(neighbourSearchNode.position, query.endPosition, navMesh, bestNodeRef,
                                                      neighbourNodeRef, INVALID_NODE_REF);
                cost = cost + endCost;
                heuristic = 0;
            } else {
                heuristic = vec3::distance(neighbourSearchNode.position, query.endPosition) * HEURISTIC_SCALE;
            }

            const double total = cost + heuristic;

            // skip if worse than existing
            if (((neighbourSearchNode.flags & NODE_FLAG_OPEN) && total >= neighbourSearchNode.total) ||
                ((neighbourSearchNode.flags & NODE_FLAG_CLOSED) && total >= neighbourSearchNode.total)) {
                continue;
            }

            // update node
            if (foundShortcut) {
                neighbourSearchNode.parentNodeRef = bestSearchNode.parentNodeRef;
                neighbourSearchNode.parentState = bestSearchNode.parentState;
            } else {
                neighbourSearchNode.parentNodeRef = bestSearchNode.nodeRef;
                neighbourSearchNode.parentState = bestSearchNode.state;
            }
            neighbourSearchNode.cost = cost;
            neighbourSearchNode.total = total;
            neighbourSearchNode.flags &= ~NODE_FLAG_CLOSED;

            // mark as detached parent if raycast shortcut was used
            if (foundShortcut) {
                neighbourSearchNode.flags |= NODE_FLAG_PARENT_DETACHED;
            } else {
                neighbourSearchNode.flags &= ~NODE_FLAG_PARENT_DETACHED;
            }

            if (neighbourSearchNode.flags & NODE_FLAG_OPEN) {
                reindexNodeInQueue(query.openList, nodes, neighbourIndex);
            } else {
                neighbourSearchNode.flags |= NODE_FLAG_OPEN;
                pushNodeToQueue(query.openList, nodes, neighbourIndex);
            }

            // update best node tracking
            if (heuristic < query.lastBestNodeCost) {
                query.lastBestNodeCost = heuristic;
                query.lastBestNode = neighbourIndex;
            }
        }
    }

    // check if the search is exhausted
    if (query.openList.empty()) query.status = SUCCESS | PARTIAL_RESULT;

    return itersDone;
}

namespace {

/**
 * Walks the parent chain from `fromNode` and writes the forward path into `outPath`, filling in raycast
 * shortcuts when any-angle search was enabled. Shared tail of both finalize functions.
 */
void buildFinalPath(const NavMesh& navMesh, const SlicedNodePathQuery& query, int32_t fromNode, std::vector<NodeRef>& outPath) {
    struct PathNode {
        int32_t node;
        bool wasDetached;
    };
    static std::vector<PathNode> s_reversedPath;
    static RaycastResult s_rayResult;

    const SearchNodePool& nodes = query.nodes;

    // reverse the path by traversing the parent chain
    s_reversedPath.clear();
    int32_t currentNode = fromNode;

    while (currentNode != -1) {
        const SearchNode& current = nodes[currentNode];
        const bool wasDetached = (current.flags & NODE_FLAG_PARENT_DETACHED) != 0;
        s_reversedPath.push_back({currentNode, wasDetached});

        // a parent chain can not be longer than the pool, so a longer one means a cycle
        if (s_reversedPath.size() > nodes.size()) break;

        if (current.parentNodeRef != INVALID_NODE_REF && current.parentState != -1) {
            currentNode = nodes.find(current.parentNodeRef, current.parentState);
        } else {
            currentNode = -1;
        }
    }

    // reverse to get forward order
    std::reverse(s_reversedPath.begin(), s_reversedPath.end());

    // build final path, filling in raycast shortcuts if any-angle pathfinding was enabled
    outPath.clear();

    if (query.hasRaycastLimit) {
        // any-angle pathfinding was enabled, need to fill in raycast shortcuts
        for (size_t i = 0; i < s_reversedPath.size(); i++) {
            const PathNode& current = s_reversedPath[i];
            const PathNode* next = i + 1 < s_reversedPath.size() ? &s_reversedPath[i + 1] : nullptr;

            // note: tests the current node's own detached flag
            if (next && current.wasDetached) {
                const SearchNode& currentSearchNode = nodes[current.node];
                const SearchNode& nextSearchNode = nodes[next->node];

                // raycast from current position to next position to get intermediate polygons
                const RaycastResult& rayResult = raycast(navMesh, currentSearchNode.nodeRef, currentSearchNode.position,
                                                         nextSearchNode.position, query.filter, s_rayResult);

                // add all polygons from the raycast
                for (const NodeRef polyRef : rayResult.path) outPath.push_back(polyRef);

                // the raycast ends on a poly boundary and might include the next poly
                // remove duplicate if the last poly in raycast matches the next node
                if (!outPath.empty() && outPath.back() == nextSearchNode.nodeRef) outPath.pop_back();
            } else {
                // normal adjacent connection, just add the node
                outPath.push_back(nodes[current.node].nodeRef);
            }
        }
    } else {
        // no any-angle pathfinding, just extract the node refs
        for (size_t i = 0; i < s_reversedPath.size(); i++) outPath.push_back(nodes[s_reversedPath[i].node].nodeRef);
    }
}

} // namespace

void finalizeSlicedFindNodePath(const NavMesh& navMesh, SlicedNodePathQuery& query, SlicedFindNodePathResult& out) {
    using namespace SlicedFindNodePathStatusFlags;

    out.status = FAILURE;
    out.path.clear();

    if (query.lastBestNode == -1) {
        query.status = FAILURE;
        out.status = query.status;
        return;
    }

    // handle same start/end case
    if (query.startNodeRef == query.endNodeRef) {
        out.path.push_back(query.startNodeRef);
        out.status = SUCCESS;
        // reset query
        query.status = NOT_INITIALIZED;
        return;
    }

    // check for partial result
    if (query.nodes[query.lastBestNode].nodeRef != query.endNodeRef) query.status |= PARTIAL_RESULT;

    buildFinalPath(navMesh, query, query.lastBestNode, out.path);

    out.status = SUCCESS | (query.status & PARTIAL_RESULT);

    // reset query
    query.status = NOT_INITIALIZED;
}

void finalizeSlicedFindNodePathPartial(const NavMesh& navMesh, SlicedNodePathQuery& query, const NodeRef* existingPath,
                                       int existingPathCount, SlicedFindNodePathResult& out) {
    using namespace SlicedFindNodePathStatusFlags;

    // find furthest visited node from existing path. existingPath is only read here, so it may alias out.path
    int32_t furthestNode = -1;

    for (int i = existingPathCount - 1; i >= 0; i--) {
        // first node with a matching nodeRef (regardless of state)
        furthestNode = query.nodes.findAnyState(existingPath[i]);

        if (furthestNode != -1) break;
    }

    out.status = FAILURE;
    out.path.clear();

    if (furthestNode == -1) {
        furthestNode = query.lastBestNode;
        query.status |= PARTIAL_RESULT;
    }

    if (furthestNode == -1) {
        query.status = FAILURE;
        out.status = query.status;
        return;
    }

    // handle same start/end case
    if (query.startNodeRef == query.endNodeRef) {
        out.path.push_back(query.startNodeRef);
        out.status = SUCCESS;
        // reset query
        query.status = NOT_INITIALIZED;
        return;
    }

    // mark as partial result since we're working with an incomplete search
    query.status |= PARTIAL_RESULT;

    buildFinalPath(navMesh, query, furthestNode, out.path);

    out.status = SUCCESS | PARTIAL_RESULT;

    // reset query
    query.status = NOT_INITIALIZED;
}

/* --------------------------------------------------- move along surface */

namespace {

std::vector<double> s_moveAlongSurfaceVertices;

int collectMoveAlongSurfaceVertices(const NavMeshTile& tile, const NavMeshPoly& poly) {
    const int vertexCount = poly.vertCount;
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    if (s_moveAlongSurfaceVertices.size() < size_t(vertexCount) * 3) s_moveAlongSurfaceVertices.resize(size_t(vertexCount) * 3);
    double* vertices = s_moveAlongSurfaceVertices.data();
    for (int i = 0; i < vertexCount; i++) {
        const int source = polyVertices[i] * 3;
        const int destination = i * 3;
        vertices[destination] = tile.vertices[size_t(source)];
        vertices[destination + 1] = tile.vertices[size_t(source + 1)];
        vertices[destination + 2] = tile.vertices[size_t(source + 2)];
    }
    return vertexCount;
}

void projectMoveAlongSurfaceResult(MoveAlongSurfaceResult& result, const NavMesh& navMesh) {
    static GetPolyHeightResult s_polyHeight;

    const TileAndPoly tileAndPoly = getTileAndPolyByRef(result.nodeRef, navMesh);
    if (!tileAndPoly.success) return;

    const GetPolyHeightResult& polyHeightResult =
        getPolyHeight(s_polyHeight, *tileAndPoly.tile, *tileAndPoly.poly, tileAndPoly.polyIndex, result.position);
    if (polyHeightResult.success) result.position[1] = polyHeightResult.height;
}

} // namespace

MoveAlongSurfaceResult& moveAlongSurface(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition,
                                         const Vec3& endPosition, const QueryFilter& filter, MoveAlongSurfaceResult& result) {
    // the search is small, so visited lookups are a linear scan of nodeRefs
    static std::vector<NodeRef> s_nodeRefs;
    static std::vector<int32_t> s_parentIndices;
    static std::vector<int32_t> s_queue;

    result.success = false;
    result.nodeRef = startNodeRef;
    result.visited.clear();
    result.position = startPosition;

    if (!isValidNodeRef(navMesh, startNodeRef) || !vec3::finite(startPosition) || !vec3::finite(endPosition)) return result;

    result.success = true;

    const TileAndPoly startTileAndPoly = getTileAndPolyByRef(startNodeRef, navMesh);
    if (startTileAndPoly.success) {
        const int vertexCount = collectMoveAlongSurfaceVertices(*startTileAndPoly.tile, *startTileAndPoly.poly);
        if (geometry::pointInPoly(endPosition, s_moveAlongSurfaceVertices.data(), vertexCount)) {
            result.visited.push_back(startNodeRef);
            result.position = endPosition;
            // projectMoveAlongSurfaceResult, without testing the polygon again
            result.position[1] =
                getPolyHeightInside(*startTileAndPoly.tile, *startTileAndPoly.poly, startTileAndPoly.polyIndex, endPosition);
            return result;
        }
    }

    std::vector<NodeRef>& nodeRefs = s_nodeRefs;
    std::vector<int32_t>& parentIndices = s_parentIndices;
    std::vector<int32_t>& queue = s_queue;
    nodeRefs.assign(1, startNodeRef);
    parentIndices.assign(1, -1);
    queue.assign(1, 0);

    Vec3 bestPos = startPosition;
    double bestDist = INF;
    int32_t bestNodeIndex = 0;

    // search constraints
    Vec3 searchPos;
    vec3::lerp(searchPos, startPosition, endPosition, 0.5);
    const double searchRad = vec3::distance(startPosition, endPosition) / 2.0 + 0.001;
    const double searchRadSqr = searchRad * searchRad;

    Vec3 vj, vi;
    geometry::DistancePtSegSqr2dResult distResult;

    // breadth-first search queue (no priority needed for this algorithm)
    size_t queueCursor = 0;
    while (queueCursor < queue.size()) {
        const int32_t currentNodeIndex = queue[queueCursor++];

        // get poly and tile
        const NodeRef curRef = nodeRefs[size_t(currentNodeIndex)];
        const TileAndPoly tileAndPoly = getTileAndPolyByRef(curRef, navMesh);

        if (!tileAndPoly.success) continue;

        // collect vertices
        const int nv = collectMoveAlongSurfaceVertices(*tileAndPoly.tile, *tileAndPoly.poly);
        const double* vertices = s_moveAlongSurfaceVertices.data();

        // if target is inside the poly, stop search
        if (geometry::pointInPoly(endPosition, vertices, nv)) {
            bestNodeIndex = currentNodeIndex;
            bestPos = endPosition;
            break;
        }

        // find wall edges and find nearest point inside the walls
        const NavMeshNode& node = *getNodeByRef(navMesh, curRef);
        for (int i = 0, j = nv - 1; i < nv; j = i++) {
            bool hasTraversableLink = false;

            for (const int32_t linkIndex : node.links) {
                const NavMeshLink& link = navMesh.links[size_t(linkIndex)];
                if (link.edge != j) continue;

                const NodeRef neighbourRef = link.toNodeRef;
                if (!filter.passFilter(neighbourRef, navMesh)) continue;
                hasTraversableLink = true;

                // skip if already visited
                if (std::find(nodeRefs.begin(), nodeRefs.end(), neighbourRef) != nodeRefs.end()) continue;

                // skip the link if it is too far from search constraint
                vec3::fromBuffer(vj, vertices, j * 3);
                vec3::fromBuffer(vi, vertices, i * 3);
                const double distSqr = geometry::distancePtSegSqr2d(distResult, searchPos, vj, vi).distSqr;
                if (distSqr > searchRadSqr) continue;

                const int32_t neighbourNodeIndex = int32_t(nodeRefs.size());
                nodeRefs.push_back(neighbourRef);
                parentIndices.push_back(currentNodeIndex);
                queue.push_back(neighbourNodeIndex);
            }

            if (!hasTraversableLink) {
                // wall edge, calc distance
                vec3::fromBuffer(vj, vertices, j * 3);
                vec3::fromBuffer(vi, vertices, i * 3);

                geometry::distancePtSegSqr2d(distResult, endPosition, vj, vi);

                if (distResult.distSqr < bestDist) {
                    // update nearest distance
                    vec3::lerp(bestPos, vj, vi, distResult.t);
                    bestDist = distResult.distSqr;
                    bestNodeIndex = currentNodeIndex;
                }
            }
        }
    }

    int32_t currentNodeIndex = bestNodeIndex;
    while (currentNodeIndex >= 0) {
        result.visited.push_back(nodeRefs[size_t(currentNodeIndex)]);
        currentNodeIndex = parentIndices[size_t(currentNodeIndex)];
    }
    std::reverse(result.visited.begin(), result.visited.end());

    result.position = bestPos;
    result.nodeRef = nodeRefs[size_t(bestNodeIndex)];
    projectMoveAlongSurfaceResult(result, navMesh);

    return result;
}

/* -------------------------------------------------------------- raycast */

namespace {

/**
 * Internal base implementation of raycast that handles both cost calculation modes.
 *
 * Casts a 'walkability' ray along the surface of the navigation mesh from
 * the start position toward the end position. The raycast ignores the
 * y-value of the end position (2D check).
 */
RaycastResult& raycastBase(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition, const Vec3& endPosition,
                           const QueryFilter& filter, bool calculateCosts, NodeRef prevRef, RaycastResult& result) {
    static std::vector<double> s_vertices;

    result.t = 0;
    result.hitNormal = {0, 0, 0};
    result.hitEdgeIndex = -1;
    result.path.clear();
    result.pathCost = 0;

    // validate input
    if (!isValidNodeRef(navMesh, startNodeRef) || !vec3::finite(startPosition) || !vec3::finite(endPosition)) return result;

    NodeRef curRef = startNodeRef;
    NodeRef prevRefTracking = prevRef;

    geometry::IntersectSegmentPoly2DResult intersectResult;

    // only read after being set when calculateCosts is true
    Vec3 dir{0, 0, 0};
    Vec3 curPos{0, 0, 0};
    Vec3 lastPos{0, 0, 0};

    if (calculateCosts) {
        vec3::subtract(dir, endPosition, startPosition);
        curPos = startPosition;
    }

    while (curRef != INVALID_NODE_REF) {
        // get current tile and poly
        const TileAndPoly tileAndPolyResult = getTileAndPolyByRef(curRef, navMesh);
        if (!tileAndPolyResult.success) break;
        const NavMeshTile& tile = *tileAndPolyResult.tile;
        const NavMeshPoly& poly = *tileAndPolyResult.poly;
        const int32_t* polyVertices = tile.polyVertsOf(poly);

        // collect current poly vertices
        const int nv = poly.vertCount;
        if (s_vertices.size() < size_t(nv) * 3) s_vertices.resize(size_t(nv) * 3);
        double* vertices = s_vertices.data();
        for (int i = 0; i < nv; i++) {
            const int start = polyVertices[i] * 3;
            vertices[i * 3] = tile.vertices[size_t(start)];
            vertices[i * 3 + 1] = tile.vertices[size_t(start + 1)];
            vertices[i * 3 + 2] = tile.vertices[size_t(start + 2)];
        }

        // cast ray against current polygon
        geometry::intersectSegmentPoly2D(intersectResult, startPosition, endPosition, nv, vertices);
        if (!intersectResult.intersects) {
            // could not hit the polygon, keep the old t and report hit
            return result;
        }

        result.hitEdgeIndex = intersectResult.segMax;

        // keep track of furthest t so far
        if (intersectResult.tmax > result.t) result.t = intersectResult.tmax;

        // add polygon to visited
        result.path.push_back(curRef);

        // ray end is completely inside the polygon
        if (intersectResult.segMax == -1) {
            result.t = MAX_VALUE;

            if (calculateCosts) {
                // add cost to end position
                result.pathCost += filter.getCost(curPos, endPosition, navMesh, prevRefTracking, curRef, INVALID_NODE_REF);
            }

            return result;
        }

        // follow neighbors
        bool hasNextRef = false;
        NodeRef nextRef = INVALID_NODE_REF;

        const NavMeshNode& curNode = *getNodeByRef(navMesh, curRef);

        for (const int32_t linkIndex : curNode.links) {
            const NavMeshLink& link = navMesh.links[size_t(linkIndex)];

            // find link which contains this edge
            if (link.edge != intersectResult.segMax) continue;

            // skip off-mesh connections
            if (getNodeRefType(link.toNodeRef) == NodeType::OFFMESH) continue;

            // get pointer to the next polygon
            const TileAndPoly nextTileAndPolyResult = getTileAndPolyByRef(link.toNodeRef, navMesh);
            if (!nextTileAndPolyResult.success) continue;

            // skip links based on filter
            if (!filter.passFilter(link.toNodeRef, navMesh)) continue;

            // if the link is internal, just return the ref
            if (link.side == 0xff) {
                nextRef = link.toNodeRef;
                hasNextRef = true;
                break;
            }

            // if the link is at tile boundary, check if the link spans the whole edge
            if (link.bmin == 0 && link.bmax == 255) {
                nextRef = link.toNodeRef;
                hasNextRef = true;
                break;
            }

            // check for partial edge links
            const int v0 = polyVertices[link.edge];
            const int v1 = polyVertices[(link.edge + 1) % nv];
            Vec3 left, right;
            vec3::fromBuffer(left, tile.vertices.data(), v0 * 3);
            vec3::fromBuffer(right, tile.vertices.data(), v1 * 3);

            // check that the intersection lies inside the link portal
            if (link.side == 0 || link.side == 4) {
                // calculate link size
                const double s = 1.0 / 255.0;
                double lmin = left[2] + (right[2] - left[2]) * (link.bmin * s);
                double lmax = left[2] + (right[2] - left[2]) * (link.bmax * s);
                if (lmin > lmax) std::swap(lmin, lmax);

                // find Z intersection
                const double z = startPosition[2] + (endPosition[2] - startPosition[2]) * intersectResult.tmax;
                if (z >= lmin && z <= lmax) {
                    nextRef = link.toNodeRef;
                    hasNextRef = true;
                    break;
                }
            } else if (link.side == 2 || link.side == 6) {
                // calculate link size
                const double s = 1.0 / 255.0;
                double lmin = left[0] + (right[0] - left[0]) * (link.bmin * s);
                double lmax = left[0] + (right[0] - left[0]) * (link.bmax * s);
                if (lmin > lmax) std::swap(lmin, lmax);

                // find X intersection
                const double x = startPosition[0] + (endPosition[0] - startPosition[0]) * intersectResult.tmax;
                if (x >= lmin && x <= lmax) {
                    nextRef = link.toNodeRef;
                    hasNextRef = true;
                    break;
                }
            }
        }

        if (!hasNextRef) {
            // no neighbor, we hit a wall

            // calculate hit normal
            if (intersectResult.segMax >= 0) {
                const int a = intersectResult.segMax;
                const int b = intersectResult.segMax + 1 < nv ? intersectResult.segMax + 1 : 0;
                Vec3 va, vb;
                vec3::fromBuffer(va, vertices, a * 3);
                vec3::fromBuffer(vb, vertices, b * 3);
                const double dx = vb[0] - va[0];
                const double dz = vb[2] - va[2];
                result.hitNormal[0] = dz;
                result.hitNormal[1] = 0;
                result.hitNormal[2] = -dx;
                vec3::normalize(result.hitNormal, result.hitNormal);
            }

            if (calculateCosts) {
                // add cost to hit point
                lastPos = curPos;
                vec3::scaleAndAdd(curPos, startPosition, dir, result.t);
                result.pathCost += filter.getCost(lastPos, curPos, navMesh, prevRefTracking, curRef, INVALID_NODE_REF);
            }

            return result;
        }

        // calculate cost along the path
        if (calculateCosts) {
            // update curPos to the hit point on this polygon's edge
            lastPos = curPos;
            vec3::scaleAndAdd(curPos, startPosition, dir, result.t);

            // calculate height at the hit point by lerping vertices of the hit edge
            const int e0 = polyVertices[intersectResult.segMax];
            const int e1 = polyVertices[(intersectResult.segMax + 1) % nv];

            const int e1Offset = e1 * 3;
            const int e0Offset = e0 * 3;

            Vec3 e1Vec, e0Vec, eDir, diff;
            vec3::fromBuffer(e1Vec, tile.vertices.data(), e1Offset);
            vec3::fromBuffer(e0Vec, tile.vertices.data(), e0Offset);

            vec3::subtract(eDir, e1Vec, e0Vec);

            vec3::subtract(diff, curPos, e0Vec);

            // use squared comparison to determine which component to use
            const double s = eDir[0] * eDir[0] > eDir[2] * eDir[2] ? diff[0] / eDir[0] : diff[2] / eDir[2];

            curPos[1] = e0Vec[1] + eDir[1] * s;

            // accumulate cost
            result.pathCost += filter.getCost(lastPos, curPos, navMesh, prevRefTracking, curRef, nextRef);
        }

        // no hit, advance to neighbor polygon
        prevRefTracking = curRef;
        curRef = nextRef;
    }

    return result;
}

} // namespace

RaycastResult& raycast(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition, const Vec3& endPosition,
                       const QueryFilter& filter, RaycastResult& result) {
    return raycastBase(navMesh, startNodeRef, startPosition, endPosition, filter, false, INVALID_NODE_REF, result);
}

RaycastResult& raycastWithCosts(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& startPosition, const Vec3& endPosition,
                                const QueryFilter& filter, NodeRef prevRef, RaycastResult& result) {
    return raycastBase(navMesh, startNodeRef, startPosition, endPosition, filter, true, prevRef, result);
}

} // namespace navcat
