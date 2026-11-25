#include "navcat/geometry.h"
#include "navcat/query.h"

namespace navcat {

namespace {

namespace AppendVertexStatus {
constexpr uint32_t SUCCESS = 1 << 0;
constexpr uint32_t MAX_POINTS_REACHED = 1 << 1;
constexpr uint32_t IN_PROGRESS = 1 << 2;
} // namespace AppendVertexStatus

constexpr uint32_t ANY_CROSSINGS = FindStraightPathOptions::AREA_CROSSINGS | FindStraightPathOptions::ALL_CROSSINGS;

/** maxPoints < 0 means unlimited */
uint32_t appendVertex(const Vec3& positionIn, NodeRef nodeRef, uint32_t flags, std::vector<StraightPathPoint>& outPoints,
                      NodeType nodeType, int maxPoints) {
    // copied: the caller may pass a point of outPoints, which push_back can move
    const Vec3 position = positionIn;

    if (!outPoints.empty() && vec3::equals(outPoints.back().position, position)) {
        const NodeType prevType = outPoints.back().type;

        // only update if both points are regular polygon nodes
        // off-mesh connections should always be distinct waypoints
        if (prevType == NodeType::POLY && nodeType == NodeType::POLY) {
            // the vertices are equal, update
            outPoints.back().nodeRef = nodeRef;
            outPoints.back().type = nodeType;

            return AppendVertexStatus::IN_PROGRESS;
        }

        // for off-mesh connections or mixed types, fall through to append a new point
    }

    // append new vertex
    StraightPathPoint point;
    point.position = position;
    point.type = nodeType;
    point.nodeRef = nodeRef;
    point.flags = flags;
    outPoints.push_back(point);

    // if there is no space to append more vertices, return
    if (maxPoints >= 0 && int(outPoints.size()) >= maxPoints) {
        return AppendVertexStatus::SUCCESS | AppendVertexStatus::MAX_POINTS_REACHED;
    }

    // if reached end of path, return
    if (flags & StraightPathPointFlags::END) return AppendVertexStatus::SUCCESS;

    // else, continue appending points
    return AppendVertexStatus::IN_PROGRESS;
}

uint32_t appendPortals(const NavMesh& navMesh, int startIdx, int endIdx, const Vec3& endPosition, const NodeRef* path,
                       std::vector<StraightPathPoint>& outPoints, uint32_t options, int maxPoints) {
    Vec3 left, right, point;
    geometry::IntersectSegSeg2DResult intersectResult;

    // appendVertex never modifies the last point's position, so a copy taken here stays valid
    const Vec3 startPos = outPoints.back().position;

    for (int i = startIdx; i < endIdx; i++) {
        const NodeRef from = path[i];
        const NodeRef to = path[i + 1];

        // skip intersection if only area crossings requested and areas equal.
        if (options & FindStraightPathOptions::AREA_CROSSINGS) {
            const NavMeshNode* a = getNodeByRef(navMesh, from);
            const NavMeshNode* b = getNodeByRef(navMesh, to);

            if (a && b && a->area == b->area) continue;
        }

        // calculate portal
        if (!getPortalPoints(navMesh, from, to, left, right)) break;

        // append intersection
        geometry::intersectSegSeg2D(intersectResult, startPos, endPosition, left, right);

        if (!intersectResult.hit) continue;

        vec3::lerp(point, left, right, intersectResult.t);

        const NodeType toType = getNodeRefType(to);

        const uint32_t stat = appendVertex(point, to, 0, outPoints, toType, maxPoints);

        if (stat != AppendVertexStatus::IN_PROGRESS) return stat;
    }

    return AppendVertexStatus::IN_PROGRESS;
}

FindStraightPathResult& makeFindStraightPathResult(uint32_t flags, FindStraightPathResult& result) {
    result.flags = flags;
    result.success = (flags & FindStraightPathResultFlags::SUCCESS) != 0;
    return result;
}

/** flags for a status returned by appendVertex / appendPortals that ended the path */
uint32_t stoppedFlags(uint32_t status, bool partial) {
    uint32_t flags = FindStraightPathResultFlags::SUCCESS;
    if (partial) flags |= FindStraightPathResultFlags::PARTIAL_PATH;
    if (status & AppendVertexStatus::MAX_POINTS_REACHED) flags |= FindStraightPathResultFlags::MAX_POINTS_REACHED;
    return flags;
}

} // namespace

FindStraightPathResult& findStraightPath(const NavMesh& navMesh, const Vec3& startIn, const Vec3& endIn,
                                         const NodeRef* pathNodeRefs, int pathCount, int maxPoints, uint32_t straightPathOptions,
                                         FindStraightPathResult& result) {
    using namespace FindStraightPathResultFlags;

    // copied: start / end may point into a previous result
    const Vec3 start = startIn;
    const Vec3 end = endIn;

    std::vector<StraightPathPoint>& path = result.path;
    path.clear();

    if (!vec3::finite(start) || !vec3::finite(end) || pathCount <= 0) {
        return makeFindStraightPathResult(NONE | INVALID_INPUT, result);
    }

    // clamp start & end to poly boundaries
    Vec3 closestStartPos;
    if (!getClosestPointOnPolyBoundary(closestStartPos, navMesh, pathNodeRefs[0], start)) {
        return makeFindStraightPathResult(NONE | INVALID_INPUT, result);
    }

    Vec3 closestEndPos;
    if (!getClosestPointOnPolyBoundary(closestEndPos, navMesh, pathNodeRefs[pathCount - 1], end)) {
        return makeFindStraightPathResult(NONE | INVALID_INPUT, result);
    }

    // add start point
    const uint32_t startAppendStatus = appendVertex(closestStartPos, pathNodeRefs[0], StraightPathPointFlags::START, path,
                                                    getNodeRefType(pathNodeRefs[0]), maxPoints);

    if (startAppendStatus != AppendVertexStatus::IN_PROGRESS) {
        // if we hit max points on the first vertex, it's a degenerate case
        return makeFindStraightPathResult(stoppedFlags(startAppendStatus, true), result);
    }

    Vec3 portalApex, portalLeft, portalRight, left, right;
    geometry::DistancePtSegSqr2dResult distResult;

    const int pathSize = pathCount;

    if (pathSize > 1) {
        portalApex = closestStartPos;
        portalLeft = portalApex;
        portalRight = portalApex;

        int apexIndex = 0;
        int leftIndex = 0;
        int rightIndex = 0;

        // INVALID_NODE_REF for null
        NodeRef leftNodeRef = pathNodeRefs[0];
        NodeRef rightNodeRef = pathNodeRefs[0];
        NodeType leftNodeType = NodeType::POLY;
        NodeType rightNodeType = NodeType::POLY;

        for (int i = 0; i < pathSize; ++i) {
            NodeType toType = NodeType::POLY;

            if (i + 1 < pathSize) {
                const NodeRef toRef = pathNodeRefs[i + 1];
                toType = getNodeRefType(toRef);

                // next portal
                if (!getPortalPoints(navMesh, pathNodeRefs[i], toRef, left, right)) {
                    // failed to get portal points, clamp end to current poly and return partial
                    Vec3 endClamp{0, 0, 0};

                    // this should only happen when the first polygon is invalid.
                    if (!getClosestPointOnPolyBoundary(endClamp, navMesh, pathNodeRefs[i], end)) {
                        return makeFindStraightPathResult(NONE | INVALID_INPUT, result);
                    }

                    // append portals along the current straight path segment.
                    if (straightPathOptions & ANY_CROSSINGS) {
                        // ignore status return value as we're just about to return
                        appendPortals(navMesh, apexIndex, i, endClamp, pathNodeRefs, path, straightPathOptions, maxPoints);
                    }

                    const NodeType nodeType = getNodeRefType(pathNodeRefs[i]);

                    // ignore status return value as we're just about to return
                    appendVertex(endClamp, pathNodeRefs[i], 0, path, nodeType, maxPoints);

                    return makeFindStraightPathResult(SUCCESS | PARTIAL_PATH, result);
                }

                if (i == 0 && toType == NodeType::POLY) {
                    // if starting really close to the portal, advance
                    geometry::distancePtSegSqr2d(distResult, portalApex, left, right);
                    if (distResult.distSqr < 1e-6) continue;
                }

                // off-mesh connections are not supported. They would only appear as OFFMESH refs in the
                // path, and getPortalPoints fails for those above, so toType is always POLY here.
            } else {
                // end of path
                left = closestEndPos;
                right = closestEndPos;
                toType = NodeType::POLY;
            }

            // right vertex
            if (geometry::triArea2D(portalApex, portalRight, right) <= 0.0) {
                if (vec3::equals(portalApex, portalRight) || geometry::triArea2D(portalApex, portalLeft, right) > 0.0) {
                    portalRight = right;
                    rightNodeRef = i + 1 < pathSize ? pathNodeRefs[i + 1] : INVALID_NODE_REF;
                    rightNodeType = toType;
                    rightIndex = i;
                } else {
                    // append portals along current straight segment
                    if (straightPathOptions & ANY_CROSSINGS) {
                        const uint32_t appendStatus = appendPortals(navMesh, apexIndex, leftIndex, portalLeft, pathNodeRefs, path,
                                                                    straightPathOptions, maxPoints);
                        if (appendStatus != AppendVertexStatus::IN_PROGRESS) {
                            return makeFindStraightPathResult(stoppedFlags(appendStatus, true), result);
                        }
                    }

                    portalApex = portalLeft;
                    apexIndex = leftIndex;

                    uint32_t pointFlags = 0;
                    if (leftNodeRef == INVALID_NODE_REF) pointFlags = StraightPathPointFlags::END;
                    // note: leftNodeType can never be OFFMESH here because off-mesh connections are handled explicitly above

                    // append or update vertex
                    const uint32_t appendStatus =
                        appendVertex(portalApex, leftNodeRef, pointFlags, path,
                                     leftNodeRef != INVALID_NODE_REF ? leftNodeType : NodeType::POLY, maxPoints);

                    if (appendStatus != AppendVertexStatus::IN_PROGRESS) {
                        return makeFindStraightPathResult(stoppedFlags(appendStatus, false), result);
                    }

                    portalLeft = portalApex;
                    portalRight = portalApex;
                    leftIndex = apexIndex;
                    rightIndex = apexIndex;

                    // restart
                    i = apexIndex;

                    continue;
                }
            }

            // left vertex
            if (geometry::triArea2D(portalApex, portalLeft, left) >= 0.0) {
                if (vec3::equals(portalApex, portalLeft) || geometry::triArea2D(portalApex, portalRight, left) < 0.0) {
                    portalLeft = left;
                    leftNodeRef = i + 1 < pathSize ? pathNodeRefs[i + 1] : INVALID_NODE_REF;
                    leftNodeType = toType;
                    leftIndex = i;
                } else {
                    // append portals along current straight segment
                    if (straightPathOptions & ANY_CROSSINGS) {
                        const uint32_t appendStatus = appendPortals(navMesh, apexIndex, rightIndex, portalRight, pathNodeRefs,
                                                                    path, straightPathOptions, maxPoints);

                        if (appendStatus != AppendVertexStatus::IN_PROGRESS) {
                            return makeFindStraightPathResult(stoppedFlags(appendStatus, true), result);
                        }
                    }

                    portalApex = portalRight;
                    apexIndex = rightIndex;

                    uint32_t pointFlags = 0;
                    if (rightNodeRef == INVALID_NODE_REF) pointFlags = StraightPathPointFlags::END;
                    // note: rightNodeType can never be OFFMESH here because off-mesh connections are handled explicitly above

                    // add/update vertex
                    const uint32_t appendStatus =
                        appendVertex(portalApex, rightNodeRef, pointFlags, path,
                                     rightNodeRef != INVALID_NODE_REF ? rightNodeType : NodeType::POLY, maxPoints);

                    if (appendStatus != AppendVertexStatus::IN_PROGRESS) {
                        return makeFindStraightPathResult(stoppedFlags(appendStatus, false), result);
                    }

                    portalLeft = portalApex;
                    portalRight = portalApex;
                    leftIndex = apexIndex;
                    rightIndex = apexIndex;

                    // restart
                    i = apexIndex;

                    continue;
                }
            }
        }

        // append portals along the current straight path segment
        if (straightPathOptions & ANY_CROSSINGS) {
            const uint32_t appendStatus = appendPortals(navMesh, apexIndex, pathSize - 1, closestEndPos, pathNodeRefs, path,
                                                        straightPathOptions, maxPoints);
            if (appendStatus != AppendVertexStatus::IN_PROGRESS) {
                return makeFindStraightPathResult(stoppedFlags(appendStatus, true), result);
            }
        }
    }

    // append end point
    // attach the last poly ref if available for the end point for easier identification
    const NodeRef endRef = pathNodeRefs[pathCount - 1];
    const uint32_t endAppendStatus =
        appendVertex(closestEndPos, endRef, StraightPathPointFlags::END, path, NodeType::POLY, maxPoints);

    return makeFindStraightPathResult(stoppedFlags(endAppendStatus, false), result);
}

} // namespace navcat
