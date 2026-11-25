#include "navcat/geometry.h"
#include "navcat/query.h"

namespace navcat {

namespace {

using Interval = PolyWallSegmentsResult::Interval;

// Helper to insert an interval into the active prefix of a reusable sorted array.
int insertInterval(std::vector<Interval>& intervals, int intervalCount, double tmin, double tmax, NodeRef nodeRef) {
    // find insertion point
    int idx = 0;
    while (idx < intervalCount && tmax > intervals[size_t(idx)].tmin) idx++;

    if (intervals.size() <= size_t(intervalCount)) intervals.resize(size_t(intervalCount) + 1);
    for (int i = intervalCount; i > idx; i--) intervals[size_t(i)] = intervals[size_t(i - 1)];
    intervals[size_t(idx)] = {nodeRef, tmin, tmax};
    return intervalCount + 1;
}

/** parentNodeRef is INVALID_NODE_REF when there is no parent */
int32_t addReusableSearchNode(SearchNodePool& nodes, NodeRef nodeRef, NodeRef parentNodeRef, const Vec3& position) {
    SearchNode node;
    node.cost = 0;
    node.total = 0;
    node.parentNodeRef = parentNodeRef;
    node.parentState = parentNodeRef == INVALID_NODE_REF ? -1 : 0;
    node.nodeRef = nodeRef;
    node.state = 0;
    node.flags = NODE_FLAG_CLOSED;
    node.position = position;

    return nodes.add(node);
}

/**
 * Collects the XZ vertices of a poly into a flat [x,z,...] buffer, returning the vertex count.
 * Only XZ is collected because all overlap tests in this module are 2D projections.
 */
int collectPolyVerticesXZ(std::vector<double>& verticesOut, const NavMeshTile& tile, const NavMeshPoly& poly) {
    const int vertexCount = poly.vertCount;
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    if (verticesOut.size() < size_t(vertexCount) * 2) verticesOut.resize(size_t(vertexCount) * 2);
    for (int k = 0; k < vertexCount; k++) {
        const int start = polyVertices[k] * 3;
        verticesOut[size_t(k) * 2] = tile.vertices[size_t(start)];
        verticesOut[size_t(k) * 2 + 1] = tile.vertices[size_t(start + 2)];
    }
    return vertexCount;
}

void appendInterpolatedSegment(std::vector<double>& segmentVerts, const std::vector<double>& vertices, int startOffset,
                               int endOffset, double tmin, double tmax) {
    const double startX = vertices[size_t(startOffset)];
    const double startY = vertices[size_t(startOffset + 1)];
    const double startZ = vertices[size_t(startOffset + 2)];
    const double deltaX = vertices[size_t(endOffset)] - startX;
    const double deltaY = vertices[size_t(endOffset + 1)] - startY;
    const double deltaZ = vertices[size_t(endOffset + 2)] - startZ;
    segmentVerts.push_back(startX + deltaX * tmin);
    segmentVerts.push_back(startY + deltaY * tmin);
    segmentVerts.push_back(startZ + deltaZ * tmin);
    segmentVerts.push_back(startX + deltaX * tmax);
    segmentVerts.push_back(startY + deltaY * tmax);
    segmentVerts.push_back(startZ + deltaZ * tmax);
}

} // namespace

FindLocalNeighbourhoodResult& findLocalNeighbourhood(const NavMesh& navMesh, NodeRef startNodeRef, const Vec3& position,
                                                     double radius, const QueryFilter& filter,
                                                     FindLocalNeighbourhoodResult& out) {
    static std::vector<double> s_polyVerticesA;
    static std::vector<double> s_polyVerticesB;

    SearchNodePool& nodes = out.searchNodes;
    std::vector<int32_t>& stack = out.stack;

    nodes.clear();
    out.success = false;
    out.nodeRefs.clear();
    stack.clear();

    // validate input
    if (!isValidNodeRef(navMesh, startNodeRef) || !vec3::finite(position) || radius < 0 || !js::isFinite(radius) ||
        !filter.passFilter(startNodeRef, navMesh)) {
        return out;
    }

    // initialize start node
    const int32_t startNode = addReusableSearchNode(nodes, startNodeRef, INVALID_NODE_REF, position);
    stack.push_back(startNode);

    const double radiusSqr = radius * radius;

    // add start polygon to results
    out.nodeRefs.push_back(startNodeRef);

    Vec3 va, vb;
    geometry::DistancePtSegSqr2dResult distResult;

    for (size_t stackIndex = 0; stackIndex < stack.size(); stackIndex++) {
        const NodeRef curRef = nodes[stack[stackIndex]].nodeRef;

        // get current poly and tile
        const TileAndPoly curTileAndPoly = getTileAndPolyByRef(curRef, navMesh);
        if (!curTileAndPoly.success) continue;

        // iterate through all links
        const NavMeshNode& node = *getNodeByRef(navMesh, curRef);
        std::vector<NodeRef>& nodeRefs = out.nodeRefs;
        const size_t nodeRefCount = nodeRefs.size();

        for (const int32_t linkIndex : node.links) {
            // note: 0 is a valid node ref, only INVALID_NODE_REF marks a missing neighbour
            if (linkIndex < 0 || size_t(linkIndex) >= navMesh.links.size()) continue;
            const NavMeshLink& link = navMesh.links[size_t(linkIndex)];
            if (link.toNodeRef == INVALID_NODE_REF) continue;

            const NodeRef neighbourRef = link.toNodeRef;

            // skip off-mesh connections before any lookup work
            if (getNodeRefType(neighbourRef) == NodeType::OFFMESH) continue;

            // skip if already visited
            const int32_t existingNode = nodes.find(neighbourRef, 0);
            if (existingNode != -1 && (nodes[existingNode].flags & NODE_FLAG_CLOSED)) continue;

            // get neighbour poly and tile
            const TileAndPoly neighbourTileAndPoly = getTileAndPolyByRef(neighbourRef, navMesh);
            if (!neighbourTileAndPoly.success) continue;

            // apply filter
            if (!filter.passFilter(neighbourRef, navMesh)) continue;

            // find edge and calc distance to the edge
            if (!getPortalPoints(navMesh, curRef, neighbourRef, va, vb)) continue;

            // if the circle is not touching the next polygon, skip it
            geometry::distancePtSegSqr2d(distResult, position, va, vb);
            if (distResult.distSqr > radiusSqr) continue;

            // mark node visited before overlap test
            const int32_t neighbourNode = addReusableSearchNode(nodes, neighbourRef, curRef, position);

            // check that the polygon does not collide with existing polygons
            // collect vertices of the neighbour poly (flat XZ layout)
            const int npa = collectPolyVerticesXZ(s_polyVerticesA, *neighbourTileAndPoly.tile, *neighbourTileAndPoly.poly);

            bool overlap = false;
            for (size_t j = 0; j < nodeRefCount; ++j) {
                const NodeRef pastRef = nodeRefs[j];

                // connected polys do not overlap - node (curRef) is already
                // resolved above, scan its link indices directly
                bool connected = false;
                for (const int32_t pastLinkIndex : node.links) {
                    if (pastLinkIndex >= 0 && size_t(pastLinkIndex) < navMesh.links.size() &&
                        navMesh.links[size_t(pastLinkIndex)].toNodeRef == pastRef) {
                        connected = true;
                        break;
                    }
                }
                if (connected) continue;

                // potentially overlapping - get vertices and test overlap
                const TileAndPoly pastTileAndPoly = getTileAndPolyByRef(pastRef, navMesh);
                if (!pastTileAndPoly.success) continue;

                const int npb = collectPolyVerticesXZ(s_polyVerticesB, *pastTileAndPoly.tile, *pastTileAndPoly.poly);

                if (geometry::overlapPolyPoly2DFlatXZ(s_polyVerticesA.data(), npa, s_polyVerticesB.data(), npb)) {
                    overlap = true;
                    break;
                }
            }

            if (overlap) continue;

            // this poly is fine, store and advance to the poly
            out.nodeRefs.push_back(neighbourRef);

            // add to stack for further exploration
            stack.push_back(neighbourNode);
        }
    }

    out.success = true;
    stack.clear();

    return out;
}

PolyWallSegmentsResult& getPolyWallSegments(const NavMesh& navMesh, NodeRef nodeRef, const QueryFilter& filter,
                                            bool includePortals, PolyWallSegmentsResult& out) {
    out.success = false;
    out.segmentVerts.clear();
    out.segmentRefs.clear();

    // validate input
    const TileAndPoly tileAndPoly = getTileAndPolyByRef(nodeRef, navMesh);
    if (!tileAndPoly.success) return out;

    const NavMeshTile& tile = *tileAndPoly.tile;
    const NavMeshPoly& poly = *tileAndPoly.poly;
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    const int32_t* polyNeis = tile.polyNeisOf(poly);
    std::vector<double>& segmentVerts = out.segmentVerts;
    std::vector<NodeRef>& segmentRefs = out.segmentRefs;
    std::vector<Interval>& intervals = out.intervals;

    // process each edge of the polygon
    const int nv = poly.vertCount;
    for (int i = 0, j = nv - 1; i < nv; j = i++) {
        int intervalCount = 0;

        // check if this edge has external links (tile boundary)
        if (polyNeis[j] & POLY_NEIS_FLAG_EXT_LINK) {
            // tile border - find all links for this edge
            const NavMeshNode& node = *getNodeByRef(navMesh, nodeRef);

            for (const int32_t linkIndex : node.links) {
                if (linkIndex < 0 || size_t(linkIndex) >= navMesh.links.size()) continue;
                const NavMeshLink& link = navMesh.links[size_t(linkIndex)];
                if (link.edge != j) continue;

                if (link.toNodeRef != INVALID_NODE_REF) {
                    const TileAndPoly neighbourTileAndPoly = getTileAndPolyByRef(link.toNodeRef, navMesh);
                    if (neighbourTileAndPoly.success) {
                        if (filter.passFilter(link.toNodeRef, navMesh)) {
                            intervalCount = insertInterval(intervals, intervalCount, link.bmin, link.bmax, link.toNodeRef);
                        }
                    }
                }
            }
        } else {
            // internal edge, INVALID_NODE_REF if there is no neighbour
            NodeRef neiRef = INVALID_NODE_REF;
            if (polyNeis[j]) {
                const int idx = polyNeis[j] - 1;
                // an out of range neighbour index is treated as a wall
                if (idx >= 0 && size_t(idx) < tile.polyNodes.size()) neiRef = getNodeByTileAndPoly(navMesh, tile, idx).ref;

                // check if neighbor passes filter
                const TileAndPoly neighbourTileAndPoly = getTileAndPolyByRef(neiRef, navMesh);
                if (neighbourTileAndPoly.success) {
                    if (!filter.passFilter(neiRef, navMesh)) neiRef = INVALID_NODE_REF;
                }
            }

            // If the edge leads to another polygon and portals are not stored, skip.
            if (neiRef != INVALID_NODE_REF && !includePortals) continue;

            // add the full edge as a segment
            const int startOffset = polyVertices[j] * 3;
            const int endOffset = polyVertices[i] * 3;
            segmentVerts.push_back(tile.vertices[size_t(startOffset)]);
            segmentVerts.push_back(tile.vertices[size_t(startOffset + 1)]);
            segmentVerts.push_back(tile.vertices[size_t(startOffset + 2)]);
            segmentVerts.push_back(tile.vertices[size_t(endOffset)]);
            segmentVerts.push_back(tile.vertices[size_t(endOffset + 1)]);
            segmentVerts.push_back(tile.vertices[size_t(endOffset + 2)]);
            segmentRefs.push_back(neiRef);
            continue;
        }

        // add sentinels for interval processing
        intervalCount = insertInterval(intervals, intervalCount, -1, 0, INVALID_NODE_REF);
        intervalCount = insertInterval(intervals, intervalCount, 255, 256, INVALID_NODE_REF);

        // store segments based on intervals
        const int startOffset = polyVertices[j] * 3;
        const int endOffset = polyVertices[i] * 3;

        for (int k = 1; k < intervalCount; ++k) {
            // portal segment
            if (includePortals && intervals[size_t(k)].nodeRef != INVALID_NODE_REF) {
                const double tmin = intervals[size_t(k)].tmin / 255.0;
                const double tmax = intervals[size_t(k)].tmax / 255.0;

                appendInterpolatedSegment(segmentVerts, tile.vertices, startOffset, endOffset, tmin, tmax);
                segmentRefs.push_back(intervals[size_t(k)].nodeRef);
            }

            // wall segment
            const double imin = intervals[size_t(k - 1)].tmax;
            const double imax = intervals[size_t(k)].tmin;
            if (imin != imax) {
                const double tmin = imin / 255.0;
                const double tmax = imax / 255.0;

                appendInterpolatedSegment(segmentVerts, tile.vertices, startOffset, endOffset, tmin, tmax);
                segmentRefs.push_back(INVALID_NODE_REF);
            }
        }
    }

    out.success = true;

    return out;
}

} // namespace navcat
