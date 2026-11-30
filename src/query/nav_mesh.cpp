#include <algorithm>

#include "navcat/geometry.h"
#include "navcat/nav_mesh.h"

namespace navcat {

namespace {

NavMeshTile* getMutableTile(NavMesh& navMesh, int32_t tileId) {
    return tileId >= 0 && size_t(tileId) < navMesh.tiles.size() ? navMesh.tiles[size_t(tileId)].get() : nullptr;
}

const std::vector<int32_t>* getNeighbourTilesAt(const NavMesh& navMesh, int x, int y, int side) {
    int nx = x;
    int ny = y;

    switch (side) {
    case 0:
        nx++;
        break;
    case 1:
        nx++;
        ny++;
        break;
    case 2:
        ny++;
        break;
    case 3:
        nx--;
        ny++;
        break;
    case 4:
        nx--;
        break;
    case 5:
        nx--;
        ny--;
        break;
    case 6:
        ny--;
        break;
    case 7:
        nx++;
        ny--;
        break;
    }

    return getTileIdsAt(navMesh, nx, ny);
}

/**
 * Gets the height at a position inside a polygon using the detail mesh.
 * Assumes the position is already known to be inside the polygon (in XZ).
 * Falls back to closest point on detail edges if triangle checks fail.
 */
double getDetailMeshHeight(const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex, const Vec3& pos) {
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    const int nv = poly.vertCount;

    // use detail mesh if available for more accurate height
    if (polyIndex >= 0 && size_t(polyIndex) < tile.detailMeshes.size()) {
        const NavMeshPolyDetail& detailMesh = tile.detailMeshes[size_t(polyIndex)];
        Vec3 v[3];

        for (int j = 0; j < detailMesh.trianglesCount; ++j) {
            const int t = (detailMesh.trianglesBase + j) * 4;
            const int32_t* detailTriangles = tile.detailTriangles.data();

            // get triangle vertices
            for (int k = 0; k < 3; ++k) {
                const int vertIndex = detailTriangles[t + k];
                if (vertIndex < nv) {
                    // use polygon vertex
                    const int polyVertIndex = polyVertices[vertIndex] * 3;
                    v[k][0] = tile.vertices[size_t(polyVertIndex + 0)];
                    v[k][1] = tile.vertices[size_t(polyVertIndex + 1)];
                    v[k][2] = tile.vertices[size_t(polyVertIndex + 2)];
                } else {
                    // use detail vertices
                    const int detailVertIndex = (detailMesh.verticesBase + (vertIndex - nv)) * 3;
                    v[k][0] = tile.detailVertices[size_t(detailVertIndex + 0)];
                    v[k][1] = tile.detailVertices[size_t(detailVertIndex + 1)];
                    v[k][2] = tile.detailVertices[size_t(detailVertIndex + 2)];
                }
            }

            const double height = geometry::closestHeightPointTriangle(pos, v[0], v[1], v[2]);

            if (!std::isnan(height)) return height;
        }
    }

    // if all triangle checks failed above (can happen with degenerate triangles
    // or larger floating point values) the point is on an edge, so just select
    // closest.
    // this should almost never happen so the extra iteration here is ok.
    Vec3 closest{0, 0, 0};
    getClosestPointOnDetailEdges(closest, tile, poly, polyIndex, pos, false);
    return closest[1];
}

/** Get flags for edge in detail triangle. */
inline int getDetailTriEdgeFlags(int triFlags, int edgeIndex) { return (triFlags >> (edgeIndex * 2)) & 0x3; }

/* ------------------------------------------------- node and link pools */

int32_t allocateNode(NavMesh& navMesh) {
    const int32_t nodeIndex = navMesh.nodeIndexPool.request();

    if (size_t(nodeIndex) >= navMesh.nodes.size()) {
        navMesh.nodes.resize(size_t(nodeIndex) + 1);
        NavMeshNode& node = navMesh.nodes[size_t(nodeIndex)];
        node.allocated = true;
        node.index = nodeIndex;
        node.ref = 0;
        node.area = 0;
        node.flags = 0;
        node.links.clear();
        node.type = NodeType::POLY;
        node.tileId = -1;
        node.polyIndex = -1;
        node.offMeshConnectionId = -1;
    }

    navMesh.nodes[size_t(nodeIndex)].allocated = true;

    return nodeIndex;
}

void releaseNode(NavMesh& navMesh, int32_t index) {
    NavMeshNode& node = navMesh.nodes[size_t(index)];

    node.allocated = false;
    node.links.clear();
    node.ref = 0;
    node.type = NodeType::POLY;
    node.area = -1;
    node.flags = 0xffffffffu;
    node.tileId = -1;
    node.polyIndex = -1;
    node.offMeshConnectionId = -1;

    navMesh.nodeIndexPool.release(index);
}

/** Allocates a link and returns it's index */
int32_t allocateLink(NavMesh& navMesh) {
    const int32_t linkIndex = navMesh.linkIndexPool.request();

    if (size_t(linkIndex) >= navMesh.links.size()) {
        navMesh.links.resize(size_t(linkIndex) + 1);
        NavMeshLink& link = navMesh.links[size_t(linkIndex)];
        link.allocated = true;
        link.index = linkIndex;
        link.fromNodeIndex = -1;
        link.fromNodeRef = INVALID_NODE_REF;
        link.toNodeIndex = -1;
        link.toNodeRef = INVALID_NODE_REF;
        link.edge = 0;
        link.side = 0;
        link.bmin = 0;
        link.bmax = 0;
    }

    navMesh.links[size_t(linkIndex)].allocated = true;

    return linkIndex;
}

void releaseLink(NavMesh& navMesh, int32_t index) {
    NavMeshLink& link = navMesh.links[size_t(index)];

    link.allocated = false;
    link.fromNodeIndex = -1;
    link.fromNodeRef = INVALID_NODE_REF;
    link.toNodeIndex = -1;
    link.toNodeRef = INVALID_NODE_REF;
    link.edge = 0;
    link.side = 0;
    link.bmin = 0;
    link.bmax = 0;

    navMesh.linkIndexPool.release(index);
}

/* ------------------------------------------------------- tile linking */

void connectInternalLinks(NavMesh& navMesh, const NavMeshTile& tile) {
    // create links between polygons within the tile
    // based on the neighbor information stored in each polygon

    const int polyCount = int(tile.polys.size());

    for (int polyIndex = 0; polyIndex < polyCount; polyIndex++) {
        const NavMeshPoly& poly = tile.polys[size_t(polyIndex)];
        const int32_t* polyNeis = tile.polyNeisOf(poly);
        const int32_t nodeIndex = tile.polyNodes[size_t(polyIndex)];

        for (int edgeIndex = 0; edgeIndex < poly.vertCount; edgeIndex++) {
            const int32_t neiValue = polyNeis[edgeIndex];

            // skip external links and border edges
            if (neiValue == 0 || (neiValue & POLY_NEIS_FLAG_EXT_LINK)) continue;

            // internal connection - create link
            const int neighborPolyIndex = neiValue - 1; // convert back to 0-based indexing

            if (neighborPolyIndex >= 0 && neighborPolyIndex < polyCount) {
                const int32_t linkIndex = allocateLink(navMesh);

                const NavMeshNode& node = navMesh.nodes[size_t(nodeIndex)];
                const NavMeshNode& neighbourNode = getNodeByTileAndPoly(navMesh, tile, neighborPolyIndex);
                NavMeshLink& link = navMesh.links[size_t(linkIndex)];

                link.fromNodeIndex = node.index;
                link.fromNodeRef = node.ref;
                link.toNodeIndex = neighbourNode.index;
                link.toNodeRef = neighbourNode.ref;
                link.edge = edgeIndex; // edge index in current polygon
                link.side = 0xff;      // not a boundary link
                link.bmin = 0;         // not used for internal links
                link.bmax = 0;         // not used for internal links

                navMesh.nodes[size_t(nodeIndex)].links.push_back(linkIndex);
            }
        }
    }
}

inline int oppositeTile(int side) { return (side + 4) & 0x7; }

// Compute a scalar coordinate along the primary axis for the slab
inline double getSlabCoord(const Vec3& v, int side) {
    if (side == 0 || side == 4) return v[0]; // x portals measure by x
    if (side == 2 || side == 6) return v[2]; // z portals measure by z
    return 0;
}

// Calculate 2D endpoints (u,y) for edge segment projected onto the portal axis plane.
// For x-portals (side 0/4) we use u = z, for z-portals (2/6) u = x.
void calcSlabEndPoints(const Vec3& va, const Vec3& vb, Vec3& bmin, Vec3& bmax, int side) {
    if (side == 0 || side == 4) {
        if (va[2] < vb[2]) {
            bmin[0] = va[2];
            bmin[1] = va[1];
            bmax[0] = vb[2];
            bmax[1] = vb[1];
        } else {
            bmin[0] = vb[2];
            bmin[1] = vb[1];
            bmax[0] = va[2];
            bmax[1] = va[1];
        }
    } else if (side == 2 || side == 6) {
        if (va[0] < vb[0]) {
            bmin[0] = va[0];
            bmin[1] = va[1];
            bmax[0] = vb[0];
            bmax[1] = vb[1];
        } else {
            bmin[0] = vb[0];
            bmin[1] = vb[1];
            bmax[0] = va[0];
            bmax[1] = va[1];
        }
    }
}

// Overlap test of two edge slabs in (u,y) space, with tolerances px (horizontal pad) and py (vertical threshold)
bool overlapSlabs(const Vec3& amin, const Vec3& amax, const Vec3& bmin, const Vec3& bmax, double px, double py) {
    const double minx = js::max(amin[0] + px, bmin[0] + px);
    const double maxx = js::min(amax[0] - px, bmax[0] - px);
    if (minx > maxx) return false; // no horizontal overlap

    // Vertical overlap test via line interpolation along u
    const double ad = (amax[1] - amin[1]) / (amax[0] - amin[0]);
    const double ak = amin[1] - ad * amin[0];
    const double bd = (bmax[1] - bmin[1]) / (bmax[0] - bmin[0]);
    const double bk = bmin[1] - bd * bmin[0];
    const double aminy = ad * minx + ak;
    const double amaxy = ad * maxx + ak;
    const double bminy = bd * minx + bk;
    const double bmaxy = bd * maxx + bk;
    const double dmin = bminy - aminy;
    const double dmax = bmaxy - amaxy;
    if (dmin * dmax < 0) return true; // crossing
    const double thr = py * 2 * (py * 2);
    if (dmin * dmin <= thr || dmax * dmax <= thr) return true; // near endpoints
    return false;
}

// file scope so values persist across calls: calcSlabEndPoints leaves them untouched for diagonal sides
Vec3 s_amin{0, 0, 0};
Vec3 s_amax{0, 0, 0};
Vec3 s_bmin{0, 0, 0};
Vec3 s_bmax{0, 0, 0};

struct ConnectingPoly {
    NodeRef nodeRef;
    double umin;
    double umax;
};

/**
 * Find connecting external polys between edge va->vb in target tile on opposite side.
 * Writes { ref, umin, umax } describing overlapping intervals along the edge.
 */
void findConnectingPolys(const NavMesh& navMesh, const Vec3& va, const Vec3& vb, const NavMeshTile& target, int side,
                         std::vector<ConnectingPoly>& results) {
    results.clear();

    calcSlabEndPoints(va, vb, s_amin, s_amax, side); // store u,y
    const double apos = getSlabCoord(va, side);

    // iterate target polys & their boundary edges (those marked ext link in that direction)
    const int polyCount = int(target.polys.size());
    for (int i = 0; i < polyCount; i++) {
        const NavMeshPoly& poly = target.polys[size_t(i)];
        const int32_t* polyVertices = target.polyVertsOf(poly);
        const int32_t* polyNeis = target.polyNeisOf(poly);
        const int nv = poly.vertCount;
        for (int j = 0; j < nv; j++) {
            const int32_t nei = polyNeis[j];

            // not an external edge
            if ((nei & POLY_NEIS_FLAG_EXT_LINK) == 0) continue;

            const int dir = nei & POLY_NEIS_FLAG_EXT_LINK_DIR_MASK;

            // only edges that face the specified side from target perspective
            if (dir != side) continue;

            const int vcIndex = polyVertices[j];
            const int vdIndex = polyVertices[(j + 1) % nv];
            Vec3 vc, vd;
            vec3::fromBuffer(vc, target.vertices.data(), vcIndex * 3);
            vec3::fromBuffer(vd, target.vertices.data(), vdIndex * 3);

            const double bpos = getSlabCoord(vc, side);

            // not co-planar enough
            if (std::fabs(apos - bpos) > 0.01) continue;

            calcSlabEndPoints(vc, vd, s_bmin, s_bmax, side);
            if (!overlapSlabs(s_amin, s_amax, s_bmin, s_bmax, 0.01, target.walkableClimb)) continue;

            // record overlap interval
            const NodeRef polyRef = getNodeByTileAndPoly(navMesh, target, i).ref;

            results.push_back({polyRef, js::max(s_amin[0], s_bmin[0]), js::min(s_amax[0], s_bmax[0])});

            // proceed to next polygon (edge matched)
            break;
        }
    }
}

/** Rounds t * 255 for a link portal limit. t is NaN only for degenerate (zero length) portal edges. */
inline int32_t quantisePortalLimit(double t) {
    const double r = js::round(t * 255);
    return r == r ? int32_t(r) : 0;
}

void connectExternalLinks(NavMesh& navMesh, const NavMeshTile& tile, const NavMeshTile& target, int side) {
    static std::vector<ConnectingPoly> s_overlaps;

    // connect border links
    const int polyCount = int(tile.polys.size());
    for (int polyIndex = 0; polyIndex < polyCount; polyIndex++) {
        const NavMeshPoly& poly = tile.polys[size_t(polyIndex)];
        const int32_t* polyVertices = tile.polyVertsOf(poly);
        const int32_t* polyNeis = tile.polyNeisOf(poly);

        // get the node for this poly
        const int32_t nodeIndex = tile.polyNodes[size_t(polyIndex)];

        const int nv = poly.vertCount;

        for (int j = 0; j < nv; j++) {
            // skip non-portal edges
            if ((polyNeis[j] & POLY_NEIS_FLAG_EXT_LINK) == 0) continue;

            const int dir = polyNeis[j] & POLY_NEIS_FLAG_EXT_LINK_DIR_MASK;
            if (side != -1 && dir != side) continue;

            // create new links
            Vec3 va, vb;
            vec3::fromBuffer(va, tile.vertices.data(), polyVertices[j] * 3);
            vec3::fromBuffer(vb, tile.vertices.data(), polyVertices[(j + 1) % nv] * 3);

            // find overlaps against target tile along the opposite side direction
            findConnectingPolys(navMesh, va, vb, target, oppositeTile(dir), s_overlaps);

            for (const ConnectingPoly& o : s_overlaps) {
                // parameterize overlap interval along this edge to [0,1]
                double tmin;
                double tmax;

                if (dir == 0 || dir == 4) {
                    // x portals param by z
                    tmin = (o.umin - va[2]) / (vb[2] - va[2]);
                    tmax = (o.umax - va[2]) / (vb[2] - va[2]);
                } else {
                    // z portals param by x
                    tmin = (o.umin - va[0]) / (vb[0] - va[0]);
                    tmax = (o.umax - va[0]) / (vb[0] - va[0]);
                }

                if (tmin > tmax) {
                    const double tmp = tmin;
                    tmin = tmax;
                    tmax = tmp;
                }

                tmin = js::max(0, js::min(1, tmin));
                tmax = js::max(0, js::min(1, tmax));

                const int32_t linkIndex = allocateLink(navMesh);
                const NavMeshNode& node = navMesh.nodes[size_t(nodeIndex)];
                NavMeshLink& link = navMesh.links[size_t(linkIndex)];

                link.fromNodeIndex = node.index;
                link.fromNodeRef = node.ref;
                link.toNodeIndex = int32_t(getNodeRefIndex(o.nodeRef));
                link.toNodeRef = o.nodeRef;
                link.edge = j;
                link.side = dir;
                link.bmin = quantisePortalLimit(tmin);
                link.bmax = quantisePortalLimit(tmax);

                navMesh.nodes[size_t(nodeIndex)].links.push_back(linkIndex);
            }
        }
    }
}

/** Disconnect external links from tile to target tile. Keeps the order of the remaining links. */
void disconnectExternalLinks(NavMesh& navMesh, const NavMeshTile& tile, const NavMeshTile& target) {
    const int32_t targetId = target.id;

    const int polyCount = int(tile.polys.size());
    for (int polyIndex = 0; polyIndex < polyCount; polyIndex++) {
        std::vector<int32_t>& links = navMesh.nodes[size_t(tile.polyNodes[size_t(polyIndex)])].links;

        size_t kept = 0;
        for (size_t k = 0; k < links.size(); k++) {
            const int32_t linkIndex = links[k];
            const NavMeshLink& link = navMesh.links[size_t(linkIndex)];

            const NavMeshNode* neiNode = getNodeByRef(navMesh, link.toNodeRef);

            if (neiNode && neiNode->tileId == targetId) {
                releaseLink(navMesh, linkIndex);
            } else {
                links[kept++] = linkIndex;
            }
        }

        links.resize(kept);
    }
}

} // namespace

/* ------------------------------------------------------------- lookups */

const NavMeshNode* getNodeByRef(const NavMesh& navMesh, NodeRef nodeRef) {
    const uint32_t nodeIndex = getNodeRefIndex(nodeRef);
    return nodeIndex < navMesh.nodes.size() ? &navMesh.nodes[nodeIndex] : nullptr;
}

NavMeshNode* getNodeByRef(NavMesh& navMesh, NodeRef nodeRef) {
    const uint32_t nodeIndex = getNodeRefIndex(nodeRef);
    return nodeIndex < navMesh.nodes.size() ? &navMesh.nodes[nodeIndex] : nullptr;
}

const NavMeshNode& getNodeByTileAndPoly(const NavMesh& navMesh, const NavMeshTile& tile, int polyIndex) {
    const int32_t navMeshNodeIndex = tile.polyNodes[size_t(polyIndex)];
    return navMesh.nodes[size_t(navMeshNodeIndex)];
}

bool isValidNodeRef(const NavMesh& navMesh, NodeRef nodeRef) {
    if (nodeRef == INVALID_NODE_REF) return false;

    const NodeType nodeType = getNodeRefType(nodeRef);

    if (nodeType == NodeType::POLY) {
        const NavMeshNode* node = getNodeByRef(navMesh, nodeRef);

        if (!node) return false;

        const NavMeshTile* tile = navMesh.tile(node->tileId);

        if (!tile) return false;

        const uint32_t sequence = getNodeRefSequence(nodeRef);

        if (tile->sequence < 0 || uint32_t(tile->sequence) != sequence) return false;

        if (node->polyIndex < 0 || size_t(node->polyIndex) >= tile->polys.size()) return false;

        return true;
    }

    // off-mesh connections are not ported, so OFFMESH refs are never valid
    return false;
}

const NavMeshTile* getTileAt(const NavMesh& navMesh, int x, int y, int layer) {
    const auto it = navMesh.tilePositionToTileId.find({x, y, layer});
    if (it == navMesh.tilePositionToTileId.end()) return nullptr;
    return navMesh.tile(it->second);
}

const std::vector<int32_t>* getTileIdsAt(const NavMesh& navMesh, int x, int y) {
    const auto it = navMesh.tileColumnToTileIds.find({x, y});
    if (it == navMesh.tileColumnToTileIds.end()) return nullptr;
    return &it->second;
}

Vec2 worldToTilePosition(const NavMesh& navMesh, const Vec3& worldPosition) {
    Vec2 outTilePosition;
    outTilePosition[0] = std::floor((worldPosition[0] - navMesh.origin[0]) / navMesh.tileWidth);
    outTilePosition[1] = std::floor((worldPosition[2] - navMesh.origin[2]) / navMesh.tileHeight);
    return outTilePosition;
}

TileAndPoly getTileAndPolyByRef(NodeRef ref, const NavMesh& navMesh) {
    TileAndPoly result;

    const NodeType nodeType = getNodeRefType(ref);

    if (nodeType != NodeType::POLY) return result;

    // out of range refs have no node
    const NavMeshNode* node = getNodeByRef(navMesh, ref);
    if (!node) return result;

    const NavMeshTile* tile = navMesh.tile(node->tileId);

    if (!tile) return result;

    if (node->polyIndex >= int32_t(tile->polys.size())) return result;

    result.poly = &tile->polys[size_t(node->polyIndex)];
    result.tile = tile;
    result.polyIndex = node->polyIndex;
    result.success = true;

    return result;
}

/* -------------------------------------------------------------- heights */

GetPolyHeightResult& getPolyHeight(GetPolyHeightResult& result, const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex,
                                   const Vec3& pos) {
    static std::vector<double> s_vertices;

    result.success = false;
    result.height = 0;

    // build polygon vertices array
    const int nv = poly.vertCount;
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    if (s_vertices.size() < size_t(nv) * 3) s_vertices.resize(size_t(nv) * 3);
    double* vertices = s_vertices.data();
    for (int i = 0; i < nv; ++i) {
        const int start = polyVertices[i] * 3;
        vertices[i * 3] = tile.vertices[size_t(start)];
        vertices[i * 3 + 1] = tile.vertices[size_t(start + 1)];
        vertices[i * 3 + 2] = tile.vertices[size_t(start + 2)];
    }

    // check if point is inside polygon
    if (!geometry::pointInPoly(pos, vertices, nv)) return result;

    // point is inside polygon, find height at the location
    result.height = getDetailMeshHeight(tile, poly, polyIndex, pos);
    result.success = true;

    return result;
}

double getPolyHeightInside(const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex, const Vec3& pos) {
    return getDetailMeshHeight(tile, poly, polyIndex, pos);
}

double getClosestPointOnDetailEdges(Vec3& outClosestPoint, const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex,
                                    const Vec3& pos, bool onlyBoundary) {
    // a missing detail mesh is treated as empty
    const bool hasDetailMesh = polyIndex >= 0 && size_t(polyIndex) < tile.detailMeshes.size();
    const NavMeshPolyDetail emptyDetailMesh{};
    const NavMeshPolyDetail& detailMesh = hasDetailMesh ? tile.detailMeshes[size_t(polyIndex)] : emptyDetailMesh;

    const int32_t* polyVertices = tile.polyVertsOf(poly);
    const int nv = poly.vertCount;

    double dmin = MAX_VALUE;
    double tmin = 0;

    Vec3 pmin{0, 0, 0};
    Vec3 pmax{0, 0, 0};

    Vec3 triangleVertices[3];
    geometry::DistancePtSegSqr2dResult distResult;

    for (int i = 0; i < detailMesh.trianglesCount; i++) {
        const int t = (detailMesh.trianglesBase + i) * 4;
        const int32_t* detailTriangles = tile.detailTriangles.data();

        // check if triangle has boundary edges (if onlyBoundary is true)
        if (onlyBoundary) {
            const int triFlags = detailTriangles[t + 3];
            constexpr int ANY_BOUNDARY_EDGE =
                (DETAIL_EDGE_BOUNDARY << 0) | (DETAIL_EDGE_BOUNDARY << 2) | (DETAIL_EDGE_BOUNDARY << 4);
            if ((triFlags & ANY_BOUNDARY_EDGE) == 0) continue;
        }

        // get triangle vertices
        for (int j = 0; j < 3; ++j) {
            const int vertexIndex = detailTriangles[t + j];
            if (vertexIndex < nv) {
                // use main polygon vertices - vertexIndex is an index into poly.vertices
                vec3::fromBuffer(triangleVertices[j], tile.vertices.data(), polyVertices[vertexIndex] * 3);
            } else {
                // use detail vertices - (vertexIndex - nv) gives offset from verticesBase
                const int detailIndex = (detailMesh.verticesBase + (vertexIndex - nv)) * 3;
                vec3::fromBuffer(triangleVertices[j], tile.detailVertices.data(), detailIndex);
            }
        }

        // check each edge of the triangle
        for (int k = 0, j = 2; k < 3; j = k++) {
            const int triFlags = detailTriangles[t + 3];
            const int edgeFlags = getDetailTriEdgeFlags(triFlags, j);

            // skip internal edges if we want only boundaries, or skip duplicate internal edges
            if ((edgeFlags & DETAIL_EDGE_BOUNDARY) == 0 && (onlyBoundary || detailTriangles[t + j] < detailTriangles[t + k])) {
                // only looking at boundary edges and this is internal, or
                // this is an inner edge that we will see again or have already seen.
                continue;
            }

            geometry::distancePtSegSqr2d(distResult, pos, triangleVertices[j], triangleVertices[k]);

            if (distResult.distSqr < dmin) {
                dmin = distResult.distSqr;
                tmin = distResult.t;
                pmin = triangleVertices[j];
                pmax = triangleVertices[k];
            }
        }
    }

    // interpolate the final closest point
    vec3::lerp(outClosestPoint, pmin, pmax, tmin);

    return dmin;
}

GetClosestPointOnPolyResult& getClosestPointOnPoly(GetClosestPointOnPolyResult& result, const NavMesh& navMesh, NodeRef nodeRef,
                                                   const Vec3& position) {
    static GetPolyHeightResult s_polyHeight;

    result.success = false;
    result.isOverPoly = false;
    result.position = position;

    const TileAndPoly tileAndPoly = getTileAndPolyByRef(nodeRef, navMesh);

    if (!tileAndPoly.success) return result;

    result.success = true;

    const NavMeshTile& tile = *tileAndPoly.tile;
    const NavMeshPoly& poly = *tileAndPoly.poly;
    const int polyIndex = tileAndPoly.polyIndex;
    const GetPolyHeightResult& polyHeight = getPolyHeight(s_polyHeight, tile, poly, polyIndex, position);

    if (polyHeight.success) {
        result.position = position;
        result.position[1] = polyHeight.height;
        result.isOverPoly = true;
        return result;
    }

    getClosestPointOnDetailEdges(result.position, tile, poly, polyIndex, position, true);

    return result;
}

bool getClosestPointOnPolyBoundary(Vec3& out, const NavMesh& navMesh, NodeRef nodeRef, const Vec3& point) {
    static std::vector<double> s_vertices;

    const TileAndPoly tileAndPoly = getTileAndPolyByRef(nodeRef, navMesh);

    if (!tileAndPoly.success || !vec3::finite(point)) return false;

    const NavMeshTile& tile = *tileAndPoly.tile;
    const NavMeshPoly& poly = *tileAndPoly.poly;
    const int polyIndex = tileAndPoly.polyIndex;

    Vec3 lineStart, lineEnd;

    // collect vertices
    const int verticesCount = poly.vertCount;
    const int32_t* polyVertices = tile.polyVertsOf(poly);
    if (s_vertices.size() < size_t(verticesCount) * 3) s_vertices.resize(size_t(verticesCount) * 3);
    double* vertices = s_vertices.data();
    for (int i = 0; i < verticesCount; ++i) {
        const int vIndex = polyVertices[i] * 3;
        vertices[i * 3] = tile.vertices[size_t(vIndex)];
        vertices[i * 3 + 1] = tile.vertices[size_t(vIndex + 1)];
        vertices[i * 3 + 2] = tile.vertices[size_t(vIndex + 2)];
    }

    // if inside polygon (XZ), return the point with Y adjusted to polygon surface
    if (geometry::pointInPoly(point, vertices, verticesCount)) {
        const double x = point[0];
        const double z = point[2];
        const double y = getDetailMeshHeight(tile, poly, polyIndex, point);
        out[0] = x;
        out[2] = z;
        out[1] = y;

        return true;
    }

    // otherwise clamp to nearest edge
    geometry::DistancePtSegSqr2dResult distResult;
    double dmin = MAX_VALUE;
    int imin = 0;
    for (int i = 0; i < verticesCount; ++i) {
        const int j = (i + 1) % verticesCount;
        const int vaIndex = i * 3;
        const int vbIndex = j * 3;
        lineStart[0] = vertices[vaIndex + 0];
        lineStart[1] = vertices[vaIndex + 1];
        lineStart[2] = vertices[vaIndex + 2];
        lineEnd[0] = vertices[vbIndex + 0];
        lineEnd[1] = vertices[vbIndex + 1];
        lineEnd[2] = vertices[vbIndex + 2];
        geometry::distancePtSegSqr2d(distResult, point, lineStart, lineEnd);
        if (distResult.distSqr < dmin) {
            dmin = distResult.distSqr;
            imin = i;
        }
    }

    const int j = (imin + 1) % verticesCount;
    const int vaIndex = imin * 3;
    const int vbIndex = j * 3;
    const double va0 = vertices[vaIndex + 0];
    const double va1 = vertices[vaIndex + 1];
    const double va2 = vertices[vaIndex + 2];
    const double vb0 = vertices[vbIndex + 0];
    const double vb1 = vertices[vbIndex + 1];
    const double vb2 = vertices[vbIndex + 2];

    // compute t on segment (xz plane)
    const double pqx = vb0 - va0;
    const double pqz = vb2 - va2;
    const double dx = point[0] - va0;
    const double dz = point[2] - va2;
    const double denom = pqx * pqx + pqz * pqz;
    double t = denom > 0 ? (pqx * dx + pqz * dz) / denom : 0;
    if (t < 0)
        t = 0;
    else if (t > 1)
        t = 1;

    out[0] = va0 + (vb0 - va0) * t;
    out[1] = va1 + (vb1 - va1) * t;
    out[2] = va2 + (vb2 - va2) * t;

    return true;
}

FindNearestPolyResult& findNearestPoly(FindNearestPolyResult& result, const NavMesh& navMesh, const Vec3& center,
                                       const Vec3& halfExtents, const QueryFilter& filter) {
    static GetClosestPointOnPolyResult s_closestPoint;
    static std::vector<NodeRef> s_polys;

    result.success = false;
    result.nodeRef = INVALID_NODE_REF;
    result.position = center;

    // get bounds for the query
    Box3 bounds;
    bounds[0] = center[0] - halfExtents[0];
    bounds[1] = center[1] - halfExtents[1];
    bounds[2] = center[2] - halfExtents[2];
    bounds[3] = center[0] + halfExtents[0];
    bounds[4] = center[1] + halfExtents[1];
    bounds[5] = center[2] + halfExtents[2];

    // query polygons within the query bounds
    queryPolygons(navMesh, bounds, filter, s_polys);

    double nearestDistSqr = MAX_VALUE;
    Vec3 diff;

    // find the closest polygon
    for (const NodeRef ref : s_polys) {
        const GetClosestPointOnPolyResult& closestPoint = getClosestPointOnPoly(s_closestPoint, navMesh, ref, center);

        if (!closestPoint.success) continue;

        const NavMeshTile* tile = navMesh.tile(getNodeByRef(navMesh, ref)->tileId);

        if (!tile) continue;

        // calculate difference vector
        vec3::subtract(diff, center, closestPoint.position);

        double distSqr;

        // if a point is directly over a polygon and closer than
        // climb height, favor that instead of straight line nearest point.
        if (closestPoint.isOverPoly) {
            const double heightDiff = std::fabs(diff[1]) - tile->walkableClimb;
            distSqr = heightDiff > 0 ? heightDiff * heightDiff : 0;
        } else {
            distSqr = vec3::squaredLength(diff);
        }

        if (distSqr < nearestDistSqr) {
            nearestDistSqr = distSqr;
            result.nodeRef = ref;
            result.position = closestPoint.position;
            result.success = true;
        }
    }

    return result;
}

void queryPolygonsInTile(std::vector<NodeRef>& out, const NavMesh& navMesh, const NavMeshTile& tile, const Box3& bounds,
                         const QueryFilter& filter) {
    size_t nodeIndex = 0;
    const size_t endIndex = tile.bvNodes.size();
    const double qfac = tile.bvQuantFactor;

    // tile bounds min/max
    const double tbminX = tile.bounds[0], tbminY = tile.bounds[1], tbminZ = tile.bounds[2];
    const double tbmaxX = tile.bounds[3], tbmaxY = tile.bounds[4], tbmaxZ = tile.bounds[5];

    // clamp query box to world box.
    const double minx = js::max(js::min(bounds[0], tbmaxX), tbminX) - tbminX;
    const double miny = js::max(js::min(bounds[1], tbmaxY), tbminY) - tbminY;
    const double minz = js::max(js::min(bounds[2], tbmaxZ), tbminZ) - tbminZ;
    const double maxx = js::max(js::min(bounds[3], tbmaxX), tbminX) - tbminX;
    const double maxy = js::max(js::min(bounds[4], tbmaxY), tbminY) - tbminY;
    const double maxz = js::max(js::min(bounds[5], tbmaxZ), tbminZ) - tbminZ;

    // quantize
    const double bminX = js::toInt32(std::floor(qfac * minx)) & 0xfffe;
    const double bminY = js::toInt32(std::floor(qfac * miny)) & 0xfffe;
    const double bminZ = js::toInt32(std::floor(qfac * minz)) & 0xfffe;
    const double bmaxX = js::toInt32(std::floor(qfac * maxx + 1)) | 1;
    const double bmaxY = js::toInt32(std::floor(qfac * maxy + 1)) | 1;
    const double bmaxZ = js::toInt32(std::floor(qfac * maxz + 1)) | 1;

    // traverse tree
    while (nodeIndex < endIndex) {
        const NavMeshBvNode& bvNode = tile.bvNodes[nodeIndex];

        const Box3& nodeBounds = bvNode.bounds;
        const bool overlap = bminX <= nodeBounds[3] && bmaxX >= nodeBounds[0] && bminY <= nodeBounds[4] &&
                             bmaxY >= nodeBounds[1] && bminZ <= nodeBounds[5] && bmaxZ >= nodeBounds[2];

        const bool isLeafNode = bvNode.i >= 0;

        if (isLeafNode && overlap) {
            const int polyIndex = bvNode.i;
            const NavMeshNode& node = getNodeByTileAndPoly(navMesh, tile, polyIndex);

            if (filter.passFilter(node.ref, navMesh)) out.push_back(node.ref);
        }

        if (overlap || isLeafNode) {
            nodeIndex++;
        } else {
            const int escapeIndex = -bvNode.i;
            nodeIndex += size_t(escapeIndex);
        }
    }
}

void queryPolygons(const NavMesh& navMesh, const Box3& bounds, const QueryFilter& filter, std::vector<NodeRef>& out) {
    out.clear();

    // find min and max tile positions
    Vec3 minPos, maxPos;
    box3::min(minPos, bounds);
    box3::max(maxPos, bounds);
    const Vec2 minTile = worldToTilePosition(navMesh, minPos);
    const Vec2 maxTile = worldToTilePosition(navMesh, maxPos);

    // iterate through the tiles in the query bounds
    if (!vec2::finite(minTile) || !vec2::finite(maxTile)) return;

    for (double x = minTile[0]; x <= maxTile[0]; x++) {
        for (double y = minTile[1]; y <= maxTile[1]; y++) {
            // tile coordinates are int32, columns outside that range hold no tiles
            if (!(x >= -2147483648.0 && x <= 2147483647.0 && y >= -2147483648.0 && y <= 2147483647.0)) continue;

            const std::vector<int32_t>* tileIds = getTileIdsAt(navMesh, int(x), int(y));
            if (!tileIds) continue;

            for (const int32_t tileId : *tileIds) {
                queryPolygonsInTile(out, navMesh, *navMesh.tile(tileId), bounds, filter);
            }
        }
    }
}

/* ------------------------------------------------------ add / remove */

int32_t addTile(NavMesh& navMesh, std::unique_ptr<NavMeshTile> tilePtr) {
    if (!tilePtr) return -1;

    const TilePositionKey tilePositionHash{tilePtr->tileX, tilePtr->tileY, tilePtr->tileLayer};

    // remove any existing tile at the same position
    if (navMesh.tilePositionToTileId.find(tilePositionHash) != navMesh.tilePositionToTileId.end()) {
        removeTile(navMesh, tilePtr->tileX, tilePtr->tileY, tilePtr->tileLayer);
    }

    // tile sequence
    uint32_t sequence;
    const auto sequenceIt = navMesh.tilePositionToSequenceCounter.find(tilePositionHash);
    if (sequenceIt == navMesh.tilePositionToSequenceCounter.end()) {
        sequence = 0;
    } else {
        sequence = (sequenceIt->second + 1) % MAX_SEQUENCE;
    }

    navMesh.tilePositionToSequenceCounter[tilePositionHash] = sequence;

    // get tile id
    const int32_t id = navMesh.tileIndexPool.request();

    // set tile id and sequence
    tilePtr->id = id;
    tilePtr->sequence = int32_t(sequence);

    // store tile in navmesh. the tile is heap allocated, so `tile` stays valid if `tiles` grows
    if (size_t(id) >= navMesh.tiles.size()) navMesh.tiles.resize(size_t(id) + 1);
    navMesh.tiles[size_t(id)] = std::move(tilePtr);
    NavMeshTile& tile = *navMesh.tiles[size_t(id)];

    // store position lookup
    navMesh.tilePositionToTileId[tilePositionHash] = tile.id;

    // store column lookup
    navMesh.tileColumnToTileIds[{tile.tileX, tile.tileY}].push_back(tile.id);

    // allocate nodes
    for (size_t i = 0; i < tile.polys.size(); i++) {
        const int32_t nodeIndex = allocateNode(navMesh);
        NavMeshNode& node = navMesh.nodes[size_t(nodeIndex)];

        node.ref = serNodeRef(NodeType::POLY, uint32_t(node.index), uint32_t(tile.sequence));
        node.type = NodeType::POLY;
        node.area = tile.polys[i].area;
        node.flags = tile.polys[i].flags;
        node.tileId = tile.id;
        node.polyIndex = int32_t(i);
        node.links.clear();

        tile.polyNodes.push_back(node.index);
    }

    // create internal links within the tile
    connectInternalLinks(navMesh, tile);

    // connect with layers in current tile.
    const std::vector<int32_t>* tilesAtCurrentPosition = getTileIdsAt(navMesh, tile.tileX, tile.tileY);

    if (tilesAtCurrentPosition) {
        for (const int32_t tileId : *tilesAtCurrentPosition) {
            if (tileId == tile.id) continue;

            const NavMeshTile& tileAtCurrentPosition = *navMesh.tile(tileId);
            connectExternalLinks(navMesh, tileAtCurrentPosition, tile, -1);
            connectExternalLinks(navMesh, tile, tileAtCurrentPosition, -1);
        }
    }

    // connect with neighbouring tiles
    for (int side = 0; side < 8; side++) {
        const std::vector<int32_t>* neighbourTiles = getNeighbourTilesAt(navMesh, tile.tileX, tile.tileY, side);
        if (!neighbourTiles) continue;

        for (const int32_t neighbourTileId : *neighbourTiles) {
            const NavMeshTile& neighbourTile = *navMesh.tile(neighbourTileId);
            connectExternalLinks(navMesh, tile, neighbourTile, side);
            connectExternalLinks(navMesh, neighbourTile, tile, oppositeTile(side));
        }
    }

    // off-mesh connections are not ported, updateOffMeshConnections is a no-op without them
    navMesh.revision = navMesh.revision + 1;

    return id;
}

bool removeTile(NavMesh& navMesh, int x, int y, int layer) {
    const TilePositionKey tileHash{x, y, layer};
    const auto positionIt = navMesh.tilePositionToTileId.find(tileHash);
    if (positionIt == navMesh.tilePositionToTileId.end()) return false;

    const int32_t tileId = positionIt->second;
    NavMeshTile* tilePtr = getMutableTile(navMesh, tileId);

    if (!tilePtr) return false;

    NavMeshTile& tile = *tilePtr;

    // disconnect external links with tiles in the same layer
    const std::vector<int32_t>* tilesAtCurrentPosition = getTileIdsAt(navMesh, x, y);

    if (tilesAtCurrentPosition) {
        for (const int32_t otherTileId : *tilesAtCurrentPosition) {
            if (otherTileId == tileId) continue;

            const NavMeshTile& tileAtCurrentPosition = *navMesh.tile(otherTileId);
            disconnectExternalLinks(navMesh, tileAtCurrentPosition, tile);
            disconnectExternalLinks(navMesh, tile, tileAtCurrentPosition);
        }
    }

    // disconnect external links with neighbouring tiles
    for (int side = 0; side < 8; side++) {
        const std::vector<int32_t>* neighbourTiles = getNeighbourTilesAt(navMesh, x, y, side);
        if (!neighbourTiles) continue;

        for (const int32_t neighbourTileId : *neighbourTiles) {
            const NavMeshTile& neighbourTile = *navMesh.tile(neighbourTileId);
            disconnectExternalLinks(navMesh, neighbourTile, tile);
            disconnectExternalLinks(navMesh, tile, neighbourTile);
        }
    }

    // release internal links
    for (size_t polyIndex = 0; polyIndex < tile.polys.size(); polyIndex++) {
        const NavMeshNode& node = navMesh.nodes[size_t(tile.polyNodes[polyIndex])];

        for (const int32_t link : node.links) releaseLink(navMesh, link);
    }

    // release nodes
    for (size_t i = 0; i < tile.polyNodes.size(); i++) releaseNode(navMesh, tile.polyNodes[i]);
    tile.polyNodes.clear();

    // remove tile from navmesh
    navMesh.tiles[size_t(tileId)].reset();

    // remove position lookup
    navMesh.tilePositionToTileId.erase(tileHash);

    // remove column lookup
    const auto columnIt = navMesh.tileColumnToTileIds.find({x, y});
    if (columnIt != navMesh.tileColumnToTileIds.end()) {
        std::vector<int32_t>& tileColumn = columnIt->second;
        const auto inColumn = std::find(tileColumn.begin(), tileColumn.end(), tileId);
        if (inColumn != tileColumn.end()) tileColumn.erase(inColumn);
        if (tileColumn.empty()) navMesh.tileColumnToTileIds.erase(columnIt);
    }

    // release tile index to the pool
    navMesh.tileIndexPool.release(tileId);

    // off-mesh connections are not ported, updateOffMeshConnections is a no-op without them
    navMesh.revision = navMesh.revision + 1;

    return true;
}

bool setPolyFlags(NavMesh& navMesh, NodeRef nodeRef, uint32_t flags) {
    if (!isValidNodeRef(navMesh, nodeRef)) return false;

    NavMeshNode& node = *getNodeByRef(navMesh, nodeRef);
    NavMeshTile& tile = *getMutableTile(navMesh, node.tileId);

    node.flags = flags;
    tile.polys[size_t(node.polyIndex)].flags = flags;

    navMesh.revision = navMesh.revision + 1;

    return true;
}

} // namespace navcat
