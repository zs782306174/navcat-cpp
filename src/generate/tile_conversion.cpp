#include <algorithm>

#include "navcat/generate.h"

namespace navcat {

namespace {

/** edge structure for mesh adjacency */
struct Edge {
    int32_t vert[2];
    int32_t polyEdge[2];
    int32_t poly[2];
};

/**
 * Finds polygon edge neighbours, populates polyNeis for each polygon.
 */
void buildMeshAdjacency(NavMeshTile& tile, int32_t vertexCount) {
    const int32_t polygonCount = int32_t(tile.polys.size());
    const int32_t* polyVerts = tile.polyVerts.data();
    int32_t* polyNeis = tile.polyNeis.data();

    // firstEdge is indexed by any vertex index in polyVerts, so size it for the largest one
    int32_t firstEdgeCount = vertexCount;
    for (int32_t v : tile.polyVerts) firstEdgeCount = std::max(firstEdgeCount, v + 1);

    std::vector<int32_t> firstEdge(size_t(std::max(firstEdgeCount, 0)), MESH_NULL_IDX);
    std::vector<int32_t> nextEdge(tile.polyVerts.size(), MESH_NULL_IDX);
    std::vector<Edge> edges;
    edges.reserve(tile.polyVerts.size());
    int32_t edgeCount = 0;

    // build edges
    for (int32_t i = 0; i < polygonCount; i++) {
        const NavMeshPoly& poly = tile.polys[size_t(i)];
        const int32_t* vertices = polyVerts + poly.vertBase;
        for (int32_t j = 0; j < poly.vertCount; j++) {
            const int32_t v0 = vertices[j];
            const int32_t v1 = vertices[(j + 1) % poly.vertCount];
            if (v0 < 0 || v1 < 0) continue; // invalid external input

            if (v0 < v1) {
                Edge edge;
                edge.vert[0] = v0;
                edge.vert[1] = v1;
                edge.poly[0] = i;
                edge.poly[1] = i;
                edge.polyEdge[0] = j;
                edge.polyEdge[1] = 0;
                edges.push_back(edge);
                nextEdge[size_t(edgeCount)] = firstEdge[size_t(v0)];
                firstEdge[size_t(v0)] = edgeCount;
                edgeCount++;
            }
        }
    }

    // match edges
    for (int32_t i = 0; i < polygonCount; i++) {
        const NavMeshPoly& poly = tile.polys[size_t(i)];
        const int32_t* vertices = polyVerts + poly.vertBase;
        for (int32_t j = 0; j < poly.vertCount; j++) {
            const int32_t v0 = vertices[j];
            const int32_t v1 = vertices[(j + 1) % poly.vertCount];
            if (v0 < 0 || v1 < 0) continue; // invalid external input

            if (v0 > v1) {
                for (int32_t e = firstEdge[size_t(v1)]; e != MESH_NULL_IDX; e = nextEdge[size_t(e)]) {
                    Edge& edge = edges[size_t(e)];
                    if (edge.vert[1] == v0 && edge.poly[0] == edge.poly[1]) {
                        edge.poly[1] = i;
                        edge.polyEdge[1] = j;
                        break;
                    }
                }
            }
        }
    }

    // store adjacency
    for (int32_t i = 0; i < edgeCount; i++) {
        const Edge& e = edges[size_t(i)];
        if (e.poly[0] != e.poly[1]) {
            polyNeis[tile.polys[size_t(e.poly[0])].vertBase + e.polyEdge[0]] = e.poly[1];
            polyNeis[tile.polys[size_t(e.poly[1])].vertBase + e.polyEdge[1]] = e.poly[0];
        }
    }
}

void findPortalEdges(NavMeshTile& tile, double minX, double minZ, double maxX, double maxZ) {
    const std::vector<double>& vertices = tile.vertices;
    const int32_t vertexCount = int32_t(vertices.size() / 3);
    Vec3 va{0, 0, 0};
    Vec3 vb{0, 0, 0};

    // out of range vertex indices load NaN, which never equals a bound
    const auto load = [&](Vec3& out, int32_t index) {
        if (index >= 0 && index < vertexCount) {
            vec3::fromBuffer(out, vertices.data(), index * 3);
        } else {
            out.fill(std::numeric_limits<double>::quiet_NaN());
        }
    };

    for (size_t i = 0; i < tile.polys.size(); i++) {
        const NavMeshPoly& poly = tile.polys[i];
        const int32_t* polyVertices = tile.polyVerts.data() + poly.vertBase;
        int32_t* neis = tile.polyNeis.data() + poly.vertBase;
        for (int32_t j = 0; j < poly.vertCount; j++) {
            // skip connected edges
            if (neis[j] != MESH_NULL_IDX) {
                continue;
            }

            const int32_t nj = (j + 1) % poly.vertCount;

            load(va, polyVertices[j]);
            load(vb, polyVertices[nj]);

            if (va[0] == minX && vb[0] == minX) {
                neis[j] = POLY_NEIS_FLAG_EXT_LINK | 0;
            } else if (va[2] == maxZ && vb[2] == maxZ) {
                neis[j] = POLY_NEIS_FLAG_EXT_LINK | 1;
            } else if (va[0] == maxX && vb[0] == maxX) {
                neis[j] = POLY_NEIS_FLAG_EXT_LINK | 2;
            } else if (va[2] == minZ && vb[2] == minZ) {
                neis[j] = POLY_NEIS_FLAG_EXT_LINK | 3;
            }
        }
    }
}

void finalizePolyNeighbours(NavMeshTile& tile) {
    for (int32_t& neiValue : tile.polyNeis) {
        if (neiValue & POLY_NEIS_FLAG_EXT_LINK) {
            // border or portal edge (also hit by internal neighbour indices >= 0x8000)
            const int32_t dir = neiValue & 0xf;
            if (dir == 0xf) {
                neiValue = 0;
            } else if (dir == 0) {
                neiValue = POLY_NEIS_FLAG_EXT_LINK | 4; // Portal x-
            } else if (dir == 1) {
                neiValue = POLY_NEIS_FLAG_EXT_LINK | 2; // Portal z+
            } else if (dir == 2) {
                neiValue = POLY_NEIS_FLAG_EXT_LINK | 0; // Portal x+
            } else if (dir == 3) {
                neiValue = POLY_NEIS_FLAG_EXT_LINK | 6; // Portal z-
            } else {
                // TODO: how to handle this case?
                neiValue = 0;
            }
        } else {
            // normal internal connection (add 1 to convert from 0-based to 1-based indexing)
            neiValue = neiValue + 1;
        }
    }
}

} // namespace

void buildPolyNeighbours(NavMeshTile& tile, double borderSize, double minX, double minZ, double maxX, double maxZ) {
    // initialize neis arrays for all polygons
    tile.polyNeis.assign(tile.polyVerts.size(), MESH_NULL_IDX);

    // build adjacency information, finds internal neighbours for each polygon edge
    buildMeshAdjacency(tile, int32_t(tile.vertices.size() / 3));

    // find portal edges
    if (borderSize > 0) {
        findPortalEdges(tile, minX, minZ, maxX, maxZ);
    }

    // final poly neis formatting
    finalizePolyNeighbours(tile);
}

void polyMeshToTilePolys(const PolyMesh& polyMesh, NavMeshTile& outTile) {
    std::vector<double>& vertices = outTile.vertices;
    vertices.assign(polyMesh.vertices.begin(), polyMesh.vertices.end());

    // create polys from input PolyMesh
    const int32_t nvp = polyMesh.maxVerticesPerPoly;
    const int32_t nPolys = polyMesh.nPolys;

    outTile.polys.clear();
    outTile.polyVerts.clear();

    for (int32_t i = 0; i < nPolys; i++) {
        NavMeshPoly poly;
        poly.vertBase = int32_t(outTile.polyVerts.size());
        poly.flags = uint32_t(polyMesh.flags[size_t(i)]);
        poly.area = polyMesh.areas[size_t(i)];

        // extract polygon data for this polygon
        const size_t polyStart = size_t(i) * size_t(nvp);
        for (int32_t j = 0; j < nvp; j++) {
            const int32_t vertIndex = polyMesh.polys[polyStart + size_t(j)];
            if (vertIndex == MESH_NULL_IDX) break;
            outTile.polyVerts.push_back(vertIndex);
        }
        poly.vertCount = int32_t(outTile.polyVerts.size()) - poly.vertBase;

        outTile.polys.push_back(poly);
    }

    // build poly neighbours information
    buildPolyNeighbours(outTile, polyMesh.borderSize, 0, 0, polyMesh.localWidth, polyMesh.localHeight);

    // convert vertices to world space
    // we do this after buildPolyNeighbours so that neighbour calculation can be done with quantized values
    for (size_t i = 0; i < vertices.size(); i += 3) {
        vertices[i] = polyMesh.bounds[0] + vertices[i] * polyMesh.cellSize;
        vertices[i + 1] = polyMesh.bounds[1] + vertices[i + 1] * polyMesh.cellHeight;
        vertices[i + 2] = polyMesh.bounds[2] + vertices[i + 2] * polyMesh.cellSize;
    }
}

void polygonsToNavMeshTilePolys(const ExternalPolygon* polygons, int polygonCount, const double* vertices, int positionCount,
                                double borderSize, const Box3& bounds, NavMeshTile& outTile) {
    outTile.vertices.assign(vertices, vertices + std::max(positionCount, 0));
    outTile.polys.clear();
    outTile.polyVerts.clear();

    for (int i = 0; i < polygonCount; i++) {
        const ExternalPolygon& polygon = polygons[i];
        NavMeshPoly poly;
        poly.vertBase = int32_t(outTile.polyVerts.size());
        poly.vertCount = int32_t(polygon.vertices.size());
        poly.flags = polygon.flags;
        poly.area = polygon.area;
        outTile.polyVerts.insert(outTile.polyVerts.end(), polygon.vertices.begin(), polygon.vertices.end());
        outTile.polys.push_back(poly);
    }

    const double minX = bounds[0];
    const double minZ = bounds[2];
    const double maxX = bounds[3];
    const double maxZ = bounds[5];

    buildPolyNeighbours(outTile, borderSize, minX, minZ, maxX, maxZ);
}

void polysToTileDetailMesh(NavMeshTile& tile) {
    tile.detailTriangles.clear();
    tile.detailMeshes.clear();
    tile.detailVertices.clear();

    int32_t tbase = 0;

    for (size_t polyId = 0; polyId < tile.polys.size(); polyId++) {
        const NavMeshPoly& poly = tile.polys[polyId];
        const int32_t nv = poly.vertCount;

        // create detail mesh descriptor for this polygon
        NavMeshPolyDetail detailMesh;
        detailMesh.verticesBase = 0;  // no additional detail vertices when triangulating from polys
        detailMesh.verticesCount = 0; // no additional detail vertices when triangulating from polys
        detailMesh.trianglesBase = tbase;
        detailMesh.trianglesCount = nv - 2; // number of triangles in fan triangulation

        tile.detailMeshes.push_back(detailMesh);

        // triangulate polygon using fan triangulation (local indices within the polygon)
        for (int32_t j = 2; j < nv; j++) {
            // create triangle using vertex 0 and two consecutive vertices
            tile.detailTriangles.push_back(0);     // first vertex (local index)
            tile.detailTriangles.push_back(j - 1); // previous vertex (local index)
            tile.detailTriangles.push_back(j);     // current vertex (local index)

            // edge flags - bit for each edge that belongs to poly boundary
            int32_t edgeFlags = 1 << 2;           // edge 2 is always a polygon boundary
            if (j == 2) edgeFlags |= 1 << 0;      // first triangle, edge 0 is boundary
            if (j == nv - 1) edgeFlags |= 1 << 4; // last triangle, edge 1 is boundary

            tile.detailTriangles.push_back(edgeFlags);
            tbase++;
        }
    }
}

void polyMeshDetailToTileDetailMesh(const PolyMeshDetail& polyMeshDetail, NavMeshTile& tile) {
    tile.detailMeshes.clear();
    tile.detailVertices.clear();

    // store detail meshes and vertices.
    // the nav polygon vertices are stored as the first vertices on each mesh.
    // we compress the mesh data by skipping them and using the navmesh coordinates.
    int32_t vbase = 0;

    for (size_t i = 0; i < tile.polys.size(); i++) {
        const NavMeshPoly& poly = tile.polys[i];
        const int32_t nPolyVertices = poly.vertCount;

        // a poly without a detail mesh entry gets zero counts
        const bool hasEntry = (i + 1) * 4 <= polyMeshDetail.meshes.size();
        const int32_t vb = hasEntry ? polyMeshDetail.meshes[i * 4] : 0;
        const int32_t nDetailVertices = hasEntry ? polyMeshDetail.meshes[i * 4 + 1] : nPolyVertices;
        const int32_t trianglesBase = hasEntry ? polyMeshDetail.meshes[i * 4 + 2] : 0;
        const int32_t trianglesCount = hasEntry ? polyMeshDetail.meshes[i * 4 + 3] : 0;

        const int32_t nAdditionalDetailVertices = nDetailVertices - nPolyVertices;

        NavMeshPolyDetail detailMesh;
        detailMesh.verticesBase = vbase;
        detailMesh.verticesCount = nAdditionalDetailVertices;
        detailMesh.trianglesBase = trianglesBase;
        detailMesh.trianglesCount = trianglesCount;

        tile.detailMeshes.push_back(detailMesh);

        // Copy vertices except the first 'nv' verts which are equal to nav poly verts.
        if (nAdditionalDetailVertices > 0) {
            for (int32_t j = nPolyVertices; j < nDetailVertices; j++) {
                const size_t detailVertIndex = size_t(vb + j) * 3;

                tile.detailVertices.push_back(polyMeshDetail.vertices[detailVertIndex]);
                tile.detailVertices.push_back(polyMeshDetail.vertices[detailVertIndex + 1]);
                tile.detailVertices.push_back(polyMeshDetail.vertices[detailVertIndex + 2]);
            }

            vbase += nAdditionalDetailVertices;
        }
    }

    tile.detailTriangles = polyMeshDetail.triangles;
}

} // namespace navcat
