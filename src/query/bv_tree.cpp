#include <algorithm>

#include "navcat/nav_mesh.h"

namespace navcat {

namespace {

bool compareItemX(const NavMeshBvNode& a, const NavMeshBvNode& b) { return a.bounds[0] < b.bounds[0]; }
bool compareItemY(const NavMeshBvNode& a, const NavMeshBvNode& b) { return a.bounds[1] < b.bounds[1]; }
bool compareItemZ(const NavMeshBvNode& a, const NavMeshBvNode& b) { return a.bounds[2] < b.bounds[2]; }

void calcExtends(const std::vector<NavMeshBvNode>& items, int imin, int imax, Box3& bounds) {
    bounds[0] = items[size_t(imin)].bounds[0];
    bounds[1] = items[size_t(imin)].bounds[1];
    bounds[2] = items[size_t(imin)].bounds[2];
    bounds[3] = items[size_t(imin)].bounds[3];
    bounds[4] = items[size_t(imin)].bounds[4];
    bounds[5] = items[size_t(imin)].bounds[5];

    for (int i = imin + 1; i < imax; ++i) {
        const NavMeshBvNode& it = items[size_t(i)];
        if (it.bounds[0] < bounds[0]) bounds[0] = it.bounds[0];
        if (it.bounds[1] < bounds[1]) bounds[1] = it.bounds[1];
        if (it.bounds[2] < bounds[2]) bounds[2] = it.bounds[2];

        if (it.bounds[3] > bounds[3]) bounds[3] = it.bounds[3];
        if (it.bounds[4] > bounds[4]) bounds[4] = it.bounds[4];
        if (it.bounds[5] > bounds[5]) bounds[5] = it.bounds[5];
    }
}

int longestAxis(double x, double y, double z) {
    int axis = 0;
    double maxVal = x;
    if (y > maxVal) {
        axis = 1;
        maxVal = y;
    }
    if (z > maxVal) axis = 2;
    return axis;
}

/** `nodes` is pre-sized to 2 * polys, so references into it stay valid while recursing */
void subdivide(std::vector<NavMeshBvNode>& items, int imin, int imax, int& curNode, std::vector<NavMeshBvNode>& nodes) {
    const int inum = imax - imin;
    const int icur = curNode;

    NavMeshBvNode& node = nodes[size_t(curNode++)];
    node.bounds = {0, 0, 0, 0, 0, 0};
    node.i = 0;

    if (inum == 1) {
        // Leaf
        node.bounds = items[size_t(imin)].bounds;
        node.i = items[size_t(imin)].i;
    } else {
        // Split
        calcExtends(items, imin, imax, node.bounds);

        const int axis =
            longestAxis(node.bounds[3] - node.bounds[0], node.bounds[4] - node.bounds[1], node.bounds[5] - node.bounds[2]);

        // the sort must be stable; it sorts the sub range in place
        const auto first = items.begin() + imin;
        const auto last = items.begin() + imax;
        if (axis == 0) {
            // Sort along x-axis
            std::stable_sort(first, last, compareItemX);
        } else if (axis == 1) {
            // Sort along y-axis
            std::stable_sort(first, last, compareItemY);
        } else {
            // Sort along z-axis
            std::stable_sort(first, last, compareItemZ);
        }

        const int isplit = imin + inum / 2;

        // Left
        subdivide(items, imin, isplit, curNode, nodes);
        // Right
        subdivide(items, isplit, imax, curNode, nodes);

        const int iescape = curNode - icur;
        // Negative index means escape.
        node.i = -iescape;
    }
}

/** Builds a bounding volume tree for the given nav mesh tile (buildNavMeshBvTree). */
void buildNavMeshBvTree(NavMeshTile& tile) {
    // use cellSize for quantization factor
    const double quantFactor = 1 / tile.cellSize;
    tile.bvQuantFactor = quantFactor;
    tile.bvNodes.clear();

    // early exit if the tile has no polys
    const int nPolys = int(tile.polys.size());
    if (nPolys == 0) return;

    // allocate bv tree nodes for polys
    std::vector<NavMeshBvNode> items(static_cast<size_t>(nPolys));

    const bool hasDetail = !tile.detailMeshes.empty() && !tile.detailVertices.empty();

    // calculate bounds for each polygon
    for (int i = 0; i < nPolys; i++) {
        NavMeshBvNode& item = items[size_t(i)];
        item.bounds = {0, 0, 0, 0, 0, 0};
        item.i = i;

        const NavMeshPoly& poly = tile.polys[size_t(i)];
        const int32_t* polyVertices = tile.polyVertsOf(poly);
        const int nvp = poly.vertCount;

        if (nvp > 0) {
            // expand bounds with polygon vertices
            const int firstVertIndex = polyVertices[0] * 3;

            item.bounds[0] = item.bounds[3] = tile.vertices[size_t(firstVertIndex)];
            item.bounds[1] = item.bounds[4] = tile.vertices[size_t(firstVertIndex + 1)];
            item.bounds[2] = item.bounds[5] = tile.vertices[size_t(firstVertIndex + 2)];

            for (int j = 1; j < nvp; j++) {
                const int vertexIndex = polyVertices[j];
                if (vertexIndex == MESH_NULL_IDX) break;

                const int vertIndex = vertexIndex * 3;
                const double x = tile.vertices[size_t(vertIndex)];
                const double y = tile.vertices[size_t(vertIndex + 1)];
                const double z = tile.vertices[size_t(vertIndex + 2)];

                if (x < item.bounds[0]) item.bounds[0] = x;
                if (y < item.bounds[1]) item.bounds[1] = y;
                if (z < item.bounds[2]) item.bounds[2] = z;

                if (x > item.bounds[3]) item.bounds[3] = x;
                if (y > item.bounds[4]) item.bounds[4] = y;
                if (z > item.bounds[5]) item.bounds[5] = z;
            }

            // expand bounds with additional detail vertices if available
            if (hasDetail && size_t(i) < tile.detailMeshes.size()) {
                const NavMeshPolyDetail& detailMesh = tile.detailMeshes[size_t(i)];
                const int vb = detailMesh.verticesBase;
                const int ndv = detailMesh.verticesCount;

                // iterate through additional detail vertices (not including poly vertices)
                for (int j = 0; j < ndv; j++) {
                    const int vertIndex = (vb + j) * 3;
                    const double x = tile.detailVertices[size_t(vertIndex)];
                    const double y = tile.detailVertices[size_t(vertIndex + 1)];
                    const double z = tile.detailVertices[size_t(vertIndex + 2)];

                    if (x < item.bounds[0]) item.bounds[0] = x;
                    if (y < item.bounds[1]) item.bounds[1] = y;
                    if (z < item.bounds[2]) item.bounds[2] = z;

                    if (x > item.bounds[3]) item.bounds[3] = x;
                    if (y > item.bounds[4]) item.bounds[4] = y;
                    if (z > item.bounds[5]) item.bounds[5] = z;
                }
            }

            // bv tree uses cellSize for all dimensions, quantize relative to tile bounds
            item.bounds[0] = (item.bounds[0] - tile.bounds[0]) * quantFactor;
            item.bounds[1] = (item.bounds[1] - tile.bounds[1]) * quantFactor;
            item.bounds[2] = (item.bounds[2] - tile.bounds[2]) * quantFactor;

            item.bounds[3] = (item.bounds[3] - tile.bounds[0]) * quantFactor;
            item.bounds[4] = (item.bounds[4] - tile.bounds[1]) * quantFactor;
            item.bounds[5] = (item.bounds[5] - tile.bounds[2]) * quantFactor;
        }
    }

    int curNode = 0;
    tile.bvNodes.resize(size_t(nPolys) * 2);

    subdivide(items, 0, nPolys, curNode, tile.bvNodes);

    // trim the nodes array to actual size
    tile.bvNodes.resize(size_t(curNode));
}

} // namespace

void buildTile(NavMeshTile& tile) {
    buildNavMeshBvTree(tile);

    // runtime fields, assigned by addTile
    tile.id = -1;
    tile.sequence = -1;
    tile.polyNodes.clear();
}

} // namespace navcat
