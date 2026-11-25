#include <algorithm>

#include "navcat/generators.h"

namespace navcat::chunkyTriMesh {

namespace {

struct BoundsItem {
    Vec2 boundsMin;
    Vec2 boundsMax;
    int32_t index;
};

void calculateTriangleBounds(BoundsItem& out, const double* vertices, const uint32_t* indices, int triIndex) {
    const size_t i0 = size_t(indices[triIndex * 3 + 0]) * 3;
    const size_t i1 = size_t(indices[triIndex * 3 + 1]) * 3;
    const size_t i2 = size_t(indices[triIndex * 3 + 2]) * 3;

    const double v0x = vertices[i0 + 0];
    const double v0z = vertices[i0 + 2];
    const double v1x = vertices[i1 + 0];
    const double v1z = vertices[i1 + 2];
    const double v2x = vertices[i2 + 0];
    const double v2z = vertices[i2 + 2];

    out.boundsMin = {js::min(v0x, v1x, v2x), js::min(v0z, v1z, v2z)};
    out.boundsMax = {js::max(v0x, v1x, v2x), js::max(v0z, v1z, v2z)};
}

void calculateExtents(ChunkyTriMeshNode& node, const std::vector<BoundsItem>& items, int min, int max) {
    node.boundsMin = items[size_t(min)].boundsMin;
    node.boundsMax = items[size_t(min)].boundsMax;

    for (int i = min + 1; i < max; i++) {
        const BoundsItem& item = items[size_t(i)];
        node.boundsMin[0] = js::min(node.boundsMin[0], item.boundsMin[0]);
        node.boundsMin[1] = js::min(node.boundsMin[1], item.boundsMin[1]);
        node.boundsMax[0] = js::max(node.boundsMax[0], item.boundsMax[0]);
        node.boundsMax[1] = js::max(node.boundsMax[1], item.boundsMax[1]);
    }
}

inline int longestAxis(double x, double y) { return y > x ? 1 : 0; }

void subdivide(std::vector<BoundsItem>& items, int min, int max, int trisPerChunk, std::vector<ChunkyTriMeshNode>& nodes,
               std::vector<uint32_t>& outTriangles, const uint32_t* inTriangles) {
    const int nodeIndex = int(nodes.size());
    const int count = max - min;

    nodes.emplace_back();

    if (count <= trisPerChunk) {
        // leaf node - calculate bounds and copy triangles
        ChunkyTriMeshNode& node = nodes[size_t(nodeIndex)];
        calculateExtents(node, items, min, max);
        node.index = int32_t(outTriangles.size() / 3);
        node.count = count;

        // copy triangle indices
        for (int i = min; i < max; i++) {
            const size_t triIndex = size_t(items[size_t(i)].index);
            outTriangles.push_back(inTriangles[triIndex * 3 + 0]);
            outTriangles.push_back(inTriangles[triIndex * 3 + 1]);
            outTriangles.push_back(inTriangles[triIndex * 3 + 2]);
        }
    } else {
        // internal node - split along longest axis
        ChunkyTriMeshNode& node = nodes[size_t(nodeIndex)];
        calculateExtents(node, items, min, max);

        const int axis = longestAxis(node.boundsMax[0] - node.boundsMin[0], node.boundsMax[1] - node.boundsMin[1]);

        // sort items along the chosen axis (stable)
        std::stable_sort(items.begin() + min, items.begin() + max, [axis](const BoundsItem& a, const BoundsItem& b) {
            return a.boundsMin[size_t(axis)] - b.boundsMin[size_t(axis)] < 0;
        });

        const int split = min + count / 2;

        // recursively build left and right subtrees
        subdivide(items, min, split, trisPerChunk, nodes, outTriangles, inTriangles);
        subdivide(items, split, max, trisPerChunk, nodes, outTriangles, inTriangles);

        // store escape index (negative to indicate internal node)
        const int escapeIndex = int(nodes.size()) - nodeIndex;
        nodes[size_t(nodeIndex)].index = -escapeIndex;
    }
}

inline bool checkOverlapRect(const Vec2& aMin, const Vec2& aMax, const Vec2& bMin, const Vec2& bMax) {
    if (aMin[0] > bMax[0] || aMax[0] < bMin[0]) return false;
    if (aMin[1] > bMax[1] || aMax[1] < bMin[1]) return false;
    return true;
}

/**
 * Check if a line segment overlaps with a 2D bounding box
 */
bool checkOverlapSegment(const Vec2& p, const Vec2& q, const Vec2& bMin, const Vec2& bMax) {
    constexpr double EPS = 1e-6;

    double tMin = 0;
    double tMax = 1;
    const Vec2 d{q[0] - p[0], q[1] - p[1]};

    for (size_t i = 0; i < 2; i++) {
        if (std::fabs(d[i]) < EPS) {
            // Ray is parallel to slab
            if (p[i] < bMin[i] || p[i] > bMax[i]) {
                return false;
            }
        } else {
            // Compute intersection t values
            const double ood = 1.0 / d[i];
            double t1 = (bMin[i] - p[i]) * ood;
            double t2 = (bMax[i] - p[i]) * ood;

            if (t1 > t2) {
                std::swap(t1, t2);
            }

            tMin = js::max(tMin, t1);
            tMax = js::min(tMax, t2);

            if (tMin > tMax) {
                return false;
            }
        }
    }

    return true;
}

} // namespace

void create(ChunkyTriMesh& out, const double* vertices, const uint32_t* indices, int indexCount, int trisPerChunk) {
    const int numTriangles = indexCount / 3;

    out.nodes.clear();
    out.triangles.clear();
    out.maxTrisPerChunk = 0;

    if (numTriangles <= 0) return;

    // build bounding items for all triangles
    std::vector<BoundsItem> items(static_cast<size_t>(numTriangles));
    for (int i = 0; i < numTriangles; i++) {
        calculateTriangleBounds(items[size_t(i)], vertices, indices, i);
        items[size_t(i)].index = i;
    }

    // build spatial tree
    out.triangles.reserve(size_t(numTriangles) * 3);
    subdivide(items, 0, numTriangles, trisPerChunk, out.nodes, out.triangles, indices);

    // calculate max triangles per chunk
    int32_t maxTrisPerChunk = 0;
    for (const ChunkyTriMeshNode& node : out.nodes) {
        if (node.index >= 0 && node.count > maxTrisPerChunk) {
            maxTrisPerChunk = node.count;
        }
    }
    out.maxTrisPerChunk = maxTrisPerChunk;
}

void getChunksOverlappingRect(const ChunkyTriMesh& chunkyTriMesh, const Vec2& boundsMin, const Vec2& boundsMax,
                              std::vector<int32_t>& out) {
    const std::vector<ChunkyTriMeshNode>& nodes = chunkyTriMesh.nodes;
    out.clear();

    // traverse tree
    size_t i = 0;
    while (i < nodes.size()) {
        const ChunkyTriMeshNode& node = nodes[i];
        const bool overlap = checkOverlapRect(boundsMin, boundsMax, node.boundsMin, node.boundsMax);
        const bool isLeaf = node.index >= 0;

        if (isLeaf && overlap) {
            out.push_back(int32_t(i));
        }

        if (overlap || isLeaf) {
            i++;
        } else {
            // skip this subtree using escape index
            i += size_t(-node.index);
        }
    }
}

void getTrianglesInRect(const ChunkyTriMesh& chunkyTriMesh, const Vec2& boundsMin, const Vec2& boundsMax,
                        std::vector<uint32_t>& out) {
    std::vector<int32_t> chunks;
    getChunksOverlappingRect(chunkyTriMesh, boundsMin, boundsMax, chunks);
    out.clear();

    for (const int32_t chunkIndex : chunks) {
        const ChunkyTriMeshNode& node = chunkyTriMesh.nodes[size_t(chunkIndex)];
        const size_t startIndex = size_t(node.index) * 3;
        const size_t endIndex = startIndex + size_t(node.count) * 3;

        for (size_t i = startIndex; i < endIndex; i++) {
            out.push_back(chunkyTriMesh.triangles[i]);
        }
    }
}

void getChunksOverlappingSegment(const ChunkyTriMesh& chunkyTriMesh, const Vec2& p, const Vec2& q, std::vector<int32_t>& out) {
    const std::vector<ChunkyTriMeshNode>& nodes = chunkyTriMesh.nodes;
    out.clear();

    // traverse tree
    size_t i = 0;
    while (i < nodes.size()) {
        const ChunkyTriMeshNode& node = nodes[i];
        const bool overlap = checkOverlapSegment(p, q, node.boundsMin, node.boundsMax);
        const bool isLeaf = node.index >= 0;

        if (isLeaf && overlap) {
            out.push_back(int32_t(i));
        }

        if (overlap || isLeaf) {
            i++;
        } else {
            // skip this subtree using escape index
            i += size_t(-node.index);
        }
    }
}

} // namespace navcat::chunkyTriMesh
