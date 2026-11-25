#pragma once

#include <memory>
#include <vector>

#include "navcat/generate.h"
#include "navcat/nav_mesh.h"

namespace navcat {

/* ------------------------------------------- merge-positions-and-indices */

struct MeshInput {
    const double* positions;
    int positionCount;
    const uint32_t* indices;
    int indexCount;
};

/**
 * Merges meshes into one indexed mesh, deduplicating vertices with exactly
 * equal coordinates (-0 equals 0).
 */
void mergePositionsAndIndices(const MeshInput* meshes, int meshCount, std::vector<double>& outPositions,
                              std::vector<uint32_t>& outIndices);

/* ---------------------------------------------------- flood-fill-nav-mesh */

struct FloodFillResult {
    /** in visit order */
    std::vector<NodeRef> reachable;
    /** in tile id, then poly order */
    std::vector<NodeRef> unreachable;
};

/** Breadth-first search over node links from the start refs. */
void floodFillNavMesh(const NavMesh& navMesh, const NodeRef* startNodeRefs, int startCount, FloodFillResult& out);

/* --------------------------------------------------------- chunky-tri-mesh */

/**
 * Spatial chunking of triangles, a binary
 * tree over the triangles' XZ bounds. Implemented in src/blocks/chunky_tri_mesh.cpp.
 */
namespace chunkyTriMesh {

struct ChunkyTriMeshNode {
    /** bounding box of this node in the XZ plane */
    Vec2 boundsMin{0, 0};
    Vec2 boundsMax{0, 0};
    /** leaves: index of the first triangle in `triangles`; internal nodes: negative escape index */
    int32_t index = 0;
    /** leaves: number of triangles in this chunk; internal nodes: 0 */
    int32_t count = 0;
};

struct ChunkyTriMesh {
    std::vector<ChunkyTriMeshNode> nodes;
    /** reordered triangle indices, 3 per triangle */
    std::vector<uint32_t> triangles;
    /** maximum triangles per leaf chunk */
    int32_t maxTrisPerChunk = 0;
};

/**
 * Builds the tree for an indexed mesh (indexCount counts indices). An empty mesh
 * yields a tree without nodes.
 */
void create(ChunkyTriMesh& out, const double* vertices, const uint32_t* indices, int indexCount, int trisPerChunk = 256);

/** Leaf node indices overlapping the XZ rectangle, in tree order */
void getChunksOverlappingRect(const ChunkyTriMesh& chunkyTriMesh, const Vec2& boundsMin, const Vec2& boundsMax,
                              std::vector<int32_t>& out);

/** Triangle indices (3 per triangle) of the chunks overlapping the XZ rectangle */
void getTrianglesInRect(const ChunkyTriMesh& chunkyTriMesh, const Vec2& boundsMin, const Vec2& boundsMax,
                        std::vector<uint32_t>& out);

/** Leaf node indices overlapping the XZ segment pq, in tree order */
void getChunksOverlappingSegment(const ChunkyTriMesh& chunkyTriMesh, const Vec2& p, const Vec2& q, std::vector<int32_t>& out);

} // namespace chunkyTriMesh

/* ------------------------------------------------- generate-solo-nav-mesh */

/**
 * Options for the solo pipeline. borderSize and maxVerticesPerPoly
 * must be whole numbers (maxVerticesPerPoly >= 3); the generators reject
 * other values.
 */
struct SoloNavMeshOptions {
    double cellSize = 0;
    double cellHeight = 0;
    double walkableRadiusVoxels = 0;
    double walkableRadiusWorld = 0;
    double walkableClimbVoxels = 0;
    double walkableClimbWorld = 0;
    double walkableHeightVoxels = 0;
    double walkableHeightWorld = 0;
    double walkableSlopeAngleDegrees = 0;
    double borderSize = 0;
    double minRegionArea = 0;
    double mergeRegionArea = 0;
    double maxSimplificationError = 0;
    double maxEdgeLength = 0;
    double maxVerticesPerPoly = 0;
    double detailSampleDistance = 0;
    double detailSampleMaxError = 0;
};

/**
 * Runs the solo pipeline and writes the tile params (everything buildTile reads)
 * into outTile; the BV tree and runtime fields are left alone. positionCount and
 * indexCount count numbers. Returns false, with an error in ctx, for input that
 * cannot be processed (empty mesh, out of range indices, invalid options).
 */
bool buildSoloNavMeshTile(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                          const SoloNavMeshOptions& options, NavMeshTile& outTile, BuildContext& ctx);

/** generateSoloNavMesh: resets outNavMesh, sets its origin / tile size, then builds and adds the tile */
bool generateSoloNavMesh(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                         const SoloNavMeshOptions& options, NavMesh& outNavMesh, BuildContext& ctx);

/* ------------------------------------------------ generate-tiled-nav-mesh */

/** Options for the tiled pipeline, see SoloNavMeshOptions */
struct TiledNavMeshOptions {
    double cellSize = 0;
    double cellHeight = 0;
    double tileSizeVoxels = 0;
    double tileSizeWorld = 0;
    double walkableRadiusVoxels = 0;
    double walkableRadiusWorld = 0;
    double walkableClimbVoxels = 0;
    double walkableClimbWorld = 0;
    double walkableHeightVoxels = 0;
    double walkableHeightWorld = 0;
    double walkableSlopeAngleDegrees = 0;
    double borderSize = 0;
    double minRegionArea = 0;
    double mergeRegionArea = 0;
    double maxSimplificationError = 0;
    double maxEdgeLength = 0;
    double maxVerticesPerPoly = 0;
    double detailSampleDistance = 0;
    double detailSampleMaxError = 0;
};

/**
 * Builds every non-empty tile, in tileX outer, tileY inner order, into
 * outTiles (cleared first). outOrigin receives the nav mesh origin (mesh bounds min).
 */
bool buildTiledNavMeshTiles(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                            const TiledNavMeshOptions& options, std::vector<std::unique_ptr<NavMeshTile>>& outTiles,
                            Vec3& outOrigin, BuildContext& ctx);

/** generateTiledNavMesh: resets outNavMesh, sets its origin / tile size, then builds and adds every tile */
bool generateTiledNavMesh(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                          const TiledNavMeshOptions& options, NavMesh& outNavMesh, BuildContext& ctx);

} // namespace navcat
