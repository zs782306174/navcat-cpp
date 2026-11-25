#include <algorithm>

#include "navcat/generators.h"

namespace navcat {

namespace {

inline bool isWhole(double v) { return std::isfinite(v) && std::floor(v) == v; }

/** rejects input the pipeline cannot process */
bool validateInput(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                   const TiledNavMeshOptions& options, BuildContext& ctx) {
    if (positions == nullptr || indices == nullptr || positionCount < 0 || positionCount % 3 != 0 || indexCount <= 0 ||
        indexCount % 3 != 0) {
        ctx.error("generateTiledNavMesh: expected a non-empty indexed triangle mesh");
        return false;
    }
    const uint32_t vertexCount = uint32_t(positionCount / 3);
    for (int i = 0; i < indexCount; i++) {
        if (indices[i] >= vertexCount) {
            ctx.error("generateTiledNavMesh: index " + std::to_string(indices[i]) + " is out of range");
            return false;
        }
    }
    if (!(options.cellSize > 0) || !(options.cellHeight > 0) || !std::isfinite(options.cellSize) ||
        !std::isfinite(options.cellHeight)) {
        ctx.error("generateTiledNavMesh: cellSize and cellHeight must be positive");
        return false;
    }
    if (!(options.tileSizeVoxels > 0) || !(options.tileSizeWorld > 0) || !std::isfinite(options.tileSizeVoxels) ||
        !std::isfinite(options.tileSizeWorld)) {
        ctx.error("generateTiledNavMesh: tileSizeVoxels and tileSizeWorld must be positive");
        return false;
    }
    if (!isWhole(options.borderSize) || options.borderSize < 0 || options.borderSize > 0x7fff) {
        ctx.error("generateTiledNavMesh: borderSize must be a whole number >= 0");
        return false;
    }
    if (!isWhole(options.maxVerticesPerPoly) || options.maxVerticesPerPoly < 3 || options.maxVerticesPerPoly > 0xffff) {
        ctx.error("generateTiledNavMesh: maxVerticesPerPoly must be a whole number >= 3");
        return false;
    }
    const double heightfieldSize = std::floor(options.tileSizeVoxels + options.borderSize * 2);
    if (!(heightfieldSize * heightfieldSize < 2147483648.0)) {
        ctx.error("generateTiledNavMesh: tile heightfield is too large");
        return false;
    }
    return true;
}

/** one set of intermediates, reused for every tile */
struct TileIntermediates {
    std::vector<int32_t> chunks;
    std::vector<uint8_t> triAreaIds;
    Heightfield heightfield;
    CompactHeightfield compactHeightfield;
    ContourSet contourSet;
    PolyMesh polyMesh;
    PolyMeshDetail polyMeshDetail;
};

void buildNavMeshTile(BuildContext& ctx, const double* positions, const chunkyTriMesh::ChunkyTriMesh& inputChunkyTriMesh,
                      const Box3& tileBounds, double cellSize, double cellHeight, int32_t borderSize,
                      double walkableSlopeAngleDegrees, double walkableClimbVoxels, double walkableHeightVoxels,
                      double walkableRadiusVoxels, double tileSizeVoxels, double minRegionArea, double mergeRegionArea,
                      double maxSimplificationError, double maxEdgeLength, int32_t maxVerticesPerPoly,
                      double detailSampleDistance, double detailSampleMaxError, TileIntermediates& out) {
    // Expand the heightfield bounding box by border size to find the extents of geometry we need to build this tile.
    //
    // This is done in order to make sure that the navmesh tiles connect correctly at the borders,
    // and the obstacles close to the border work correctly with the dilation process.
    // No polygons (or contours) will be created on the border area.

    /* 1. expand the tile bounds by the border size */

    Box3 expandedTileBounds = tileBounds;

    expandedTileBounds[0] -= borderSize * cellSize;
    expandedTileBounds[2] -= borderSize * cellSize;

    expandedTileBounds[3] += borderSize * cellSize;
    expandedTileBounds[5] += borderSize * cellSize;

    /* 2. query chunks overlapping the tile bounds */

    const Vec2 tbmin{expandedTileBounds[0], expandedTileBounds[2]};
    const Vec2 tbmax{expandedTileBounds[3], expandedTileBounds[5]};

    chunkyTriMesh::getChunksOverlappingRect(inputChunkyTriMesh, tbmin, tbmax, out.chunks);

    /* 3. create heightfield for rasterization */

    const double heightfieldWidth = std::floor(tileSizeVoxels + borderSize * 2);
    const double heightfieldHeight = std::floor(tileSizeVoxels + borderSize * 2);

    Heightfield& heightfield = out.heightfield;
    createHeightfield(heightfield, int32_t(heightfieldWidth), int32_t(heightfieldHeight), expandedTileBounds, cellSize,
                      cellHeight);

    /* 4. allocate triAreaIds for max chunk size */

    std::vector<uint8_t>& triAreaIds = out.triAreaIds;
    triAreaIds.assign(size_t(inputChunkyTriMesh.maxTrisPerChunk), 0);

    /* 5. rasterize triangles chunk by chunk */

    for (const int32_t chunkIndex : out.chunks) {
        const chunkyTriMesh::ChunkyTriMeshNode& node = inputChunkyTriMesh.nodes[size_t(chunkIndex)];
        const size_t startIdx = size_t(node.index) * 3;
        const int triangleCount = node.count;

        // this chunk's triangles
        const uint32_t* chunkTriangles = inputChunkyTriMesh.triangles.data() + startIdx;

        // Reset and mark walkable triangles for this chunk
        std::fill(triAreaIds.begin(), triAreaIds.end(), uint8_t(0));
        markWalkableTriangles(positions, chunkTriangles, triangleCount * 3, triAreaIds.data(), walkableSlopeAngleDegrees);

        // Rasterize this chunk's triangles
        rasterizeTriangles(ctx, heightfield, positions, chunkTriangles, triangleCount * 3, triAreaIds.data(),
                           walkableClimbVoxels);
    }

    /* 6. filter walkable surfaces */

    filterLowHangingWalkableObstacles(heightfield, walkableClimbVoxels);
    filterLedgeSpans(heightfield, walkableHeightVoxels, walkableClimbVoxels);
    filterWalkableLowHeightSpans(heightfield, walkableHeightVoxels);

    /* 7. build the compact heightfield */

    CompactHeightfield& compactHeightfield = out.compactHeightfield;
    buildCompactHeightfield(ctx, walkableHeightVoxels, walkableClimbVoxels, heightfield, compactHeightfield);

    /* 8. erode the walkable area by the agent radius / walkable radius */

    erodeWalkableArea(walkableRadiusVoxels, compactHeightfield);

    /* 9. prepare for region partitioning by calculating a distance field along the walkable surface */

    buildDistanceField(compactHeightfield);

    /* 10. partition the walkable surface into simple regions without holes */

    buildRegions(ctx, compactHeightfield, borderSize, minRegionArea, mergeRegionArea);

    /* 11. trace and simplify region contours */

    buildContours(ctx, compactHeightfield, maxSimplificationError, maxEdgeLength, CONTOUR_TESS_WALL_EDGES, out.contourSet);

    /* 12. build polygons mesh from contours */

    PolyMesh& polyMesh = out.polyMesh;
    buildPolyMesh(ctx, out.contourSet, maxVerticesPerPoly, polyMesh);

    for (int32_t polyIndex = 0; polyIndex < polyMesh.nPolys; polyIndex++) {
        if (polyMesh.areas[size_t(polyIndex)] == WALKABLE_AREA) {
            polyMesh.areas[size_t(polyIndex)] = 0;
        }

        if (polyMesh.areas[size_t(polyIndex)] == 0) {
            polyMesh.flags[size_t(polyIndex)] = 1;
        }
    }

    /* 13. create detail mesh which allows to access approximate height on each polygon */

    buildPolyMeshDetail(ctx, polyMesh, compactHeightfield, detailSampleDistance, detailSampleMaxError, out.polyMeshDetail);
}

} // namespace

bool buildTiledNavMeshTiles(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                            const TiledNavMeshOptions& options, std::vector<std::unique_ptr<NavMeshTile>>& outTiles,
                            Vec3& outOrigin, BuildContext& ctx) {
    outTiles.clear();

    if (!validateInput(positions, positionCount, indices, indexCount, options, ctx)) {
        return false;
    }

    /* 0. define generation parameters */

    const double cellSize = options.cellSize;
    const double cellHeight = options.cellHeight;
    const double tileSizeVoxels = options.tileSizeVoxels;
    const double tileSizeWorld = options.tileSizeWorld;
    const double walkableRadiusVoxels = options.walkableRadiusVoxels;
    const double walkableRadiusWorld = options.walkableRadiusWorld;
    const double walkableClimbVoxels = options.walkableClimbVoxels;
    const double walkableClimbWorld = options.walkableClimbWorld;
    const double walkableHeightVoxels = options.walkableHeightVoxels;
    const double walkableHeightWorld = options.walkableHeightWorld;
    const double walkableSlopeAngleDegrees = options.walkableSlopeAngleDegrees;
    const int32_t borderSize = int32_t(options.borderSize);
    const double minRegionArea = options.minRegionArea;
    const double mergeRegionArea = options.mergeRegionArea;
    const double maxSimplificationError = options.maxSimplificationError;
    const double maxEdgeLength = options.maxEdgeLength;
    const int32_t maxVerticesPerPoly = int32_t(options.maxVerticesPerPoly);
    const double detailSampleDistance = options.detailSampleDistance;
    const double detailSampleMaxError = options.detailSampleMaxError;

    /* 1. calculate mesh bounds */

    Box3 meshBounds;
    calculateMeshBounds(meshBounds, positions, indices, indexCount);
    Vec2 gridSize;
    calculateGridSize(gridSize, meshBounds, cellSize);

    box3::min(outOrigin, meshBounds);

    /* 2. build chunky tri mesh for efficient spatial queries */

    chunkyTriMesh::ChunkyTriMesh inputChunkyTriMesh;
    chunkyTriMesh::create(inputChunkyTriMesh, positions, indices, indexCount);

    /* 3. generate tiles */

    const double nTilesX = std::floor((gridSize[0] + tileSizeVoxels - 1) / tileSizeVoxels);
    const double nTilesY = std::floor((gridSize[1] + tileSizeVoxels - 1) / tileSizeVoxels);

    TileIntermediates intermediates;

    for (int32_t tileX = 0; tileX < nTilesX; tileX++) {
        for (int32_t tileY = 0; tileY < nTilesY; tileY++) {
            const Box3 tileBounds{
                meshBounds[0] + tileX * tileSizeWorld,       meshBounds[1], meshBounds[2] + tileY * tileSizeWorld,
                meshBounds[0] + (tileX + 1) * tileSizeWorld, meshBounds[4], meshBounds[2] + (tileY + 1) * tileSizeWorld,
            };

            buildNavMeshTile(ctx, positions, inputChunkyTriMesh, tileBounds, cellSize, cellHeight, borderSize,
                             walkableSlopeAngleDegrees, walkableClimbVoxels, walkableHeightVoxels, walkableRadiusVoxels,
                             tileSizeVoxels, minRegionArea, mergeRegionArea, maxSimplificationError, maxEdgeLength,
                             maxVerticesPerPoly, detailSampleDistance, detailSampleMaxError, intermediates);

            const PolyMesh& polyMesh = intermediates.polyMesh;

            if (polyMesh.vertices.empty()) continue;

            std::unique_ptr<NavMeshTile> tile(new NavMeshTile());

            polyMeshToTilePolys(polyMesh, *tile);
            polyMeshDetailToTileDetailMesh(intermediates.polyMeshDetail, *tile);

            tile->bounds = polyMesh.bounds;
            tile->tileX = tileX;
            tile->tileY = tileY;
            tile->tileLayer = 0;
            tile->cellSize = cellSize;
            tile->cellHeight = cellHeight;
            tile->walkableHeight = walkableHeightWorld;
            tile->walkableRadius = walkableRadiusWorld;
            tile->walkableClimb = walkableClimbWorld;

            outTiles.push_back(std::move(tile));
        }
    }

    return true;
}

bool generateTiledNavMesh(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                          const TiledNavMeshOptions& options, NavMesh& outNavMesh, BuildContext& ctx) {
    std::vector<std::unique_ptr<NavMeshTile>> tiles;
    Vec3 origin{0, 0, 0};
    if (!buildTiledNavMeshTiles(positions, positionCount, indices, indexCount, options, tiles, origin, ctx)) {
        return false;
    }

    outNavMesh = NavMesh();
    outNavMesh.tileWidth = options.tileSizeWorld;
    outNavMesh.tileHeight = options.tileSizeWorld;
    outNavMesh.origin = origin;

    for (std::unique_ptr<NavMeshTile>& tile : tiles) {
        buildTile(*tile);
        addTile(outNavMesh, std::move(tile));
    }

    return true;
}

} // namespace navcat
