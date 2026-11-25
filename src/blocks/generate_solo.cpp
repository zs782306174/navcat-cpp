#include "navcat/generators.h"

namespace navcat {

namespace {

inline bool isWhole(double v) { return std::isfinite(v) && std::floor(v) == v; }

/** rejects input the pipeline cannot process */
bool validateInput(const double* positions, int positionCount, const uint32_t* indices, int indexCount, double cellSize,
                   double cellHeight, double borderSize, double maxVerticesPerPoly, BuildContext& ctx) {
    if (positions == nullptr || indices == nullptr || positionCount < 0 || positionCount % 3 != 0 || indexCount <= 0 ||
        indexCount % 3 != 0) {
        ctx.error("generateSoloNavMesh: expected a non-empty indexed triangle mesh");
        return false;
    }
    const uint32_t vertexCount = uint32_t(positionCount / 3);
    for (int i = 0; i < indexCount; i++) {
        if (indices[i] >= vertexCount) {
            ctx.error("generateSoloNavMesh: index " + std::to_string(indices[i]) + " is out of range");
            return false;
        }
    }
    if (!(cellSize > 0) || !(cellHeight > 0) || !std::isfinite(cellSize) || !std::isfinite(cellHeight)) {
        ctx.error("generateSoloNavMesh: cellSize and cellHeight must be positive");
        return false;
    }
    if (!isWhole(borderSize) || borderSize < 0 || borderSize > 0x7fff) {
        ctx.error("generateSoloNavMesh: borderSize must be a whole number >= 0");
        return false;
    }
    if (!isWhole(maxVerticesPerPoly) || maxVerticesPerPoly < 3 || maxVerticesPerPoly > 0xffff) {
        ctx.error("generateSoloNavMesh: maxVerticesPerPoly must be a whole number >= 3");
        return false;
    }
    return true;
}

} // namespace

bool buildSoloNavMeshTile(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                          const SoloNavMeshOptions& options, NavMeshTile& outTile, BuildContext& ctx) {
    /* 1. gather inputs and options */

    const double cellSize = options.cellSize;
    const double cellHeight = options.cellHeight;
    const double walkableRadiusVoxels = options.walkableRadiusVoxels;
    const double walkableRadiusWorld = options.walkableRadiusWorld;
    const double walkableClimbVoxels = options.walkableClimbVoxels;
    const double walkableClimbWorld = options.walkableClimbWorld;
    const double walkableHeightVoxels = options.walkableHeightVoxels;
    const double walkableHeightWorld = options.walkableHeightWorld;
    const double walkableSlopeAngleDegrees = options.walkableSlopeAngleDegrees;
    const double minRegionArea = options.minRegionArea;
    const double mergeRegionArea = options.mergeRegionArea;
    const double maxSimplificationError = options.maxSimplificationError;
    const double maxEdgeLength = options.maxEdgeLength;
    const double detailSampleDistance = options.detailSampleDistance;
    const double detailSampleMaxError = options.detailSampleMaxError;

    if (!validateInput(positions, positionCount, indices, indexCount, cellSize, cellHeight, options.borderSize,
                       options.maxVerticesPerPoly, ctx)) {
        return false;
    }

    const int32_t borderSize = int32_t(options.borderSize);
    const int32_t maxVerticesPerPoly = int32_t(options.maxVerticesPerPoly);

    /* 2. mark walkable triangles */

    std::vector<uint8_t> triAreaIds(size_t(indexCount / 3), 0);
    markWalkableTriangles(positions, indices, indexCount, triAreaIds.data(), walkableSlopeAngleDegrees);

    /* 3. rasterize the triangles to a voxel heightfield */

    Box3 bounds;
    calculateMeshBounds(bounds, positions, indices, indexCount);
    Vec2 gridSize;
    calculateGridSize(gridSize, bounds, cellSize);

    if (!(gridSize[0] >= 0 && gridSize[1] >= 0 && gridSize[0] * gridSize[1] < 2147483648.0)) {
        ctx.error("generateSoloNavMesh: heightfield grid is too large");
        return false;
    }

    Heightfield heightfield;
    createHeightfield(heightfield, int32_t(gridSize[0]), int32_t(gridSize[1]), bounds, cellSize, cellHeight);

    rasterizeTriangles(ctx, heightfield, positions, indices, indexCount, triAreaIds.data(), walkableClimbVoxels);

    /* 4. filter walkable surfaces */

    // Once all geoemtry is rasterized, we do initial pass of filtering to
    // remove unwanted overhangs caused by the conservative rasterization
    // as well as filter spans where the character cannot possibly stand.
    filterLowHangingWalkableObstacles(heightfield, walkableClimbVoxels);
    filterLedgeSpans(heightfield, walkableHeightVoxels, walkableClimbVoxels);
    filterWalkableLowHeightSpans(heightfield, walkableHeightVoxels);

    /* 5. compact the heightfield */

    CompactHeightfield compactHeightfield;
    buildCompactHeightfield(ctx, walkableHeightVoxels, walkableClimbVoxels, heightfield, compactHeightfield);

    /* 6. erode the walkable area by the agent radius / walkable radius */

    erodeWalkableArea(walkableRadiusVoxels, compactHeightfield);

    /* 7. prepare for region partitioning by calculating a distance field along the walkable surface */

    buildDistanceField(compactHeightfield);

    /* 8. partition the walkable surface into simple regions without holes (watershed) */

    // the result is ignored; on failure the spans keep region 0 and the mesh comes out empty
    buildRegions(ctx, compactHeightfield, borderSize, minRegionArea, mergeRegionArea);

    /* 9. trace and simplify region contours */

    ContourSet contourSet;
    buildContours(ctx, compactHeightfield, maxSimplificationError, maxEdgeLength, CONTOUR_TESS_WALL_EDGES, contourSet);

    /* 10. build polygons mesh from contours */

    PolyMesh polyMesh;
    buildPolyMesh(ctx, contourSet, maxVerticesPerPoly, polyMesh);

    for (int32_t polyIndex = 0; polyIndex < polyMesh.nPolys; polyIndex++) {
        if (polyMesh.areas[size_t(polyIndex)] == WALKABLE_AREA) {
            polyMesh.areas[size_t(polyIndex)] = 0;
        }

        if (polyMesh.areas[size_t(polyIndex)] == 0) {
            polyMesh.flags[size_t(polyIndex)] = 1;
        }
    }

    /* 11. create detail mesh which allows to access approximate height on each polygon */

    PolyMeshDetail polyMeshDetail;
    buildPolyMeshDetail(ctx, polyMesh, compactHeightfield, detailSampleDistance, detailSampleMaxError, polyMeshDetail);

    /* 12. tile params */

    polyMeshToTilePolys(polyMesh, outTile);
    polyMeshDetailToTileDetailMesh(polyMeshDetail, outTile);

    outTile.bounds = polyMesh.bounds;
    outTile.tileX = 0;
    outTile.tileY = 0;
    outTile.tileLayer = 0;
    outTile.cellSize = cellSize;
    outTile.cellHeight = cellHeight;
    outTile.walkableHeight = walkableHeightWorld;
    outTile.walkableRadius = walkableRadiusWorld;
    outTile.walkableClimb = walkableClimbWorld;

    return true;
}

bool generateSoloNavMesh(const double* positions, int positionCount, const uint32_t* indices, int indexCount,
                         const SoloNavMeshOptions& options, NavMesh& outNavMesh, BuildContext& ctx) {
    std::unique_ptr<NavMeshTile> tile(new NavMeshTile());
    if (!buildSoloNavMeshTile(positions, positionCount, indices, indexCount, options, *tile, ctx)) {
        return false;
    }

    /* create a single tile nav mesh */

    outNavMesh = NavMesh();
    outNavMesh.tileWidth = tile->bounds[3] - tile->bounds[0];
    outNavMesh.tileHeight = tile->bounds[5] - tile->bounds[2];
    box3::min(outNavMesh.origin, tile->bounds);

    buildTile(*tile);

    addTile(outNavMesh, std::move(tile));

    return true;
}

} // namespace navcat
