#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "navcat/math.h"
#include "navcat/nav_mesh.h"

namespace navcat {

/* ---------------------------------------------------------- build-context */

enum class BuildContextLogType : int32_t {
    INFO = 0,
    WARNING = 1,
    ERROR = 2,
};

struct BuildContextLog {
    BuildContextLogType type = BuildContextLogType::INFO;
    std::string message;
};

/** BuildContextState without the timers */
struct BuildContext {
    std::vector<BuildContextLog> logs;

    void info(std::string message);
    void warn(std::string message);
    void error(std::string message);
};

/* ----------------------------------------------------------------- common */

/** Direction offsets for 4-directional neighbour access, DIR_OFFSETS[dir] = {dx, dz} */
constexpr int32_t DIR_OFFSETS[4][2] = {
    {-1, 0}, // x-
    {0, 1},  // z+
    {1, 0},  // x+
    {0, -1}, // z-
};

inline int32_t getDirOffsetX(int32_t dir) { return DIR_OFFSETS[dir & 0x03][0]; }
inline int32_t getDirOffsetY(int32_t dir) { return DIR_OFFSETS[dir & 0x03][1]; }

inline int32_t getDirForOffset(int32_t x, int32_t y) {
    for (int32_t i = 0; i < 4; i++) {
        if (DIR_OFFSETS[i][0] == x && DIR_OFFSETS[i][1] == y) return i;
    }
    return 0; // default to North if no match
}

constexpr int32_t AXIS_X = 0;
constexpr int32_t AXIS_Y = 1;
constexpr int32_t AXIS_Z = 2;

constexpr int32_t MULTIPLE_REGS = 0;
constexpr int32_t BORDER_VERTEX = 0x10000;
constexpr int32_t CONTOUR_REG_MASK = 0xffff;
constexpr int32_t AREA_BORDER = 0x20000;

constexpr int32_t NULL_AREA = 0;
constexpr int32_t WALKABLE_AREA = 1;
constexpr int32_t BORDER_REG = 0x8000;

constexpr int32_t NOT_CONNECTED = 0x3f; // 63
constexpr int32_t MAX_HEIGHT = 0xffff;
constexpr int32_t MAX_LAYERS = NOT_CONNECTED - 1;

/* ---------------------------------------------------- input-triangle-mesh */

/**
 * Sets outTriAreaIds[i] = WALKABLE_AREA for every triangle whose slope is below
 * walkableSlopeAngle (degrees). Other entries are left untouched.
 * indexCount counts indices, not triangles.
 */
void markWalkableTriangles(const double* inVertices, const uint32_t* inIndices, int indexCount, uint8_t* outTriAreaIds,
                           double walkableSlopeAngle = 45.0);

/** Bounds of the indexed vertices. Empty input gives min = +Infinity, max = -Infinity */
Box3& calculateMeshBounds(Box3& outBounds, const double* inVertices, const uint32_t* inIndices, int indexCount);

/* ------------------------------------------------------------ heightfield */

struct HeightfieldSpan {
    /** the lower limit of the span */
    int32_t min = 0;
    /** the upper limit of the span */
    int32_t max = 0;
    /** the area id assigned to the span */
    int32_t area = 0;
    /** pool index of the next span in the column, -1 for none */
    int32_t next = -1;
};

struct Heightfield {
    /** the width of the heightfield (along x axis in cell units) */
    int32_t width = 0;
    /** the height of the heightfield (along z axis in cell units) */
    int32_t height = 0;
    /** the bounds in world space */
    Box3 bounds{0, 0, 0, 0, 0, 0};
    /** the vertical size of each cell (minimum increment along y) */
    double cellHeight = 0;
    /** the horizontal size of each cell (minimum increment along x and z) */
    double cellSize = 0;
    /** pool index of the first span of each column (width*height), -1 for an empty column */
    std::vector<int32_t> spans;
    /** span storage, linked through HeightfieldSpan::next */
    std::vector<HeightfieldSpan> spanPool;
    /** head of the free list of released pool entries, -1 for none */
    int32_t freeSpan = -1;
};

/** Math.floor(extent / cellSize + 0.5) along x and z */
Vec2& calculateGridSize(Vec2& outGridSize, const Box3& bounds, double cellSize);

/** Resets `out` to an empty width*height heightfield, keeping its allocations */
void createHeightfield(Heightfield& out, int32_t width, int32_t height, const Box3& bounds, double cellSize, double cellHeight);

/** Adds a span, merging it with any overlapping spans in the column */
bool addHeightfieldSpan(Heightfield& heightfield, int32_t x, int32_t z, int32_t min, int32_t max, int32_t areaID,
                        double flagMergeThreshold);

/** Rasterizes indexed triangles. indexCount counts indices; triAreaIds holds one id per triangle */
bool rasterizeTriangles(BuildContext& ctx, Heightfield& heightfield, const double* vertices, const uint32_t* indices,
                        int indexCount, const uint8_t* triAreaIds, double flagMergeThreshold = 1);

void filterLowHangingWalkableObstacles(Heightfield& heightfield, double walkableClimb);
void filterLedgeSpans(Heightfield& heightfield, double walkableHeight, double walkableClimb);
void filterWalkableLowHeightSpans(Heightfield& heightfield, double walkableHeight);

/* ---------------------------------------------------- compact-heightfield */

struct CompactHeightfieldSpan {
    /** the lower extent of the span, measured from the heightfield's base */
    int32_t y = 0;
    /** the id of the region the span belongs to, or zero if not in a region */
    int32_t region = 0;
    /** packed neighbour connection data, 6 bits per direction */
    int32_t con = 0;
    /** the height of the span, measured from y */
    int32_t h = 0;
};

struct CompactHeightfieldCell {
    /** index to the first span in the column */
    int32_t index = 0;
    /** number of spans in the column */
    int32_t count = 0;
};

struct CompactHeightfield {
    int32_t width = 0;
    int32_t height = 0;
    int32_t spanCount = 0;
    double walkableHeightVoxels = 0;
    double walkableClimbVoxels = 0;
    /** the AABB border size used during the build of the heightfield */
    int32_t borderSize = 0;
    /** the maximum distance value of any span within the heightfield */
    int32_t maxDistance = 0;
    /** the maximum region id of any span within the heightfield */
    int32_t maxRegions = 0;
    Box3 bounds{0, 0, 0, 0, 0, 0};
    double cellSize = 0;
    double cellHeight = 0;
    /** width*height cells */
    std::vector<CompactHeightfieldCell> cells;
    /** spanCount spans */
    std::vector<CompactHeightfieldSpan> spans;
    /** area id per span */
    std::vector<uint8_t> areas;
    /** distance field value per span */
    std::vector<uint16_t> distances;
};

inline void setCon(CompactHeightfieldSpan& span, int32_t dir, int32_t layerIndex) {
    const int32_t shift = dir * 6; // 6 bits per direction
    const int32_t mask = 0x3f << shift;
    span.con = (span.con & ~mask) | ((layerIndex & 0x3f) << shift);
}

inline int32_t getCon(const CompactHeightfieldSpan& span, int32_t dir) {
    const int32_t shift = dir * 6;
    return (span.con >> shift) & 0x3f;
}

void buildCompactHeightfield(BuildContext& ctx, double walkableHeightVoxels, double walkableClimbVoxels,
                             const Heightfield& heightfield, CompactHeightfield& out);

void erodeWalkableArea(double walkableRadiusVoxels, CompactHeightfield& compactHeightfield);

/* -------------------------------------------- compact-heightfield-regions */

void buildDistanceField(CompactHeightfield& compactHeightfield);

/** Watershed partitioning. Returns false (and leaves span regions untouched) on region id overflow */
bool buildRegions(BuildContext& ctx, CompactHeightfield& compactHeightfield, int32_t borderSize, double minRegionArea,
                  double mergeRegionArea);

/* ------------------------------------------------------------ contour-set */

enum ContourBuildFlags : int32_t {
    /** tessellate solid (impassable) edges during contour simplification */
    CONTOUR_TESS_WALL_EDGES = 0x01,
    /** tessellate edges between areas during contour simplification */
    CONTOUR_TESS_AREA_EDGES = 0x02,
};

/**
 * A simplified contour. Its vertices are ContourSet::vertices[vertBase * 4,
 * (vertBase + nVertices) * 4) as (x, y, z, flags). The raw (unsimplified)
 * contour is not stored.
 */
struct Contour {
    int32_t vertBase = 0;
    int32_t nVertices = 0;
    /** the region id of the contour */
    int32_t reg = 0;
    /** the area id of the contour */
    int32_t area = 0;
};

struct ContourSet {
    std::vector<Contour> contours;
    /** vertex storage for all contours, 4 ints per vertex */
    std::vector<int32_t> vertices;
    Box3 bounds{0, 0, 0, 0, 0, 0};
    double cellSize = 0;
    double cellHeight = 0;
    int32_t width = 0;
    int32_t height = 0;
    int32_t borderSize = 0;
    double maxError = 0;

    const int32_t* contourVertices(const Contour& contour) const { return vertices.data() + size_t(contour.vertBase) * 4; }
};

void buildContours(BuildContext& ctx, const CompactHeightfield& compactHeightfield, double maxSimplificationError,
                   double maxEdgeLength, int32_t buildFlags, ContourSet& out);

/* -------------------------------------------------------------- poly-mesh */

struct PolyMesh {
    /** the mesh vertices in voxel units, (x, y, z) * nVertices */
    std::vector<int32_t> vertices;
    /** polygon vertex indices, nPolys * maxVerticesPerPoly, unused slots are MESH_NULL_IDX */
    std::vector<int32_t> polys;
    std::vector<int32_t> regions;
    std::vector<int32_t> flags;
    std::vector<int32_t> areas;
    int32_t nVertices = 0;
    int32_t nPolys = 0;
    int32_t maxVerticesPerPoly = 0;
    Box3 bounds{0, 0, 0, 0, 0, 0};
    int32_t localWidth = 0;
    int32_t localHeight = 0;
    double cellSize = 0;
    double cellHeight = 0;
    int32_t borderSize = 0;
    double maxEdgeError = 0;
};

void buildPolyMesh(BuildContext& ctx, const ContourSet& contourSet, int32_t maxVerticesPerPoly, PolyMesh& out);

/* ------------------------------------------------------- poly-mesh-detail */

struct PolyMeshDetail {
    /** per poly: [verticesBase, verticesCount, trianglesBase, trianglesCount] */
    std::vector<int32_t> meshes;
    /** world space vertices, 3 doubles each */
    std::vector<double> vertices;
    /** 4 ints per triangle: 3 local vertex indices and the edge flags */
    std::vector<int32_t> triangles;
    int32_t nMeshes = 0;
    int32_t nVertices = 0;
    int32_t nTriangles = 0;
};

void buildPolyMeshDetail(BuildContext& ctx, const PolyMesh& polyMesh, const CompactHeightfield& compactHeightfield,
                         double sampleDist, double sampleMaxError, PolyMeshDetail& out);

/* -------------------------------------------------------- poly-neighbours */

/**
 * Fills tile.polyNeis for tile.polys / tile.polyVerts / tile.vertices.
 * With borderSize > 0, unconnected edges lying on the min/max x or z lines are
 * marked as portals.
 */
void buildPolyNeighbours(NavMeshTile& tile, double borderSize, double minX, double minZ, double maxX, double maxZ);

/* ---------------------------------------------------------- nav-mesh-tile */

/** Writes tile.vertices (world space), tile.polys, tile.polyVerts and tile.polyNeis */
void polyMeshToTilePolys(const PolyMesh& polyMesh, NavMeshTile& outTile);

struct ExternalPolygon {
    std::vector<int32_t> vertices;
    uint32_t flags = 0;
    int32_t area = 0;
};

/**
 * Builds tile polys from external polygons. `vertices` are world space,
 * positionCount counts doubles. Writes tile.vertices, tile.polys,
 * tile.polyVerts and tile.polyNeis.
 */
void polygonsToNavMeshTilePolys(const ExternalPolygon* polygons, int polygonCount, const double* vertices, int positionCount,
                                double borderSize, const Box3& bounds, NavMeshTile& outTile);

/** Fan triangulates tile.polys into tile.detailMeshes / detailTriangles (no detail vertices) */
void polysToTileDetailMesh(NavMeshTile& tile);

/** Converts a detail mesh for tile.polys into tile.detailMeshes / detailVertices / detailTriangles */
void polyMeshDetailToTileDetailMesh(const PolyMeshDetail& polyMeshDetail, NavMeshTile& tile);

} // namespace navcat
