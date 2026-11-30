#pragma once

#include <array>
#include <memory>
#include <unordered_map>
#include <vector>

#include "navcat/math.h"

namespace navcat {

/* ---------------------------------------------------------------- NodeRef */

/**
 * 52 bit layout: bit 0 type, bits 1..31 node index,
 * bits 32..51 sequence. Values are exactly representable as a double, which
 * is how they cross the JS boundary.
 */
using NodeRef = uint64_t;

/** -1 (all bits set) marks an invalid ref and also stands for "no ref". */
constexpr NodeRef INVALID_NODE_REF = ~uint64_t(0);

enum class NodeType : uint8_t {
    /** a standard ground convex polygon that is part of the surface of the mesh */
    POLY = 0,
    /** an off-mesh connection (never produced) */
    OFFMESH = 1,
};

constexpr uint32_t MAX_SEQUENCE = (1u << 20) - 1;

inline NodeRef serNodeRef(NodeType type, uint32_t nodeIndex, uint32_t sequence) {
    return (NodeRef(type) & 1) | (NodeRef(nodeIndex & 0x7fffffffu) << 1) | (NodeRef(sequence & MAX_SEQUENCE) << 32);
}

inline NodeType getNodeRefType(NodeRef ref) { return NodeType(ref & 1); }
inline uint32_t getNodeRefIndex(NodeRef ref) { return uint32_t(ref >> 1) & 0x7fffffffu; }
inline uint32_t getNodeRefSequence(NodeRef ref) { return uint32_t(ref >> 32) & MAX_SEQUENCE; }

/* -------------------------------------------------------------- constants */

/** marks an unused vertex / neighbour slot */
constexpr int32_t MESH_NULL_IDX = -1;
/** an edge of a poly that links to a neighbouring tile, low byte holds the side */
constexpr int32_t POLY_NEIS_FLAG_EXT_LINK = 0x8000;
constexpr int32_t POLY_NEIS_FLAG_EXT_LINK_DIR_MASK = 0xff;
/** detail triangle edge flag: the edge lies on the poly boundary */
constexpr int32_t DETAIL_EDGE_BOUNDARY = 0x1;

/* ------------------------------------------------------------- index pool */

/** LIFO index pool: released indices are reused first, in reverse release order */
struct IndexPool {
    std::vector<int32_t> free;
    int32_t counter = 0;

    int32_t request() {
        if (!free.empty()) {
            const int32_t index = free.back();
            free.pop_back();
            return index;
        }
        return counter++;
    }

    void release(int32_t index) { free.push_back(index); }
};

/* ------------------------------------------------------------- data model */

struct NavMesh;

/**
 * A tile polygon. Vertex indices and neighbour values live in the tile's
 * flat `polyVerts` / `polyNeis` arrays at [vertBase, vertBase + vertCount).
 */
struct NavMeshPoly {
    int32_t vertBase = 0;
    int32_t vertCount = 0;
    /** user defined flags */
    uint32_t flags = 0;
    /** user defined area id */
    int32_t area = 0;
};

struct NavMeshPolyDetail {
    /** offset of the poly's unique detail vertices in NavMeshTile::detailVertices (in vertices, not doubles) */
    int32_t verticesBase = 0;
    /** offset of the poly's triangles in NavMeshTile::detailTriangles (in triangles, 4 ints each) */
    int32_t trianglesBase = 0;
    int32_t verticesCount = 0;
    int32_t trianglesCount = 0;
};

struct NavMeshBvNode {
    /** quantised bounds relative to the tile bounds (not rounded) */
    Box3 bounds{0, 0, 0, 0, 0, 0};
    /** poly index for leaves, negative escape index for internal nodes */
    int32_t i = 0;
};

struct NavMeshTile {
    /* runtime fields, assigned by addTile */
    int32_t id = -1;
    int32_t sequence = -1;
    /** poly index to global node index */
    std::vector<int32_t> polyNodes;

    /* built by buildTile */
    std::vector<NavMeshBvNode> bvNodes;
    double bvQuantFactor = 0;

    /* tile params */
    int32_t tileX = 0;
    int32_t tileY = 0;
    int32_t tileLayer = 0;
    Box3 bounds{0, 0, 0, 0, 0, 0};
    /** world space vertices, 3 doubles each */
    std::vector<double> vertices;
    std::vector<NavMeshPoly> polys;
    std::vector<int32_t> polyVerts;
    /** packed neighbour data per edge: 0 = border, i + 1 = internal poly i, POLY_NEIS_FLAG_EXT_LINK | side = portal */
    std::vector<int32_t> polyNeis;
    /** one entry per poly */
    std::vector<NavMeshPolyDetail> detailMeshes;
    /** world space detail vertices, 3 doubles each */
    std::vector<double> detailVertices;
    /** 4 ints per triangle: 3 vertex indices (poly vertex if < vertCount, else detail vertex) and edge flags */
    std::vector<int32_t> detailTriangles;

    double cellSize = 0;
    double cellHeight = 0;
    double walkableHeight = 0;
    double walkableRadius = 0;
    double walkableClimb = 0;

    const int32_t* polyVertsOf(const NavMeshPoly& poly) const { return polyVerts.data() + poly.vertBase; }
    const int32_t* polyNeisOf(const NavMeshPoly& poly) const { return polyNeis.data() + poly.vertBase; }
};

struct NavMeshNode {
    bool allocated = false;
    int32_t index = -1;
    /** packed type, index, sequence; 0 until the node is allocated */
    NodeRef ref = 0;
    /** link indices in insertion order */
    std::vector<int32_t> links;
    /** poly flags; released nodes hold 0xffffffff */
    uint32_t flags = 0;
    int32_t area = 0;
    NodeType type = NodeType::POLY;
    int32_t tileId = -1;
    int32_t polyIndex = -1;
    int32_t offMeshConnectionId = -1;
};

struct NavMeshLink {
    bool allocated = false;
    int32_t index = -1;
    int32_t fromNodeIndex = -1;
    NodeRef fromNodeRef = INVALID_NODE_REF;
    int32_t toNodeIndex = -1;
    NodeRef toNodeRef = INVALID_NODE_REF;
    /** index of the polygon edge that owns this link */
    int32_t edge = 0;
    /** 0xff for internal links, otherwise the tile side */
    int32_t side = 0;
    /** portal interval along the edge, Math.round(t * 255) */
    int32_t bmin = 0;
    int32_t bmax = 0;
};

struct TilePositionKey {
    int32_t x, y, layer;
    bool operator==(const TilePositionKey& o) const { return x == o.x && y == o.y && layer == o.layer; }
};

struct TileColumnKey {
    int32_t x, y;
    bool operator==(const TileColumnKey& o) const { return x == o.x && y == o.y; }
};

struct TilePositionKeyHash {
    size_t operator()(const TilePositionKey& k) const {
        uint64_t h = (uint64_t(uint32_t(k.x)) * 0x9E3779B97F4A7C15ull) ^ (uint64_t(uint32_t(k.y)) * 0xC2B2AE3D27D4EB4Full) ^
                     (uint64_t(uint32_t(k.layer)) * 0x165667B19E3779F9ull);
        return size_t(h ^ (h >> 29));
    }
};

struct TileColumnKeyHash {
    size_t operator()(const TileColumnKey& k) const {
        uint64_t h = (uint64_t(uint32_t(k.x)) * 0x9E3779B97F4A7C15ull) ^ (uint64_t(uint32_t(k.y)) * 0xC2B2AE3D27D4EB4Full);
        return size_t(h ^ (h >> 29));
    }
};

/** A navigation mesh based on tiles of convex polygons */
struct NavMesh {
    /** incremented when tiles change */
    uint32_t revision = 0;

    Vec3 origin{0, 0, 0};
    double tileWidth = 0;
    double tileHeight = 0;

    /** global nodes, indexed by node index. Do not hold references across tile changes */
    std::vector<NavMeshNode> nodes;
    /** global links. Check `allocated` for whether the link is in use */
    std::vector<NavMeshLink> links;
    /** tiles indexed by tile id, null for free ids. Iterate in index order */
    std::vector<std::unique_ptr<NavMeshTile>> tiles;

    std::unordered_map<TilePositionKey, int32_t, TilePositionKeyHash> tilePositionToTileId;
    /** tile ids per column, in insertion order */
    std::unordered_map<TileColumnKey, std::vector<int32_t>, TileColumnKeyHash> tileColumnToTileIds;
    std::unordered_map<TilePositionKey, uint32_t, TilePositionKeyHash> tilePositionToSequenceCounter;

    IndexPool nodeIndexPool;
    IndexPool tileIndexPool;
    IndexPool linkIndexPool;

    const NavMeshTile* tile(int32_t tileId) const {
        return tileId >= 0 && size_t(tileId) < tiles.size() ? tiles[size_t(tileId)].get() : nullptr;
    }
};

/* ----------------------------------------------------------- query filter */

/**
 * Filter for pathfinding queries. Equivalent to
 * createDefaultQueryFilter() unless area costs are enabled, in which case the
 * cost of crossing a node is the distance multiplied by its area cost.
 */
struct QueryFilter {
    /** filter identity: two filters are the same when their ids are equal */
    uint32_t id = 0;
    uint32_t includeFlags = 0xffffffffu;
    uint32_t excludeFlags = 0;
    bool useAreaCosts = false;
    std::array<double, 64> areaCosts = filledAreaCosts();

    bool passFilter(NodeRef nodeRef, const NavMesh& navMesh) const {
        const uint32_t index = getNodeRefIndex(nodeRef);
        if (index >= navMesh.nodes.size()) return false;
        const uint32_t flags = navMesh.nodes[index].flags;
        return (flags & includeFlags) != 0 && (flags & excludeFlags) == 0;
    }

    /**
     * Cost of moving from pa to pb across `curRef`. prevRef / nextRef may be
     * INVALID_NODE_REF where there is no previous / next node.
     */
    double getCost(const Vec3& pa, const Vec3& pb, const NavMesh& navMesh, NodeRef /*prevRef*/, NodeRef curRef,
                   NodeRef /*nextRef*/) const {
        const double distance = vec3::distance(pa, pb);
        if (!useAreaCosts) return distance;
        const uint32_t index = getNodeRefIndex(curRef);
        if (index >= navMesh.nodes.size()) return distance;
        const int32_t area = navMesh.nodes[index].area;
        if (area < 0 || area >= 64) return distance;
        return distance * areaCosts[size_t(area)];
    }

    static std::array<double, 64> filledAreaCosts() {
        std::array<double, 64> costs{};
        costs.fill(1.0);
        return costs;
    }
};

/** createDefaultQueryFilter(): include everything, distance cost. id 0 */
inline const QueryFilter& defaultQueryFilter() {
    static const QueryFilter filter{};
    return filter;
}

/* -------------------------------------------------------- nav mesh api */

/** getNodeByRef: null when the ref's index is out of range */
const NavMeshNode* getNodeByRef(const NavMesh& navMesh, NodeRef nodeRef);
NavMeshNode* getNodeByRef(NavMesh& navMesh, NodeRef nodeRef);

const NavMeshNode& getNodeByTileAndPoly(const NavMesh& navMesh, const NavMeshTile& tile, int polyIndex);

bool isValidNodeRef(const NavMesh& navMesh, NodeRef nodeRef);

const NavMeshTile* getTileAt(const NavMesh& navMesh, int x, int y, int layer);

/** tile ids in the column, in insertion order, or null */
const std::vector<int32_t>* getTileIdsAt(const NavMesh& navMesh, int x, int y);

/** worldToTilePosition: Math.floor((pos - origin) / tileSize) */
Vec2 worldToTilePosition(const NavMesh& navMesh, const Vec3& worldPosition);

struct TileAndPoly {
    bool success = false;
    const NavMeshTile* tile = nullptr;
    const NavMeshPoly* poly = nullptr;
    int polyIndex = -1;
};

TileAndPoly getTileAndPolyByRef(NodeRef ref, const NavMesh& navMesh);

struct GetPolyHeightResult {
    bool success = false;
    double height = 0;
};

GetPolyHeightResult& getPolyHeight(GetPolyHeightResult& result, const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex,
                                   const Vec3& pos);

/** getPolyHeight's height for a position already known to be inside the polygon (on xz) */
double getPolyHeightInside(const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex, const Vec3& pos);

/** returns the squared distance, writes the closest point */
double getClosestPointOnDetailEdges(Vec3& outClosestPoint, const NavMeshTile& tile, const NavMeshPoly& poly, int polyIndex,
                                    const Vec3& pos, bool onlyBoundary);

struct GetClosestPointOnPolyResult {
    bool success = false;
    bool isOverPoly = false;
    Vec3 position{0, 0, 0};
};

GetClosestPointOnPolyResult& getClosestPointOnPoly(GetClosestPointOnPolyResult& result, const NavMesh& navMesh, NodeRef nodeRef,
                                                   const Vec3& position);

bool getClosestPointOnPolyBoundary(Vec3& out, const NavMesh& navMesh, NodeRef nodeRef, const Vec3& point);

struct FindNearestPolyResult {
    bool success = false;
    NodeRef nodeRef = INVALID_NODE_REF;
    Vec3 position{0, 0, 0};
};

FindNearestPolyResult& findNearestPoly(FindNearestPolyResult& result, const NavMesh& navMesh, const Vec3& center,
                                       const Vec3& halfExtents, const QueryFilter& filter);

void queryPolygonsInTile(std::vector<NodeRef>& out, const NavMesh& navMesh, const NavMeshTile& tile, const Box3& bounds,
                         const QueryFilter& filter);

/** clears `out` then appends every passing poly overlapping the bounds */
void queryPolygons(const NavMesh& navMesh, const Box3& bounds, const QueryFilter& filter, std::vector<NodeRef>& out);

/** buildTile: builds the tile's BV tree from its params */
void buildTile(NavMeshTile& tile);

/** addTile: replaces any tile at the same position. Returns the tile id. */
int32_t addTile(NavMesh& navMesh, std::unique_ptr<NavMeshTile> tile);

bool removeTile(NavMesh& navMesh, int x, int y, int layer);

/**
 * Sets a poly's flags on both the node (read by filters) and the
 * tile poly, and bumps the revision so crowd caches revalidate.
 */
bool setPolyFlags(NavMesh& navMesh, NodeRef nodeRef, uint32_t flags);

} // namespace navcat
