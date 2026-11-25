#include <algorithm>
#include <cstdlib>
#include <unordered_map>

#include "navcat/generate.h"

namespace navcat {

namespace {

constexpr int32_t VERTEX_Y_TOLERANCE = 2;

/**
 * One insertion ordered chain of (y, index) entries per exact (x, z).
 */
struct VertexMap {
    struct Chain {
        int32_t head;
        int32_t tail;
    };
    struct Entry {
        int32_t y;
        int32_t index;
        int32_t next;
    };

    std::unordered_map<uint64_t, Chain> chains;
    std::vector<Entry> entries;

    static uint64_t key(int32_t x, int32_t z) { return (uint64_t(uint32_t(x)) << 32) | uint64_t(uint32_t(z)); }
};

int32_t addVertex(int32_t x, int32_t y, int32_t z, std::vector<int32_t>& vertices, std::vector<int32_t>& vflags,
                  VertexMap& vertexMap) {
    // key by X and Z only; we'll search the bucket for a vertex with similar Y
    const uint64_t keyXZ = VertexMap::key(x, z);
    auto it = vertexMap.chains.find(keyXZ);

    if (it != vertexMap.chains.end()) {
        for (int32_t e = it->second.head; e != -1; e = vertexMap.entries[size_t(e)].next) {
            const VertexMap::Entry& entry = vertexMap.entries[size_t(e)];
            // x and z match, check y tolerance
            if (std::abs(entry.y - y) <= VERTEX_Y_TOLERANCE) {
                return entry.index;
            }
        }
    }

    // could not find - create new
    const int32_t i = int32_t(vertices.size() / 3);

    vertices.push_back(x);
    vertices.push_back(y);
    vertices.push_back(z);

    const int32_t newEntry = int32_t(vertexMap.entries.size());
    vertexMap.entries.push_back({y, i, -1});

    if (it != vertexMap.chains.end()) {
        vertexMap.entries[size_t(it->second.tail)].next = newEntry;
        it->second.tail = newEntry;
    } else {
        vertexMap.chains.emplace(keyXZ, VertexMap::Chain{newEntry, newEntry});
    }

    vflags.push_back(0);

    return i;
}

inline int32_t prev(int32_t i, int32_t n) { return i - 1 >= 0 ? i - 1 : n - 1; }
inline int32_t next(int32_t i, int32_t n) { return i + 1 < n ? i + 1 : 0; }

/** vertex of a contour style buffer (4 ints per vertex) addressed by a flagged index */
inline const int32_t* vertexAt(const int32_t* vertices, int32_t flaggedIndex) {
    return vertices + size_t(flaggedIndex & 0x0fffffff) * 4;
}

inline double area2(const int32_t* vertexA, const int32_t* vertexB, const int32_t* vertexC) {
    return (double(vertexB[0]) - double(vertexA[0])) * (double(vertexC[2]) - double(vertexA[2])) -
           (double(vertexC[0]) - double(vertexA[0])) * (double(vertexB[2]) - double(vertexA[2]));
}

inline bool xorb(bool x, bool y) { return !x != !y; }

// returns true if c is strictly to the left of the directed
// line through a to b.
inline bool left(const int32_t* firstVertex, const int32_t* secondVertex, const int32_t* testVertex) {
    return area2(firstVertex, secondVertex, testVertex) < 0;
}

inline bool leftOn(const int32_t* firstVertex, const int32_t* secondVertex, const int32_t* testVertex) {
    return area2(firstVertex, secondVertex, testVertex) <= 0;
}

inline bool collinear(const int32_t* firstVertex, const int32_t* secondVertex, const int32_t* testVertex) {
    return area2(firstVertex, secondVertex, testVertex) == 0;
}

bool intersectProp(const int32_t* segmentAStart, const int32_t* segmentAEnd, const int32_t* segmentBStart,
                   const int32_t* segmentBEnd) {
    if (collinear(segmentAStart, segmentAEnd, segmentBStart) || collinear(segmentAStart, segmentAEnd, segmentBEnd) ||
        collinear(segmentBStart, segmentBEnd, segmentAStart) || collinear(segmentBStart, segmentBEnd, segmentAEnd)) {
        return false;
    }
    return xorb(left(segmentAStart, segmentAEnd, segmentBStart), left(segmentAStart, segmentAEnd, segmentBEnd)) &&
           xorb(left(segmentBStart, segmentBEnd, segmentAStart), left(segmentBStart, segmentBEnd, segmentAEnd));
}

bool between(const int32_t* startVertex, const int32_t* endVertex, const int32_t* testVertex) {
    if (!collinear(startVertex, endVertex, testVertex)) return false;
    if (startVertex[0] != endVertex[0]) {
        return (startVertex[0] <= testVertex[0] && testVertex[0] <= endVertex[0]) ||
               (startVertex[0] >= testVertex[0] && testVertex[0] >= endVertex[0]);
    }
    return (startVertex[2] <= testVertex[2] && testVertex[2] <= endVertex[2]) ||
           (startVertex[2] >= testVertex[2] && testVertex[2] >= endVertex[2]);
}

bool intersect(const int32_t* segmentAStart, const int32_t* segmentAEnd, const int32_t* segmentBStart,
               const int32_t* segmentBEnd) {
    if (intersectProp(segmentAStart, segmentAEnd, segmentBStart, segmentBEnd)) return true;
    return between(segmentAStart, segmentAEnd, segmentBStart) || between(segmentAStart, segmentAEnd, segmentBEnd) ||
           between(segmentBStart, segmentBEnd, segmentAStart) || between(segmentBStart, segmentBEnd, segmentAEnd);
}

// returns whether the two vertices are equal in the XZ plane
inline bool vec3EqualXZ(const int32_t* vertexA, const int32_t* vertexB) {
    return vertexA[0] == vertexB[0] && vertexA[2] == vertexB[2];
}

// returns T iff (v_i, v_j) is a proper internal *or* external
// diagonal of P, *ignoring edges incident to v_i and v_j*.
bool diagonalie(int32_t startVertexIdx, int32_t endVertexIdx, int32_t polygonVertexCount, const int32_t* vertices,
                const int32_t* vertexIndices, bool loose) {
    const int32_t* diagonalStart = vertexAt(vertices, vertexIndices[startVertexIdx]);
    const int32_t* diagonalEnd = vertexAt(vertices, vertexIndices[endVertexIdx]);

    for (int32_t k = 0; k < polygonVertexCount; k++) {
        const int32_t k1 = next(k, polygonVertexCount);
        if (!(k == startVertexIdx || k1 == startVertexIdx || k == endVertexIdx || k1 == endVertexIdx)) {
            const int32_t* edgeStart = vertexAt(vertices, vertexIndices[k]);
            const int32_t* edgeEnd = vertexAt(vertices, vertexIndices[k1]);

            if (vec3EqualXZ(diagonalStart, edgeStart) || vec3EqualXZ(diagonalEnd, edgeStart) ||
                vec3EqualXZ(diagonalStart, edgeEnd) || vec3EqualXZ(diagonalEnd, edgeEnd)) {
                continue;
            }

            // diagonalieLoose only rejects proper intersections
            if (loose ? intersectProp(diagonalStart, diagonalEnd, edgeStart, edgeEnd)
                      : intersect(diagonalStart, diagonalEnd, edgeStart, edgeEnd)) {
                return false;
            }
        }
    }
    return true;
}

bool inCone(int32_t coneVertexIdx, int32_t testVertexIdx, int32_t polygonVertexCount, const int32_t* vertices,
            const int32_t* vertexIndices) {
    const int32_t* coneVertex = vertexAt(vertices, vertexIndices[coneVertexIdx]);
    const int32_t* testVertex = vertexAt(vertices, vertexIndices[testVertexIdx]);
    const int32_t* nextVertex = vertexAt(vertices, vertexIndices[next(coneVertexIdx, polygonVertexCount)]);
    const int32_t* prevVertex = vertexAt(vertices, vertexIndices[prev(coneVertexIdx, polygonVertexCount)]);

    if (leftOn(prevVertex, coneVertex, nextVertex)) {
        return left(coneVertex, testVertex, prevVertex) && left(testVertex, coneVertex, nextVertex);
    }
    return !(leftOn(coneVertex, testVertex, nextVertex) && leftOn(testVertex, coneVertex, prevVertex));
}

bool inConeLoose(int32_t coneVertexIdx, int32_t testVertexIdx, int32_t polygonVertexCount, const int32_t* vertices,
                 const int32_t* vertexIndices) {
    const int32_t* coneVertex = vertexAt(vertices, vertexIndices[coneVertexIdx]);
    const int32_t* testVertex = vertexAt(vertices, vertexIndices[testVertexIdx]);
    const int32_t* nextVertex = vertexAt(vertices, vertexIndices[next(coneVertexIdx, polygonVertexCount)]);
    const int32_t* prevVertex = vertexAt(vertices, vertexIndices[prev(coneVertexIdx, polygonVertexCount)]);

    if (leftOn(prevVertex, coneVertex, nextVertex)) {
        return leftOn(coneVertex, testVertex, prevVertex) && leftOn(testVertex, coneVertex, nextVertex);
    }
    return !(leftOn(coneVertex, testVertex, nextVertex) && leftOn(testVertex, coneVertex, prevVertex));
}

bool diagonal(int32_t startVertexIdx, int32_t endVertexIdx, int32_t polygonVertexCount, const int32_t* vertices,
              const int32_t* vertexIndices) {
    return inCone(startVertexIdx, endVertexIdx, polygonVertexCount, vertices, vertexIndices) &&
           diagonalie(startVertexIdx, endVertexIdx, polygonVertexCount, vertices, vertexIndices, false);
}

bool diagonalLoose(int32_t startVertexIdx, int32_t endVertexIdx, int32_t polygonVertexCount, const int32_t* vertices,
                   const int32_t* vertexIndices) {
    return inConeLoose(startVertexIdx, endVertexIdx, polygonVertexCount, vertices, vertexIndices) &&
           diagonalie(startVertexIdx, endVertexIdx, polygonVertexCount, vertices, vertexIndices, true);
}

/** `vertexIndices[i] |= 0x80000000`: the int32 result is negative */
inline void setRemovable(int32_t& vertexIndex) { vertexIndex = int32_t(uint32_t(vertexIndex) | 0x80000000u); }
inline bool isRemovable(int32_t vertexIndex) { return (uint32_t(vertexIndex) & 0x80000000u) != 0; }

/**
 * Ear clipping triangulation. `vertices` holds 4 ints per vertex, `vertexIndices`
 * is modified. Reads past polygonVertexCount (only when it is below 3) must see
 * zeros.
 * Returns the triangle count, negated if the triangulation failed part way.
 */
int32_t triangulate(int32_t polygonVertexCount, const int32_t* vertices, int32_t* vertexIndices, int32_t* triangleIndices) {
    int32_t ntris = 0;
    int32_t dst = 0;

    // mark removable vertices
    for (int32_t i = 0; i < polygonVertexCount; i++) {
        const int32_t i1 = next(i, polygonVertexCount);
        const int32_t i2 = next(i1, polygonVertexCount);
        if (diagonal(i, i2, polygonVertexCount, vertices, vertexIndices)) {
            setRemovable(vertexIndices[i1]);
        }
    }

    int32_t nv = polygonVertexCount;
    while (nv > 3) {
        double minLen = -1;
        int32_t mini = -1;

        for (int32_t i = 0; i < nv; i++) {
            const int32_t i1 = next(i, nv);
            if (isRemovable(vertexIndices[i1])) {
                const int32_t* p0 = vertexAt(vertices, vertexIndices[i]);
                const int32_t* p2 = vertexAt(vertices, vertexIndices[next(i1, nv)]);

                const double dx = double(p2[0]) - double(p0[0]);
                const double dy = double(p2[2]) - double(p0[2]);
                const double len = dx * dx + dy * dy;

                if (minLen < 0 || len < minLen) {
                    minLen = len;
                    mini = i;
                }
            }
        }

        if (mini == -1) {
            // try loose diagonal test
            for (int32_t i = 0; i < nv; i++) {
                const int32_t i1 = next(i, nv);
                const int32_t i2 = next(i1, nv);
                if (diagonalLoose(i, i2, nv, vertices, vertexIndices)) {
                    const int32_t* p0 = vertexAt(vertices, vertexIndices[i]);
                    const int32_t* p2 = vertexAt(vertices, vertexIndices[next(i2, nv)]);

                    const double dx = double(p2[0]) - double(p0[0]);
                    const double dy = double(p2[2]) - double(p0[2]);
                    const double len = dx * dx + dy * dy;

                    if (minLen < 0 || len < minLen) {
                        minLen = len;
                        mini = i;
                    }
                }
            }
            if (mini == -1) {
                return -ntris;
            }
        }

        const int32_t i = mini;
        int32_t i1 = next(i, nv);
        const int32_t i2 = next(i1, nv);

        triangleIndices[dst++] = vertexIndices[i] & 0x0fffffff;
        triangleIndices[dst++] = vertexIndices[i1] & 0x0fffffff;
        triangleIndices[dst++] = vertexIndices[i2] & 0x0fffffff;
        ntris++;

        // remove vertex
        nv--;
        for (int32_t k = i1; k < nv; k++) {
            vertexIndices[k] = vertexIndices[k + 1];
        }

        if (i1 >= nv) i1 = 0;
        const int32_t iPrev = prev(i1, nv);

        // update diagonal flags
        if (diagonal(prev(iPrev, nv), i1, nv, vertices, vertexIndices)) {
            setRemovable(vertexIndices[iPrev]);
        } else {
            vertexIndices[iPrev] &= 0x0fffffff;
        }

        if (diagonal(iPrev, next(i1, nv), nv, vertices, vertexIndices)) {
            setRemovable(vertexIndices[i1]);
        } else {
            vertexIndices[i1] &= 0x0fffffff;
        }
    }

    // final triangle
    triangleIndices[dst++] = vertexIndices[0] & 0x0fffffff;
    triangleIndices[dst++] = vertexIndices[1] & 0x0fffffff;
    triangleIndices[dst++] = vertexIndices[2] & 0x0fffffff;
    ntris++;

    return ntris;
}

int32_t countPolyVerts(const int32_t* polygons, int32_t polyStartIdx, int32_t maxVerticesPerPoly) {
    for (int32_t i = 0; i < maxVerticesPerPoly; i++) {
        if (polygons[polyStartIdx + i] == MESH_NULL_IDX) return i;
    }
    return maxVerticesPerPoly;
}

/** uleft([va.x, 0, va.z], [vb.x, 0, vb.z], [vc.x, 0, vc.z]) on a 3 ints per vertex buffer */
inline bool uleft(const int32_t* vertices, int32_t a, int32_t b, int32_t c) {
    const double ax = vertices[size_t(a) * 3], az = vertices[size_t(a) * 3 + 2];
    const double bx = vertices[size_t(b) * 3], bz = vertices[size_t(b) * 3 + 2];
    const double cx = vertices[size_t(c) * 3], cz = vertices[size_t(c) * 3 + 2];
    return (bx - ax) * (cz - az) - (cx - ax) * (bz - az) < 0;
}

struct PolyMergeValue {
    double value;
    int32_t ea;
    int32_t eb;
};

PolyMergeValue getPolyMergeValue(const int32_t* polygons, int32_t polyAStartIdx, int32_t polyBStartIdx, const int32_t* vertices,
                                 int32_t maxVerticesPerPoly) {
    const int32_t numVertsA = countPolyVerts(polygons, polyAStartIdx, maxVerticesPerPoly);
    const int32_t numVertsB = countPolyVerts(polygons, polyBStartIdx, maxVerticesPerPoly);

    if (numVertsA + numVertsB - 2 > maxVerticesPerPoly) {
        return {-1, -1, -1};
    }

    int32_t ea = -1;
    int32_t eb = -1;

    // check if polygons share an edge (the inner break does not end the outer loop, a later match wins)
    for (int32_t i = 0; i < numVertsA; i++) {
        int32_t va0 = polygons[polyAStartIdx + i];
        int32_t va1 = polygons[polyAStartIdx + ((i + 1) % numVertsA)];
        if (va0 > va1) std::swap(va0, va1);

        for (int32_t j = 0; j < numVertsB; j++) {
            int32_t vb0 = polygons[polyBStartIdx + j];
            int32_t vb1 = polygons[polyBStartIdx + ((j + 1) % numVertsB)];
            if (vb0 > vb1) std::swap(vb0, vb1);

            if (va0 == vb0 && va1 == vb1) {
                ea = i;
                eb = j;
                break;
            }
        }
    }

    if (ea == -1 || eb == -1) {
        return {-1, -1, -1};
    }

    // check convexity
    const int32_t va = polygons[polyAStartIdx + ((ea + numVertsA - 1) % numVertsA)];
    const int32_t vb = polygons[polyAStartIdx + ea];
    const int32_t vc = polygons[polyBStartIdx + ((eb + 2) % numVertsB)];
    if (!uleft(vertices, va, vb, vc)) {
        return {-1, -1, -1};
    }

    const int32_t va2 = polygons[polyBStartIdx + ((eb + numVertsB - 1) % numVertsB)];
    const int32_t vb2 = polygons[polyBStartIdx + eb];
    const int32_t vc2 = polygons[polyAStartIdx + ((ea + 2) % numVertsA)];
    if (!uleft(vertices, va2, vb2, vc2)) {
        return {-1, -1, -1};
    }

    const int32_t vaEdge = polygons[polyAStartIdx + ea];
    const int32_t vbEdge = polygons[polyAStartIdx + ((ea + 1) % numVertsA)];
    const double dx = double(vertices[size_t(vaEdge) * 3]) - double(vertices[size_t(vbEdge) * 3]);
    const double dy = double(vertices[size_t(vaEdge) * 3 + 2]) - double(vertices[size_t(vbEdge) * 3 + 2]);

    return {dx * dx + dy * dy, ea, eb};
}

void mergePolyVerts(int32_t* polygons, int32_t polyAStartIdx, int32_t polyBStartIdx, int32_t edgeIdxA, int32_t edgeIdxB,
                    int32_t tempStartIdx, int32_t maxVerticesPerPoly) {
    const int32_t numVertsA = countPolyVerts(polygons, polyAStartIdx, maxVerticesPerPoly);
    const int32_t numVertsB = countPolyVerts(polygons, polyBStartIdx, maxVerticesPerPoly);

    // clear tmp area
    for (int32_t i = 0; i < maxVerticesPerPoly; i++) {
        polygons[tempStartIdx + i] = MESH_NULL_IDX;
    }

    int32_t n = 0;

    // add pa
    for (int32_t i = 0; i < numVertsA - 1; i++) {
        polygons[tempStartIdx + n++] = polygons[polyAStartIdx + ((edgeIdxA + 1 + i) % numVertsA)];
    }

    // add pb
    for (int32_t i = 0; i < numVertsB - 1; i++) {
        polygons[tempStartIdx + n++] = polygons[polyBStartIdx + ((edgeIdxB + 1 + i) % numVertsB)];
    }

    // copy back to pa
    for (int32_t i = 0; i < maxVerticesPerPoly; i++) {
        polygons[polyAStartIdx + i] = polygons[tempStartIdx + i];
    }
}

/** greedily merges polys sharing an edge, largest shared edge first. Returns the new poly count */
template <typename OnMerge>
int32_t mergePolys(int32_t* polys, int32_t npolys, const int32_t* vertices, int32_t nvp, int32_t tmpPolyStart, OnMerge onMerge) {
    while (true) {
        double bestMergeVal = 0;
        int32_t bestPa = 0;
        int32_t bestPb = 0;
        int32_t bestEa = 0;
        int32_t bestEb = 0;

        for (int32_t j = 0; j < npolys - 1; j++) {
            for (int32_t k = j + 1; k < npolys; k++) {
                const PolyMergeValue result = getPolyMergeValue(polys, j * nvp, k * nvp, vertices, nvp);
                if (result.value > bestMergeVal) {
                    bestMergeVal = result.value;
                    bestPa = j;
                    bestPb = k;
                    bestEa = result.ea;
                    bestEb = result.eb;
                }
            }
        }

        if (!(bestMergeVal > 0)) break;

        const int32_t paStart = bestPa * nvp;
        const int32_t pbStart = bestPb * nvp;
        mergePolyVerts(polys, paStart, pbStart, bestEa, bestEb, tmpPolyStart, nvp);
        onMerge(bestPa, bestPb, npolys);

        // move last poly to fill gap
        const int32_t lastStart = (npolys - 1) * nvp;
        if (pbStart != lastStart) {
            for (int32_t m = 0; m < nvp; m++) {
                polys[pbStart + m] = polys[lastStart + m];
            }
        }
        npolys--;
    }
    return npolys;
}

bool canRemoveVertex(const PolyMesh& mesh, int32_t remVertexIdx) {
    const int32_t nvp = mesh.maxVerticesPerPoly;
    const int32_t* polys = mesh.polys.data();

    // Count number of polygons to remove
    int32_t numTouchedVerts = 0;
    int32_t numRemainingEdges = 0;

    for (int32_t i = 0; i < mesh.nPolys; i++) {
        const int32_t polyStart = i * nvp;
        const int32_t nv = countPolyVerts(polys, polyStart, nvp);
        int32_t numRemoved = 0;
        int32_t numVerts = 0;

        for (int32_t j = 0; j < nv; j++) {
            if (polys[polyStart + j] == remVertexIdx) {
                numTouchedVerts++;
                numRemoved++;
            }
            numVerts++;
        }

        if (numRemoved) {
            numRemainingEdges += numVerts - (numRemoved + 1);
        }
    }

    // there would be too few edges remaining to create a polygon
    if (numRemainingEdges <= 2) {
        return false;
    }

    // find edges which share the removed vertex
    const int32_t maxEdges = numTouchedVerts * 2;
    std::vector<int32_t> edges(size_t(maxEdges) * 3);
    int32_t nedges = 0;

    for (int32_t i = 0; i < mesh.nPolys; i++) {
        const int32_t polyStart = i * nvp;
        const int32_t nv = countPolyVerts(polys, polyStart, nvp);

        // collect edges which touch the removed vertex
        for (int32_t j = 0, k = nv - 1; j < nv; k = j++) {
            if (polys[polyStart + j] == remVertexIdx || polys[polyStart + k] == remVertexIdx) {
                // arrange edge so that a=rem
                int32_t a = polys[polyStart + j];
                int32_t b = polys[polyStart + k];
                if (b == remVertexIdx) {
                    std::swap(a, b);
                }

                // Check if the edge exists
                bool exists = false;
                for (int32_t m = 0; m < nedges; m++) {
                    const size_t e = size_t(m) * 3;
                    if (edges[e + 1] == b) {
                        // Exists, increment vertex share count
                        edges[e + 2]++;
                        exists = true;
                        break;
                    }
                }

                // Add new edge
                if (!exists) {
                    const size_t e = size_t(nedges) * 3;
                    edges[e] = a;
                    edges[e + 1] = b;
                    edges[e + 2] = 1;
                    nedges++;
                }
            }
        }
    }

    // There should be no more than 2 open edges
    int32_t numOpenEdges = 0;
    for (int32_t i = 0; i < nedges; i++) {
        if (edges[size_t(i) * 3 + 2] < 2) {
            numOpenEdges++;
        }
    }

    return numOpenEdges <= 2;
}

/** makes room for poly slot `polyIndex` (the arrays grow on write) */
void ensurePolySlot(PolyMesh& mesh, int32_t polyIndex) {
    const size_t nvp = size_t(mesh.maxVerticesPerPoly);
    if (mesh.polys.size() < (size_t(polyIndex) + 1) * nvp) mesh.polys.resize((size_t(polyIndex) + 1) * nvp, MESH_NULL_IDX);
    if (mesh.regions.size() < size_t(polyIndex) + 1) mesh.regions.resize(size_t(polyIndex) + 1, 0);
    if (mesh.areas.size() < size_t(polyIndex) + 1) mesh.areas.resize(size_t(polyIndex) + 1, 0);
}

bool removeVertex(BuildContext& ctx, PolyMesh& mesh, int32_t remVertexIdx) {
    const int32_t nvp = mesh.maxVerticesPerPoly;

    // Count number of polygons to remove
    int32_t numRemovedVerts = 0;
    for (int32_t i = 0; i < mesh.nPolys; i++) {
        const int32_t polyStart = i * nvp;
        const int32_t nv = countPolyVerts(mesh.polys.data(), polyStart, nvp);
        for (int32_t j = 0; j < nv; j++) {
            if (mesh.polys[size_t(polyStart + j)] == remVertexIdx) {
                numRemovedVerts++;
            }
        }
    }

    std::vector<int32_t> edges(size_t(numRemovedVerts) * size_t(nvp) * 4);
    int32_t nedges = 0;
    std::vector<int32_t> hole;
    std::vector<int32_t> hreg;
    std::vector<int32_t> harea;

    for (int32_t i = 0; i < mesh.nPolys; i++) {
        const int32_t polyStart = i * nvp;
        const int32_t nv = countPolyVerts(mesh.polys.data(), polyStart, nvp);
        bool hasRem = false;

        for (int32_t j = 0; j < nv; j++) {
            if (mesh.polys[size_t(polyStart + j)] == remVertexIdx) {
                hasRem = true;
                break;
            }
        }

        if (hasRem) {
            // Collect edges which do not touch the removed vertex
            for (int32_t j = 0, k = nv - 1; j < nv; k = j++) {
                if (mesh.polys[size_t(polyStart + j)] != remVertexIdx && mesh.polys[size_t(polyStart + k)] != remVertexIdx) {
                    const size_t e = size_t(nedges) * 4;
                    edges[e] = mesh.polys[size_t(polyStart + k)];
                    edges[e + 1] = mesh.polys[size_t(polyStart + j)];
                    edges[e + 2] = mesh.regions[size_t(i)];
                    edges[e + 3] = mesh.areas[size_t(i)];
                    nedges++;
                }
            }

            // Remove the polygon
            const int32_t lastPolyStart = (mesh.nPolys - 1) * nvp;
            if (polyStart != lastPolyStart) {
                for (int32_t j = 0; j < nvp; j++) {
                    mesh.polys[size_t(polyStart + j)] = mesh.polys[size_t(lastPolyStart + j)];
                }
            }

            // Clear the last polygon
            for (int32_t j = 0; j < nvp; j++) {
                mesh.polys[size_t(lastPolyStart + j)] = MESH_NULL_IDX;
            }

            mesh.regions[size_t(i)] = mesh.regions[size_t(mesh.nPolys - 1)];
            mesh.areas[size_t(i)] = mesh.areas[size_t(mesh.nPolys - 1)];
            mesh.nPolys--;
            i--; // Reprocess this slot
        }
    }

    // Remove vertex
    for (int32_t i = remVertexIdx; i < mesh.nVertices - 1; i++) {
        mesh.vertices[size_t(i) * 3] = mesh.vertices[size_t(i + 1) * 3];
        mesh.vertices[size_t(i) * 3 + 1] = mesh.vertices[size_t(i + 1) * 3 + 1];
        mesh.vertices[size_t(i) * 3 + 2] = mesh.vertices[size_t(i + 1) * 3 + 2];
    }
    mesh.nVertices--;

    // Adjust indices to match the removed vertex layout
    for (int32_t i = 0; i < mesh.nPolys; i++) {
        const int32_t polyStart = i * nvp;
        const int32_t nv = countPolyVerts(mesh.polys.data(), polyStart, nvp);
        for (int32_t j = 0; j < nv; j++) {
            if (mesh.polys[size_t(polyStart + j)] > remVertexIdx) {
                mesh.polys[size_t(polyStart + j)]--;
            }
        }
    }

    for (int32_t i = 0; i < nedges; i++) {
        if (edges[size_t(i) * 4] > remVertexIdx) edges[size_t(i) * 4]--;
        if (edges[size_t(i) * 4 + 1] > remVertexIdx) edges[size_t(i) * 4 + 1]--;
    }

    if (nedges == 0) {
        return true;
    }

    // Start with one vertex, keep appending connected segments
    hole.push_back(edges[0]);
    hreg.push_back(edges[2]);
    harea.push_back(edges[3]);

    int32_t nhole = int32_t(hole.size());

    while (nedges > 0) {
        bool match = false;

        for (int32_t i = 0; i < nedges; i++) {
            const size_t e = size_t(i) * 4;
            const int32_t ea = edges[e];
            const int32_t eb = edges[e + 1];
            const int32_t r = edges[e + 2];
            const int32_t a = edges[e + 3];
            bool add = false;

            if (hole[0] == eb) {
                // The segment matches the beginning of the hole boundary
                hole.insert(hole.begin(), ea);
                hreg.insert(hreg.begin(), r);
                harea.insert(harea.begin(), a);
                add = true;
            } else if (hole[size_t(nhole - 1)] == ea) {
                // The segment matches the end of the hole boundary
                hole.push_back(eb);
                hreg.push_back(r);
                harea.push_back(a);
                add = true;
            }

            if (add) {
                // The edge segment was added, remove it
                const size_t last = size_t(nedges - 1) * 4;
                edges[e] = edges[last];
                edges[e + 1] = edges[last + 1];
                edges[e + 2] = edges[last + 2];
                edges[e + 3] = edges[last + 3];
                nedges--;
                match = true;
                i--;
            }

            nhole = int32_t(hole.size());
        }

        if (!match) {
            break;
        }
    }

    // generate temp vertex array for triangulation
    // tris / thole are padded to 3 entries: reads past the end for tiny holes must see 0
    std::vector<int32_t> tris(size_t(std::max(nhole, 1)) * 3, 0);
    std::vector<int32_t> tverts(size_t(nhole) * 4);
    std::vector<int32_t> thole(size_t(std::max(nhole, 3)), 0);

    for (int32_t i = 0; i < nhole; i++) {
        const int32_t pi = hole[size_t(i)];
        tverts[size_t(i) * 4] = mesh.vertices[size_t(pi) * 3];
        tverts[size_t(i) * 4 + 1] = mesh.vertices[size_t(pi) * 3 + 1];
        tverts[size_t(i) * 4 + 2] = mesh.vertices[size_t(pi) * 3 + 2];
        tverts[size_t(i) * 4 + 3] = 0;
        thole[size_t(i)] = i;
    }

    // triangulate the hole
    int32_t ntris = triangulate(nhole, tverts.data(), thole.data(), tris.data());
    if (ntris < 0) {
        ntris = -ntris;
        ctx.warn("removeVertex: triangulate() returned bad results");
    }

    // merge the hole triangles back to polygons
    std::vector<int32_t> polys(size_t(ntris + 1) * size_t(nvp), MESH_NULL_IDX);
    std::vector<int32_t> pregs(size_t(ntris), 0);
    std::vector<int32_t> pareas(size_t(ntris), 0);

    // build initial polygons
    int32_t npolys = 0;
    for (int32_t j = 0; j < ntris; j++) {
        const int32_t t0 = tris[size_t(j) * 3];
        const int32_t t1 = tris[size_t(j) * 3 + 1];
        const int32_t t2 = tris[size_t(j) * 3 + 2];
        if (t0 != t1 && t0 != t2 && t1 != t2) {
            polys[size_t(npolys * nvp)] = hole[size_t(t0)];
            polys[size_t(npolys * nvp + 1)] = hole[size_t(t1)];
            polys[size_t(npolys * nvp + 2)] = hole[size_t(t2)];

            // If this polygon covers multiple region types then mark it as such
            if (hreg[size_t(t0)] != hreg[size_t(t1)] || hreg[size_t(t1)] != hreg[size_t(t2)]) {
                pregs[size_t(npolys)] = MULTIPLE_REGS;
            } else {
                pregs[size_t(npolys)] = hreg[size_t(t0)];
            }

            pareas[size_t(npolys)] = harea[size_t(t0)];
            npolys++;
        }
    }

    if (npolys == 0) {
        return true;
    }

    // merge polygons
    if (nvp > 3) {
        npolys = mergePolys(polys.data(), npolys, mesh.vertices.data(), nvp, ntris * nvp,
                            [&](int32_t bestPa, int32_t bestPb, int32_t currentNPolys) {
                                if (pregs[size_t(bestPa)] != pregs[size_t(bestPb)]) {
                                    pregs[size_t(bestPa)] = MULTIPLE_REGS;
                                }
                                pregs[size_t(bestPb)] = pregs[size_t(currentNPolys - 1)];
                                pareas[size_t(bestPb)] = pareas[size_t(currentNPolys - 1)];
                            });
    }

    // store polygons
    for (int32_t i = 0; i < npolys; i++) {
        ensurePolySlot(mesh, mesh.nPolys);
        const size_t meshPolyStart = size_t(mesh.nPolys) * size_t(nvp);
        const size_t polyStart = size_t(i) * size_t(nvp);

        for (int32_t j = 0; j < nvp; j++) {
            mesh.polys[meshPolyStart + size_t(j)] = polys[polyStart + size_t(j)];
        }

        mesh.regions[size_t(mesh.nPolys)] = pregs[size_t(i)];
        mesh.areas[size_t(mesh.nPolys)] = pareas[size_t(i)];
        mesh.nPolys++;
    }

    return true;
}

} // namespace

void buildPolyMesh(BuildContext& ctx, const ContourSet& contourSet, int32_t maxVerticesPerPoly, PolyMesh& mesh) {
    const int32_t nvp = maxVerticesPerPoly;

    // calculate sizes
    int32_t maxVertsPerCont = 0;

    for (size_t i = 0; i < contourSet.contours.size(); i++) {
        const Contour& contour = contourSet.contours[i];
        if (contour.nVertices < 3) continue;
        maxVertsPerCont = std::max(maxVertsPerCont, contour.nVertices);
    }

    // initialize mesh
    mesh.vertices.clear();
    mesh.polys.clear();
    mesh.regions.clear();
    mesh.flags.clear();
    mesh.areas.clear();
    mesh.nVertices = 0;
    mesh.nPolys = 0;
    mesh.maxVerticesPerPoly = maxVerticesPerPoly;
    mesh.bounds = contourSet.bounds;
    mesh.localWidth = contourSet.width;
    mesh.localHeight = contourSet.height;
    mesh.cellSize = contourSet.cellSize;
    mesh.cellHeight = contourSet.cellHeight;
    mesh.borderSize = contourSet.borderSize;
    mesh.maxEdgeError = contourSet.maxError;

    std::vector<int32_t> vflags;
    VertexMap vertexMap;
    std::vector<int32_t> indices(static_cast<size_t>(maxVertsPerCont));
    std::vector<int32_t> tris(size_t(maxVertsPerCont) * 3);
    std::vector<int32_t> polys(size_t(maxVertsPerCont + 1) * size_t(nvp), MESH_NULL_IDX);
    const int32_t tmpPolyStart = maxVertsPerCont * nvp;

    // process each contour
    for (size_t i = 0; i < contourSet.contours.size(); i++) {
        const Contour& cont = contourSet.contours[i];
        const int32_t* contVertices = contourSet.contourVertices(cont);

        if (cont.nVertices < 3) continue;

        // create indices
        for (int32_t j = 0; j < cont.nVertices; j++) {
            indices[size_t(j)] = j;
        }

        // triangulate contour
        int32_t ntris = triangulate(cont.nVertices, contVertices, indices.data(), tris.data());
        if (ntris <= 0) {
            ctx.warn("Bad triangulation for contour " + std::to_string(i));
            ntris = std::abs(ntris);
        }

        // add vertices
        for (int32_t j = 0; j < cont.nVertices; j++) {
            const int32_t x = contVertices[j * 4];
            const int32_t y = contVertices[j * 4 + 1];
            const int32_t z = contVertices[j * 4 + 2];
            const int32_t flags = contVertices[j * 4 + 3];

            const int32_t idx = addVertex(x, y, z, mesh.vertices, vflags, vertexMap);

            indices[size_t(j)] = idx;

            if (flags & BORDER_VERTEX) {
                vflags[size_t(idx)] = 1;
            }
        }

        // build initial polygons
        int32_t npolys = 0;
        std::fill(polys.begin(), polys.begin() + tmpPolyStart, MESH_NULL_IDX);

        for (int32_t j = 0; j < ntris; j++) {
            const int32_t t0 = tris[size_t(j) * 3];
            const int32_t t1 = tris[size_t(j) * 3 + 1];
            const int32_t t2 = tris[size_t(j) * 3 + 2];
            if (t0 != t1 && t0 != t2 && t1 != t2) {
                polys[size_t(npolys * nvp)] = indices[size_t(t0)];
                polys[size_t(npolys * nvp + 1)] = indices[size_t(t1)];
                polys[size_t(npolys * nvp + 2)] = indices[size_t(t2)];
                npolys++;
            }
        }

        if (npolys == 0) continue;

        // merge polygons
        if (nvp > 3) {
            npolys = mergePolys(polys.data(), npolys, mesh.vertices.data(), nvp, tmpPolyStart, [](int32_t, int32_t, int32_t) {});
        }

        // store polygons
        for (int32_t j = 0; j < npolys; j++) {
            ensurePolySlot(mesh, mesh.nPolys);
            const size_t pStart = size_t(mesh.nPolys) * size_t(nvp);
            const size_t qStart = size_t(j) * size_t(nvp);
            for (int32_t k = 0; k < nvp; k++) {
                mesh.polys[pStart + size_t(k)] = polys[qStart + size_t(k)];
            }
            mesh.regions[size_t(mesh.nPolys)] = cont.reg;
            mesh.areas[size_t(mesh.nPolys)] = cont.area;
            mesh.nPolys++;
        }
    }

    mesh.nVertices = int32_t(mesh.vertices.size() / 3);

    // remove edge vertices
    for (int32_t i = 0; i < mesh.nVertices; i++) {
        if (vflags[size_t(i)]) {
            if (!canRemoveVertex(mesh, i)) {
                continue;
            }
            if (removeVertex(ctx, mesh, i)) {
                // remove vertex - note: mesh.nVertices is already decremented inside removeVertex()!
                // fixup vertex flags
                for (int32_t j = i; j < mesh.nVertices; j++) {
                    vflags[size_t(j)] = vflags[size_t(j + 1)];
                }
                i--;
            } else {
                ctx.error("Failed to remove edge vertex " + std::to_string(i));
            }
        }
    }

    // trim arrays to size (entries past nPolys are never read)
    mesh.polys.resize(size_t(mesh.nPolys) * size_t(nvp));
    mesh.regions.resize(size_t(mesh.nPolys));
    mesh.areas.resize(size_t(mesh.nPolys));
    mesh.vertices.resize(size_t(mesh.nVertices) * 3);

    // allocate and initialize mesh flags array
    mesh.flags.assign(size_t(mesh.nPolys), 0);
}

} // namespace navcat
