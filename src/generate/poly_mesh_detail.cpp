#include <algorithm>
#include <cstdlib>

#include "navcat/generate.h"
#include "navcat/geometry.h"

namespace navcat {

namespace {

constexpr int32_t UNSET_HEIGHT = 0xffff;
constexpr int32_t MAX_VERTS = 127;
constexpr int32_t MAX_TRIS = 255;
constexpr int32_t MAX_VERTS_PER_EDGE = 32;

// Edge values enum
constexpr int32_t EV_UNDEF = -1;
constexpr int32_t EV_HULL = -2;

// Height patch structure
struct HeightPatch {
    std::vector<int32_t> data;
    int32_t xmin = 0;
    int32_t ymin = 0;
    int32_t width = 0;
    int32_t height = 0;
};

constexpr double UNDEFINED_HEIGHT = std::numeric_limits<double>::quiet_NaN();

// Helper to extract 2D vector from 3D array (x, z components)
inline Vec2& getVec2XZ(Vec2& out, const double* arr, int32_t index) {
    out[0] = arr[index];     // x component
    out[1] = arr[index + 2]; // z component (skip y)
    return out;
}

// Jitter functions for sampling. The multiply is a double multiply (inexact for large i), then ToInt32.
inline double getJitterX(int32_t i) {
    return (double(js::toInt32(double(i) * double(0x8da6b343u)) & 0xffff) / 65535.0) * 2.0 - 1.0;
}

inline double getJitterY(int32_t i) {
    return (double(js::toInt32(double(i) * double(0xd8163841u)) & 0xffff) / 65535.0) * 2.0 - 1.0;
}

// Helper functions for array navigation
inline int32_t prev(int32_t i, int32_t n) { return i - 1 >= 0 ? i - 1 : n - 1; }
inline int32_t next(int32_t i, int32_t n) { return i + 1 < n ? i + 1 : 0; }

/**
 * Height sampling function with spiral search. Returns NaN when no height can
 * be read from the patch (only for degenerate or non-finite input).
 */
double getHeight(double fx, double fy, double fz, double /*cs*/, double ics, double ch, int32_t radius, const HeightPatch& hp) {
    double ixd = std::floor(fx * ics + 0.01);
    double izd = std::floor(fz * ics + 0.01);
    ixd = clamp(ixd - hp.xmin, 0, hp.width - 1);
    izd = clamp(izd - hp.ymin, 0, hp.height - 1);
    if (ixd != ixd || izd != izd) return UNDEFINED_HEIGHT;

    const int32_t ix = int32_t(ixd);
    const int32_t iz = int32_t(izd);
    const int64_t index = int64_t(ix) + int64_t(iz) * int64_t(hp.width);
    if (index < 0 || index >= int64_t(hp.data.size())) return UNDEFINED_HEIGHT;
    int32_t h = hp.data[size_t(index)];

    if (h == UNSET_HEIGHT) {
        // Special case when data might be bad.
        // Walk adjacent cells in a spiral up to 'radius', and look
        // for a pixel which has a valid height.
        int32_t x = 1;
        int32_t z = 0;
        int32_t dx = 1;
        int32_t dz = 0;
        const int32_t maxSize = radius * 2 + 1;
        const int32_t maxIter = maxSize * maxSize - 1;

        int32_t nextRingIterStart = 8;
        int32_t nextRingIters = 16;

        double dmin = MAX_VALUE;
        for (int32_t i = 0; i < maxIter; i++) {
            const int32_t nx = ix + x;
            const int32_t nz = iz + z;

            if (nx >= 0 && nz >= 0 && nx < hp.width && nz < hp.height) {
                const int32_t nh = hp.data[size_t(nx + nz * hp.width)];
                if (nh != UNSET_HEIGHT) {
                    const double d = std::fabs(nh * ch - fy);
                    if (d < dmin) {
                        h = nh;
                        dmin = d;
                    }
                }
            }

            // We are searching in a grid which looks approximately like this:
            //  __________
            // |2 ______ 2|
            // | |1 __ 1| |
            // | | |__| | |
            // | |______| |
            // |__________|
            // We want to find the best height as close to the center cell as possible. This means that
            // if we find a height in one of the neighbor cells to the center, we don't want to
            // expand further out than the 8 neighbors - we want to limit our search to the closest
            // of these "rings", but the best height in the ring.
            // For example, the center is just 1 cell. We checked that at the entrance to the function.
            // The next "ring" contains 8 cells (marked 1 above). Those are all the neighbors to the center cell.
            // The next one again contains 16 cells (marked 2). In general each ring has 8 additional cells, which
            // can be thought of as adding 2 cells around the "center" of each side when we expand the ring.
            // Here we detect if we are about to enter the next ring, and if we are and we have found
            // a height, we abort the search.
            if (i + 1 == nextRingIterStart) {
                if (h != UNSET_HEIGHT) break;

                nextRingIterStart += nextRingIters;
                nextRingIters += 8;
            }

            if (x == z || (x < 0 && x == -z) || (x > 0 && x == 1 - z)) {
                const int32_t tmp = dx;
                dx = -dz;
                dz = tmp;
            }
            x += dx;
            z += dz;
        }
    }
    return h;
}

// Edge management functions for triangulation
int32_t findEdge(const std::vector<int32_t>& edges, int32_t nedges, int32_t s, int32_t t) {
    for (int32_t i = 0; i < nedges; i++) {
        const size_t e = size_t(i) * 4;
        if ((edges[e] == s && edges[e + 1] == t) || (edges[e] == t && edges[e + 1] == s)) {
            return i;
        }
    }
    return EV_UNDEF;
}

int32_t addEdge(BuildContext& ctx, std::vector<int32_t>& edges, int32_t& nedges, int32_t maxEdges, int32_t s, int32_t t,
                int32_t l, int32_t r) {
    if (nedges >= maxEdges) {
        ctx.error("addEdge: Too many edges (" + std::to_string(nedges) + "/" + std::to_string(maxEdges) + ").");
        return EV_UNDEF;
    }

    // Add edge if not already in the triangulation.
    const int32_t e = findEdge(edges, nedges, s, t);
    if (e == EV_UNDEF) {
        const size_t edgeIdx = size_t(nedges) * 4;
        edges[edgeIdx] = s;
        edges[edgeIdx + 1] = t;
        edges[edgeIdx + 2] = l;
        edges[edgeIdx + 3] = r;
        return nedges++;
    }
    return EV_UNDEF;
}

void updateLeftFace(std::vector<int32_t>& edges, int32_t edgeIdx, int32_t s, int32_t t, int32_t f) {
    const size_t e = size_t(edgeIdx) * 4;
    if (edges[e] == s && edges[e + 1] == t && edges[e + 2] == EV_UNDEF) {
        edges[e + 2] = f;
    } else if (edges[e + 1] == s && edges[e] == t && edges[e + 3] == EV_UNDEF) {
        edges[e + 3] = f;
    }
}

bool overlapEdges(const double* pts, const std::vector<int32_t>& edges, int32_t nedges, int32_t s1, int32_t t1) {
    Vec2 s0v, t0v, s1v, t1v;
    for (int32_t i = 0; i < nedges; ++i) {
        const int32_t s0 = edges[size_t(i) * 4];
        const int32_t t0 = edges[size_t(i) * 4 + 1];
        // Same or connected edges do not overlap.
        if (s0 == s1 || s0 == t1 || t0 == s1 || t0 == t1) continue;
        getVec2XZ(s0v, pts, s0 * 3);
        getVec2XZ(t0v, pts, t0 * 3);
        getVec2XZ(s1v, pts, s1 * 3);
        getVec2XZ(t1v, pts, t1 * 3);
        if (geometry::overlapSegSeg2d(s0v, t0v, s1v, t1v)) return true;
    }
    return false;
}

// Triangle completion function for Delaunay triangulation
void completeFacet(BuildContext& ctx, const double* points, int32_t nPoints, std::vector<int32_t>& edges, int32_t& nEdges,
                   int32_t maxEdges, int32_t& nFaces, int32_t e) {
    constexpr double EPS_FACET = 1e-5;

    const size_t edgeIdx = size_t(e) * 4;

    // Cache s and t.
    int32_t s;
    int32_t t;
    if (edges[edgeIdx + 2] == EV_UNDEF) {
        s = edges[edgeIdx];
        t = edges[edgeIdx + 1];
    } else if (edges[edgeIdx + 3] == EV_UNDEF) {
        s = edges[edgeIdx + 1];
        t = edges[edgeIdx];
    } else {
        // Edge already completed.
        return;
    }

    // Find best point on left of edge.
    int32_t pt = nPoints;
    Vec3 c{0, 0, 0};
    double r = -1;

    Vec2 pointS, pointT, pointU, circleCenter, distanceCalc, triangleV1, triangleV2, triangleV3;
    Circle circumcircleResult;

    for (int32_t u = 0; u < nPoints; ++u) {
        if (u == s || u == t) continue;
        // Calculate cross product to check if points are in correct order for triangle
        getVec2XZ(pointS, points, s * 3);
        getVec2XZ(pointT, points, t * 3);
        getVec2XZ(pointU, points, u * 3);
        vec2::subtract(pointT, pointT, pointS); // t - s
        vec2::subtract(pointU, pointU, pointS); // u - s
        const double crossProduct = pointT[0] * pointU[1] - pointT[1] * pointU[0];

        if (crossProduct > EPS_FACET) {
            if (r < 0) {
                // The circle is not updated yet, do it now.
                pt = u;

                getVec2XZ(triangleV1, points, s * 3);
                getVec2XZ(triangleV2, points, t * 3);
                getVec2XZ(triangleV3, points, u * 3);

                circumcircle(circumcircleResult, triangleV1, triangleV2, triangleV3);

                c[0] = circumcircleResult.center[0];
                c[1] = 0;
                c[2] = circumcircleResult.center[1];

                r = circumcircleResult.radius;

                continue;
            }
            getVec2XZ(circleCenter, c.data(), 0);
            getVec2XZ(distanceCalc, points, u * 3);
            const double d = vec2::distance(circleCenter, distanceCalc);
            const double tol = 0.001;

            if (d > r * (1 + tol)) {
                // Outside current circumcircle, skip
                continue;
            }

            if (d >= r * (1 - tol)) {
                // Inside epsilon circumcircle, do extra tests to make sure the edge is valid.
                if (overlapEdges(points, edges, nEdges, s, u)) continue;
                if (overlapEdges(points, edges, nEdges, t, u)) continue;
            }

            // Edge is valid.
            pt = u;

            getVec2XZ(triangleV1, points, s * 3);
            getVec2XZ(triangleV2, points, t * 3);
            getVec2XZ(triangleV3, points, u * 3);

            circumcircle(circumcircleResult, triangleV1, triangleV2, triangleV3);

            c[0] = circumcircleResult.center[0];
            c[1] = 0;
            c[2] = circumcircleResult.center[1];

            r = circumcircleResult.radius;
        }
    }

    // Add new triangle or update edge info if s-t is on hull.
    if (pt < nPoints) {
        // Update face information of edge being completed.
        updateLeftFace(edges, e, s, t, nFaces);

        // Add new edge or update face info of old edge.
        int32_t newE = findEdge(edges, nEdges, pt, s);
        if (newE == EV_UNDEF) {
            addEdge(ctx, edges, nEdges, maxEdges, pt, s, nFaces, EV_UNDEF);
        } else {
            updateLeftFace(edges, newE, pt, s, nFaces);
        }

        // Add new edge or update face info of old edge.
        newE = findEdge(edges, nEdges, t, pt);
        if (newE == EV_UNDEF) {
            addEdge(ctx, edges, nEdges, maxEdges, t, pt, nFaces, EV_UNDEF);
        } else {
            updateLeftFace(edges, newE, t, pt, nFaces);
        }

        nFaces++;
    } else {
        updateLeftFace(edges, e, s, t, EV_HULL);
    }
}

// Delaunay triangulation hull function
void delaunayHull(BuildContext& ctx, int32_t npts, const double* pts, int32_t nhull, const int32_t* hull,
                  std::vector<int32_t>& tris, std::vector<int32_t>& edges) {
    int32_t nfaces = 0;
    int32_t nedges = 0;
    const int32_t maxEdges = npts * 10;

    // Resize edges array
    edges.resize(size_t(maxEdges) * 4);

    for (int32_t i = 0, j = nhull - 1; i < nhull; j = i++) {
        addEdge(ctx, edges, nedges, maxEdges, hull[j], hull[i], EV_HULL, EV_UNDEF);
    }

    int32_t currentEdge = 0;
    while (currentEdge < nedges) {
        if (edges[size_t(currentEdge) * 4 + 2] == EV_UNDEF) {
            completeFacet(ctx, pts, npts, edges, nedges, maxEdges, nfaces, currentEdge);
        }
        if (edges[size_t(currentEdge) * 4 + 3] == EV_UNDEF) {
            completeFacet(ctx, pts, npts, edges, nedges, maxEdges, nfaces, currentEdge);
        }
        currentEdge++;
    }

    // Create tris
    tris.assign(size_t(nfaces) * 4, -1);

    for (int32_t i = 0; i < nedges; ++i) {
        const size_t e = size_t(i) * 4;
        if (edges[e + 3] >= 0) {
            // Left face
            const size_t t = size_t(edges[e + 3]) * 4;
            if (tris[t] == -1) {
                tris[t] = edges[e];
                tris[t + 1] = edges[e + 1];
            } else if (tris[t] == edges[e + 1]) {
                tris[t + 2] = edges[e];
            } else if (tris[t + 1] == edges[e]) {
                tris[t + 2] = edges[e + 1];
            }
        }
        if (edges[e + 2] >= 0) {
            // Right
            const size_t t = size_t(edges[e + 2]) * 4;
            if (tris[t] == -1) {
                tris[t] = edges[e + 1];
                tris[t + 1] = edges[e];
            } else if (tris[t] == edges[e]) {
                tris[t + 2] = edges[e + 1];
            } else if (tris[t + 1] == edges[e + 1]) {
                tris[t + 2] = edges[e];
            }
        }
    }

    // Remove dangling faces
    for (int32_t i = 0; i < int32_t(tris.size() / 4); ++i) {
        const size_t t = size_t(i) * 4;
        if (tris[t] == -1 || tris[t + 1] == -1 || tris[t + 2] == -1) {
            ctx.warn("delaunayHull: Removing dangling face " + std::to_string(i) + " [" + std::to_string(tris[t]) + "," +
                     std::to_string(tris[t + 1]) + "," + std::to_string(tris[t + 2]) + "].");
            const size_t last = tris.size() - 4;
            tris[t] = tris[last];
            tris[t + 1] = tris[last + 1];
            tris[t + 2] = tris[last + 2];
            tris[t + 3] = tris[last + 3];
            tris.resize(last);
            --i;
        }
    }
}

void triangulateHull(const double* verts, int32_t nhull, const int32_t* hull, int32_t nin, std::vector<int32_t>& tris) {
    // The loop below never terminates for nhull < 3; that cannot happen any more
    // (see the sampleDist <= 0 case in buildPolyDetail), keep a guard anyway.
    if (nhull < 3) return;

    int32_t start = 0;
    int32_t left = 1;
    int32_t right = nhull - 1;

    Vec2 hullPrev, hullCurrent, hullNext, hullRight;

    // Start from an ear with shortest perimeter.
    double dmin = MAX_VALUE;
    for (int32_t i = 0; i < nhull; i++) {
        if (hull[i] >= nin) continue; // Ears are triangles with original vertices as middle vertex
        const int32_t pi = prev(i, nhull);
        const int32_t ni = next(i, nhull);
        const int32_t pv = hull[pi] * 3;
        const int32_t cv = hull[i] * 3;
        const int32_t nv = hull[ni] * 3;
        // Calculate triangle perimeter using 2D distances
        getVec2XZ(hullPrev, verts, pv);
        getVec2XZ(hullCurrent, verts, cv);
        getVec2XZ(hullNext, verts, nv);

        const double d =
            vec2::distance(hullPrev, hullCurrent) + vec2::distance(hullCurrent, hullNext) + vec2::distance(hullNext, hullPrev);
        if (d < dmin) {
            start = i;
            left = ni;
            right = pi;
            dmin = d;
        }
    }

    // Add first triangle
    tris.push_back(hull[start]);
    tris.push_back(hull[left]);
    tris.push_back(hull[right]);
    tris.push_back(0);

    // Triangulate the polygon by moving left or right
    while (next(left, nhull) != right) {
        // Check to see if we should advance left or right.
        const int32_t nleft = next(left, nhull);
        const int32_t nright = prev(right, nhull);

        const int32_t cvleft = hull[left] * 3;
        const int32_t nvleft = hull[nleft] * 3;
        const int32_t cvright = hull[right] * 3;
        const int32_t nvright = hull[nright] * 3;
        // Calculate distances for left and right triangulation options
        getVec2XZ(hullPrev, verts, cvleft);
        getVec2XZ(hullCurrent, verts, nvleft);
        getVec2XZ(hullNext, verts, cvright);
        getVec2XZ(hullRight, verts, nvright);

        const double dleft = vec2::distance(hullPrev, hullCurrent) + vec2::distance(hullCurrent, hullNext);
        const double dright = vec2::distance(hullNext, hullRight) + vec2::distance(hullPrev, hullRight);

        if (dleft < dright) {
            tris.push_back(hull[left]);
            tris.push_back(hull[nleft]);
            tris.push_back(hull[right]);
            tris.push_back(0);
            left = nleft;
        } else {
            tris.push_back(hull[left]);
            tris.push_back(hull[nright]);
            tris.push_back(hull[right]);
            tris.push_back(0);
            right = nright;
        }
    }
}

// Check if edge is on hull
bool onHull(int32_t a, int32_t b, int32_t nhull, const int32_t* hull) {
    // All internal sampled points come after the hull so we can early out for those.
    if (a >= nhull || b >= nhull) return false;

    for (int32_t j = nhull - 1, i = 0; i < nhull; j = i++) {
        if (a == hull[j] && b == hull[i]) return true;
    }
    return false;
}

// Set triangle flags for boundary edges
void setTriFlags(std::vector<int32_t>& tris, int32_t nhull, const int32_t* hull) {
    for (size_t i = 0; i < tris.size(); i += 4) {
        const int32_t a = tris[i];
        const int32_t b = tris[i + 1];
        const int32_t c = tris[i + 2];
        int32_t flags = 0;
        flags |= (onHull(a, b, nhull, hull) ? DETAIL_EDGE_BOUNDARY : 0) << 0;
        flags |= (onHull(b, c, nhull, hull) ? DETAIL_EDGE_BOUNDARY : 0) << 2;
        flags |= (onHull(c, a, nhull, hull) ? DETAIL_EDGE_BOUNDARY : 0) << 4;
        tris[i + 3] = flags;
    }
}

constexpr int32_t SEED_ARRAY_WITH_POLY_CENTER_OFFSET[9][2] = {
    {0, 0}, {-1, -1}, {0, -1}, {1, -1}, {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0},
};

// Seed array with polygon center for height data collection
void seedArrayWithPolyCenter(BuildContext& ctx, const CompactHeightfield& chf, const int32_t* poly, int32_t polyStart,
                             int32_t nPolys, const int32_t* verts, int32_t bs, HeightPatch& hp, std::vector<int32_t>& array) {
    // Note: Reads to the compact heightfield are offset by border size (bs)
    // since border size offset is already removed from the polymesh vertices.

    const auto& offset = SEED_ARRAY_WITH_POLY_CENTER_OFFSET;

    // Find cell closest to a poly vertex
    int32_t startCellX = 0;
    int32_t startCellY = 0;
    int32_t startSpanIndex = -1;
    int32_t dmin = UNSET_HEIGHT;

    for (int32_t j = 0; j < nPolys && dmin > 0; ++j) {
        for (int32_t k = 0; k < 9 && dmin > 0; ++k) {
            const size_t v = size_t(poly[polyStart + j]) * 3;
            const int32_t ax = verts[v] + offset[k][0];
            const int32_t ay = verts[v + 1];
            const int32_t az = verts[v + 2] + offset[k][1];
            if (ax < hp.xmin || ax >= hp.xmin + hp.width || az < hp.ymin || az >= hp.ymin + hp.height) continue;

            const CompactHeightfieldCell& c = chf.cells[size_t(ax + bs + (az + bs) * chf.width)];
            for (int32_t i = c.index, ni = c.index + c.count; i < ni && dmin > 0; ++i) {
                const CompactHeightfieldSpan& s = chf.spans[size_t(i)];
                const int32_t d = std::abs(ay - s.y);
                if (d < dmin) {
                    startCellX = ax;
                    startCellY = az;
                    startSpanIndex = i;
                    dmin = d;
                }
            }
        }
    }

    // Find center of the polygon
    double pcx = 0;
    double pcy = 0;
    for (int32_t j = 0; j < nPolys; ++j) {
        const size_t v = size_t(poly[polyStart + j]) * 3;
        pcx += verts[v];
        pcy += verts[v + 2];
    }
    pcx = std::floor(pcx / nPolys);
    pcy = std::floor(pcy / nPolys);

    array.clear();

    if (startSpanIndex == -1) {
        // chf.spans[-1] would be dereferenced further down. Leave the patch unset instead.
        ctx.error("seedArrayWithPolyCenter: no compact heightfield span found near the polygon");
        std::fill(hp.data.begin(), hp.data.end(), UNSET_HEIGHT);
        return;
    }

    // Use seeds array as a stack for DFS
    array.push_back(startCellX);
    array.push_back(startCellY);
    array.push_back(startSpanIndex);

    int32_t dirs[4] = {0, 1, 2, 3};
    std::fill(hp.data.begin(), hp.data.end(), 0);

    // DFS to move to the center. Note that we need a DFS here and can not just move
    // directly towards the center without recording intermediate nodes, even though the polygons
    // are convex. In very rare we can get stuck due to contour simplification if we do not
    // record nodes.
    int32_t cx = -1;
    int32_t cy = -1;
    int32_t ci = -1;
    while (true) {
        if (array.size() < 3) {
            ctx.warn("Walk towards polygon center failed to reach center");
            break;
        }

        ci = array.back();
        array.pop_back();
        cy = array.back();
        array.pop_back();
        cx = array.back();
        array.pop_back();

        if (cx == pcx && cy == pcy) break;

        // If we are already at the correct X-position, prefer direction
        // directly towards the center in the Y-axis; otherwise prefer
        // direction in the X-axis
        int32_t directDir;
        if (cx == pcx) {
            directDir = getDirForOffset(0, pcy > cy ? 1 : -1);
        } else {
            directDir = getDirForOffset(pcx > cx ? 1 : -1, 0);
        }

        // Push the direct dir last so we start with this on next iteration
        std::swap(dirs[directDir], dirs[3]);

        const CompactHeightfieldSpan& cs = chf.spans[size_t(ci)];
        for (int32_t i = 0; i < 4; i++) {
            const int32_t dir = dirs[i];
            if (getCon(cs, dir) == NOT_CONNECTED) continue;

            const int32_t newX = cx + getDirOffsetX(dir);
            const int32_t newY = cy + getDirOffsetY(dir);

            const int32_t hpx = newX - hp.xmin;
            const int32_t hpy = newY - hp.ymin;
            if (hpx < 0 || hpx >= hp.width || hpy < 0 || hpy >= hp.height) continue;

            if (hp.data[size_t(hpx + hpy * hp.width)] != 0) continue;

            hp.data[size_t(hpx + hpy * hp.width)] = 1;
            array.push_back(newX);
            array.push_back(newY);
            array.push_back(chf.cells[size_t(newX + bs + (newY + bs) * chf.width)].index + getCon(cs, dir));
        }

        // restore dirs array
        std::swap(dirs[directDir], dirs[3]);
    }

    array.clear();

    // getHeightData seeds are given in coordinates with borders
    array.push_back(cx + bs);
    array.push_back(cy + bs);
    array.push_back(ci);

    std::fill(hp.data.begin(), hp.data.end(), UNSET_HEIGHT);
    const CompactHeightfieldSpan& cs = chf.spans[size_t(ci)];
    const int64_t index = int64_t(cx - hp.xmin) + int64_t(cy - hp.ymin) * int64_t(hp.width);
    if (index >= 0 && index < int64_t(hp.data.size())) {
        hp.data[size_t(index)] = cs.y;
    }
}

// Get height data for a polygon
void getHeightData(BuildContext& ctx, const CompactHeightfield& chf, const int32_t* poly, int32_t polyStart, int32_t nPolys,
                   const int32_t* verts, int32_t bs, HeightPatch& hp, std::vector<int32_t>& queue, int32_t region) {
    // Note: Reads to the compact heightfield are offset by border size (bs)
    // since border size offset is already removed from the polymesh vertices.

    queue.clear();

    std::fill(hp.data.begin(), hp.data.end(), UNSET_HEIGHT);

    bool empty = true;

    // We cannot sample from this poly if it was created from polys of different regions.
    if (region != MULTIPLE_REGS) {
        // Copy the height from the same region, and mark region borders as seed points to fill the rest.
        for (int32_t hy = 0; hy < hp.height; hy++) {
            const int32_t y = hp.ymin + hy + bs;
            for (int32_t hx = 0; hx < hp.width; hx++) {
                const int32_t x = hp.xmin + hx + bs;
                const CompactHeightfieldCell& c = chf.cells[size_t(x + y * chf.width)];
                for (int32_t i = c.index, ni = c.index + c.count; i < ni; ++i) {
                    const CompactHeightfieldSpan& s = chf.spans[size_t(i)];
                    if (s.region == region) {
                        // Store height
                        hp.data[size_t(hx + hy * hp.width)] = s.y;
                        empty = false;

                        // If any of the neighbours is not in same region, add the current location as flood fill start
                        bool border = false;
                        for (int32_t dir = 0; dir < 4; ++dir) {
                            if (getCon(s, dir) != NOT_CONNECTED) {
                                const int32_t ax = x + getDirOffsetX(dir);
                                const int32_t ay = y + getDirOffsetY(dir);
                                const int32_t ai = chf.cells[size_t(ax + ay * chf.width)].index + getCon(s, dir);
                                const CompactHeightfieldSpan& as = chf.spans[size_t(ai)];
                                if (as.region != region) {
                                    border = true;
                                    break;
                                }
                            }
                        }
                        if (border) {
                            queue.push_back(x);
                            queue.push_back(y);
                            queue.push_back(i);
                        }
                        break;
                    }
                }
            }
        }
    }

    // if the polygon does not contain any points from the current region or if it could potentially be overlapping polygons
    if (empty) {
        seedArrayWithPolyCenter(ctx, chf, poly, polyStart, nPolys, verts, bs, hp, queue);
    }

    // BFS to collect height data. The queue is consumed through a plain head index; processed entries are never removed.
    size_t head = 0;
    while (head * 3 < queue.size()) {
        const int32_t cx = queue[head * 3];
        const int32_t cy = queue[head * 3 + 1];
        const int32_t ci = queue[head * 3 + 2];
        head++;

        const CompactHeightfieldSpan& cs = chf.spans[size_t(ci)];
        for (int32_t dir = 0; dir < 4; ++dir) {
            if (getCon(cs, dir) == NOT_CONNECTED) continue;

            const int32_t ax = cx + getDirOffsetX(dir);
            const int32_t ay = cy + getDirOffsetY(dir);
            const int32_t hx = ax - hp.xmin - bs;
            const int32_t hy = ay - hp.ymin - bs;

            if (hx < 0 || hx >= hp.width || hy < 0 || hy >= hp.height) continue;

            if (hp.data[size_t(hx + hy * hp.width)] != UNSET_HEIGHT) continue;

            const int32_t ai = chf.cells[size_t(ax + ay * chf.width)].index + getCon(cs, dir);
            const CompactHeightfieldSpan& as = chf.spans[size_t(ai)];

            hp.data[size_t(hx + hy * hp.width)] = as.y;

            queue.push_back(ax);
            queue.push_back(ay);
            queue.push_back(ai);
        }
    }
}

bool buildPolyDetail(BuildContext& ctx, const double* inVerts, int32_t nin, double sampleDist, double sampleMaxError,
                     int32_t heightSearchRadius, const CompactHeightfield& chf, const HeightPatch& hp, std::vector<double>& verts,
                     std::vector<int32_t>& tris, std::vector<int32_t>& edges, std::vector<double>& samples,
                     std::vector<int32_t>& hullStorage) {
    double edge[(MAX_VERTS_PER_EDGE + 1) * 3];
    // at most MAX_VERTS entries unless the poly itself has more vertices
    hullStorage.resize(size_t(std::max(MAX_VERTS, nin)));
    int32_t* hull = hullStorage.data();
    int32_t nhull = 0;

    int32_t nverts = nin;

    // Copy input vertices
    verts.assign(inVerts, inVerts + size_t(nin) * 3);

    // Clear arrays
    edges.clear();
    tris.clear();

    const double cs = chf.cellSize;
    const double ics = 1.0 / cs;

    // Calculate minimum extents of the polygon based on input data.
    const double minExtent = geometry::polyMinExtent(verts.data(), nverts);

    // Tessellate outlines.
    // This is done in separate pass in order to ensure
    // seamless height values across the ply boundaries.
    if (sampleDist > 0) {
        Vec3 vj, vi, pt, va, vb;
        for (int32_t i = 0, j = nin - 1; i < nin; j = i++) {
            int32_t vjStart = j * 3;
            int32_t viStart = i * 3;
            bool swapped = false;

            // Make sure the segments are always handled in same order
            // using lexological sort or else there will be seams.
            if (std::fabs(inVerts[vjStart] - inVerts[viStart]) < 1e-6) {
                if (inVerts[vjStart + 2] > inVerts[viStart + 2]) {
                    std::swap(viStart, vjStart);
                    swapped = true;
                }
            } else {
                if (inVerts[vjStart] > inVerts[viStart]) {
                    std::swap(viStart, vjStart);
                    swapped = true;
                }
            }

            vec3::fromBuffer(vj, inVerts, vjStart);
            vec3::fromBuffer(vi, inVerts, viStart);

            // Create samples along the edge.
            const double dx = vi[0] - vj[0];
            const double dy = vi[1] - vj[1];
            const double dz = vi[2] - vj[2];
            const double d = std::sqrt(dx * dx + dz * dz);
            double nnValue = 1 + std::floor(d / sampleDist);
            if (nnValue >= MAX_VERTS_PER_EDGE) nnValue = MAX_VERTS_PER_EDGE - 1;
            if (nverts + nnValue >= MAX_VERTS) nnValue = MAX_VERTS - 1 - nverts;
            // NaN (non-finite input) is treated as 0: no samples are kept
            const int32_t nn = nnValue == nnValue ? int32_t(nnValue) : 0;

            for (int32_t k = 0; k <= nn; ++k) {
                const double u = double(k) / double(nn);
                const int32_t pos = k * 3;
                edge[pos] = vj[0] + dx * u;
                edge[pos + 1] = vj[1] + dy * u;
                edge[pos + 2] = vj[2] + dz * u;
                edge[pos + 1] =
                    getHeight(edge[pos], edge[pos + 1], edge[pos + 2], cs, ics, chf.cellHeight, heightSearchRadius, hp) *
                    chf.cellHeight;
            }

            // Simplify samples.
            int32_t idx[MAX_VERTS_PER_EDGE + 1] = {0};
            idx[0] = 0;
            idx[1] = nn;
            int32_t nidx = 2;

            for (int32_t k = 0; k < nidx - 1;) {
                const int32_t a = idx[k];
                const int32_t b = idx[k + 1];
                const int32_t vaStart = a * 3;
                const int32_t vbStart = b * 3;

                // Find maximum deviation along the segment.
                double maxd = 0;
                int32_t maxi = -1;
                for (int32_t m = a + 1; m < b; ++m) {
                    vec3::fromBuffer(pt, edge, m * 3);
                    vec3::fromBuffer(va, edge, vaStart);
                    vec3::fromBuffer(vb, edge, vbStart);

                    const double dev = geometry::distancePtSeg(pt, va, vb);

                    if (dev > maxd) {
                        maxd = dev;
                        maxi = m;
                    }
                }

                // If the max deviation is larger than accepted error,
                // add new point, else continue to next segment.
                if (maxi != -1 && maxd > sampleMaxError * sampleMaxError) {
                    for (int32_t m = nidx; m > k; --m) {
                        idx[m] = idx[m - 1];
                    }
                    idx[k + 1] = maxi;
                    nidx++;
                } else {
                    ++k;
                }
            }

            hull[nhull++] = j;
            // Add new vertices.
            if (swapped) {
                for (int32_t k = nidx - 2; k > 0; --k) {
                    verts.push_back(edge[idx[k] * 3]);
                    verts.push_back(edge[idx[k] * 3 + 1]);
                    verts.push_back(edge[idx[k] * 3 + 2]);

                    hull[nhull++] = nverts;
                    nverts++;
                }
            } else {
                for (int32_t k = 1; k < nidx - 1; ++k) {
                    verts.push_back(edge[idx[k] * 3]);
                    verts.push_back(edge[idx[k] * 3 + 1]);
                    verts.push_back(edge[idx[k] * 3 + 2]);

                    hull[nhull++] = nverts;
                    nverts++;
                }
            }
        }
    }

    // With sampleDist <= 0 no hull vertices are generated and triangulateHull would have nothing to work
    // with. Use the polygon outline as the hull, i.e. triangulate the polygon without tessellation.
    if (!(sampleDist > 0)) {
        for (int32_t i = 0; i < nin; i++) hull[nhull++] = i;
    }

    // If the polygon minimum extent is small (sliver or small triangle), do not try to add internal points.
    if (minExtent < sampleDist * 2) {
        triangulateHull(verts.data(), nhull, hull, nin, tris);
        setTriFlags(tris, nhull, hull);
        return true;
    }

    // Tessellate the base mesh using triangulateHull
    triangulateHull(verts.data(), nhull, hull, nin, tris);

    if (tris.empty()) {
        ctx.warn("buildPolyDetail: Could not triangulate polygon (" + std::to_string(nverts) + " verts).");
        return true;
    }

    if (sampleDist > 0) {
        // Create sample locations in a grid.
        Vec3 bmin{inVerts[0], inVerts[1], inVerts[2]};
        Vec3 bmax{inVerts[0], inVerts[1], inVerts[2]};
        for (int32_t i = 1; i < nin; ++i) {
            bmin[0] = js::min(bmin[0], inVerts[i * 3]);
            bmin[1] = js::min(bmin[1], inVerts[i * 3 + 1]);
            bmin[2] = js::min(bmin[2], inVerts[i * 3 + 2]);
            bmax[0] = js::max(bmax[0], inVerts[i * 3]);
            bmax[1] = js::max(bmax[1], inVerts[i * 3 + 1]);
            bmax[2] = js::max(bmax[2], inVerts[i * 3 + 2]);
        }
        const double x0 = std::floor(bmin[0] / sampleDist);
        const double x1 = std::ceil(bmax[0] / sampleDist);
        const double z0 = std::floor(bmin[2] / sampleDist);
        const double z1 = std::ceil(bmax[2] / sampleDist);
        samples.clear();
        Vec3 gridPt;
        for (double z = z0; z < z1; ++z) {
            for (double x = x0; x < x1; ++x) {
                vec3::set(gridPt, x * sampleDist, (bmax[1] + bmin[1]) * 0.5, z * sampleDist);
                // Make sure the samples are not too close to the edges.
                if (geometry::distToPoly(nin, inVerts, gridPt) > -sampleDist / 2) continue;
                samples.push_back(x);
                samples.push_back(getHeight(gridPt[0], gridPt[1], gridPt[2], cs, ics, chf.cellHeight, heightSearchRadius, hp));
                samples.push_back(z);
                samples.push_back(0); // Not added
            }
        }

        // Add the samples starting from the one that has the most error.
        const int32_t nsamples = int32_t(samples.size() / 4);
        Vec3 bestpt, samplePt;
        for (int32_t iter = 0; iter < nsamples; ++iter) {
            if (nverts >= MAX_VERTS) break;

            // Find sample with most error.
            vec3::set(bestpt, 0, 0, 0);
            double bestd = 0;
            int32_t besti = -1;
            for (int32_t i = 0; i < nsamples; ++i) {
                const size_t s = size_t(i) * 4;
                if (samples[s + 3] != 0) continue; // skip added.
                vec3::set(samplePt, samples[s] * sampleDist + getJitterX(i) * cs * 0.1, samples[s + 1] * chf.cellHeight,
                          samples[s + 2] * sampleDist + getJitterY(i) * cs * 0.1);
                const double d = geometry::distToTriMesh(samplePt, verts.data(), tris.data(), int(tris.size() / 4));
                if (d < 0) continue; // did not hit the mesh.
                if (d > bestd) {
                    bestd = d;
                    besti = i;
                    bestpt = samplePt;
                }
            }
            // If the max error is within accepted threshold, stop tesselating.
            if (bestd <= sampleMaxError || besti == -1) break;
            // Mark sample as added.
            samples[size_t(besti) * 4 + 3] = 1;
            // Add the new sample point.
            verts.push_back(bestpt[0]);
            verts.push_back(bestpt[1]);
            verts.push_back(bestpt[2]);
            nverts++;

            // Create new triangulation.
            // TODO: Incremental add instead of full rebuild.
            edges.clear();
            tris.clear();
            delaunayHull(ctx, nverts, verts.data(), nhull, hull, tris, edges);
        }
    }

    const int32_t ntris = int32_t(tris.size() / 4);
    if (ntris > MAX_TRIS) {
        tris.resize(size_t(MAX_TRIS) * 4);
        ctx.warn("buildPolyMeshDetail: Shrinking triangle count from " + std::to_string(ntris) + " to max " +
                 std::to_string(MAX_TRIS) + ".");
    }

    setTriFlags(tris, nhull, hull);

    return true;
}

} // namespace

void buildPolyMeshDetail(BuildContext& ctx, const PolyMesh& polyMesh, const CompactHeightfield& compactHeightfield,
                         double sampleDist, double sampleMaxError, PolyMeshDetail& dmesh) {
    const CompactHeightfield& chf = compactHeightfield;

    dmesh.meshes.clear();
    dmesh.vertices.clear();
    dmesh.triangles.clear();
    dmesh.nMeshes = 0;
    dmesh.nVertices = 0;
    dmesh.nTriangles = 0;

    if (polyMesh.nVertices == 0 || polyMesh.nPolys == 0) {
        return;
    }

    const int32_t nvp = polyMesh.maxVerticesPerPoly;
    const double cs = polyMesh.cellSize;
    const double ch = polyMesh.cellHeight;
    const Vec3 orig{polyMesh.bounds[0], polyMesh.bounds[1], polyMesh.bounds[2]};
    const int32_t borderSize = polyMesh.borderSize;
    const int32_t heightSearchRadius = int32_t(js::max(1, std::ceil(polyMesh.maxEdgeError)));
    const int32_t* meshPolys = polyMesh.polys.data();
    const int32_t* meshVertices = polyMesh.vertices.data();

    HeightPatch hp;

    int32_t maxhw = 0;
    int32_t maxhh = 0;

    // Calculate bounds for each polygon
    std::vector<int32_t> bounds(size_t(polyMesh.nPolys) * 4);
    std::vector<double> poly(size_t(nvp) * 3);

    // Find max size for a polygon area.
    for (int32_t i = 0; i < polyMesh.nPolys; ++i) {
        const int32_t p = i * nvp;
        int32_t xmin = chf.width;
        int32_t xmax = 0;
        int32_t ymin = chf.height;
        int32_t ymax = 0;
        for (int32_t j = 0; j < nvp; ++j) {
            if (meshPolys[p + j] == MESH_NULL_IDX) break;
            const size_t v = size_t(meshPolys[p + j]) * 3;
            xmin = std::min(xmin, meshVertices[v]);
            xmax = std::max(xmax, meshVertices[v]);
            ymin = std::min(ymin, meshVertices[v + 2]);
            ymax = std::max(ymax, meshVertices[v + 2]);
        }
        bounds[size_t(i) * 4] = std::max(0, xmin - 1);
        bounds[size_t(i) * 4 + 1] = std::min(chf.width, xmax + 1);
        bounds[size_t(i) * 4 + 2] = std::max(0, ymin - 1);
        bounds[size_t(i) * 4 + 3] = std::min(chf.height, ymax + 1);
        if (bounds[size_t(i) * 4] >= bounds[size_t(i) * 4 + 1] || bounds[size_t(i) * 4 + 2] >= bounds[size_t(i) * 4 + 3])
            continue;
        maxhw = std::max(maxhw, bounds[size_t(i) * 4 + 1] - bounds[size_t(i) * 4]);
        maxhh = std::max(maxhh, bounds[size_t(i) * 4 + 3] - bounds[size_t(i) * 4 + 2]);
    }

    hp.data.assign(size_t(maxhw) * size_t(maxhh), 0);

    dmesh.meshes.assign(size_t(polyMesh.nPolys) * 4, 0);
    dmesh.nMeshes = polyMesh.nPolys;

    std::vector<int32_t> edges;
    std::vector<int32_t> tris;
    std::vector<int32_t> arr;
    std::vector<double> samples;
    std::vector<double> verts;
    std::vector<int32_t> hull;

    for (int32_t i = 0; i < polyMesh.nPolys; ++i) {
        const int32_t p = i * nvp;

        // Store polygon vertices for processing.
        int32_t npoly = 0;
        for (int32_t j = 0; j < nvp; ++j) {
            if (meshPolys[p + j] == MESH_NULL_IDX) break;
            const size_t v = size_t(meshPolys[p + j]) * 3;
            poly[size_t(j) * 3] = meshVertices[v] * cs;
            poly[size_t(j) * 3 + 1] = meshVertices[v + 1] * ch;
            poly[size_t(j) * 3 + 2] = meshVertices[v + 2] * cs;
            npoly++;
        }

        // Get the height data from the area of the polygon.
        hp.xmin = bounds[size_t(i) * 4];
        hp.ymin = bounds[size_t(i) * 4 + 2];
        hp.width = bounds[size_t(i) * 4 + 1] - bounds[size_t(i) * 4];
        hp.height = bounds[size_t(i) * 4 + 3] - bounds[size_t(i) * 4 + 2];
        getHeightData(ctx, chf, meshPolys, p, npoly, meshVertices, borderSize, hp, arr, polyMesh.regions[size_t(i)]);

        // Build detail mesh.
        if (!buildPolyDetail(ctx, poly.data(), npoly, sampleDist, sampleMaxError, heightSearchRadius, chf, hp, verts, tris, edges,
                             samples, hull)) {
            // unreachable: buildPolyDetail always succeeds. The mesh entry stays zero
            ctx.error("buildPolyMeshDetail: Failed to build detail mesh for poly " + std::to_string(i) + ".");
            continue;
        }

        // Move detail verts to world space.
        for (size_t k = 0; k < verts.size(); k += 3) {
            verts[k] += orig[0];
            verts[k + 1] += orig[1] + chf.cellHeight; // Is this offset necessary?
            verts[k + 2] += orig[2];
        }

        // Store detail submesh.
        const int32_t ntris = int32_t(tris.size() / 4);

        dmesh.meshes[size_t(i) * 4] = dmesh.nVertices;
        dmesh.meshes[size_t(i) * 4 + 1] = int32_t(verts.size() / 3);
        dmesh.meshes[size_t(i) * 4 + 2] = dmesh.nTriangles;
        dmesh.meshes[size_t(i) * 4 + 3] = ntris;

        // Store vertices
        dmesh.vertices.insert(dmesh.vertices.end(), verts.begin(), verts.end());
        dmesh.nVertices += int32_t(verts.size() / 3);

        // Store triangles
        dmesh.triangles.insert(dmesh.triangles.end(), tris.begin(), tris.end());
        dmesh.nTriangles += ntris;
    }
}

} // namespace navcat
