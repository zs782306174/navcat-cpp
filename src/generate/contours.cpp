#include <algorithm>

#include "navcat/generate.h"

namespace navcat {

namespace {

// Maximum number of iterations for contour walking to prevent infinite loops
constexpr int32_t MAX_CONTOUR_WALK_ITERATIONS = 40000;

inline int32_t neighbourIndex(const CompactHeightfield& chf, int32_t x, int32_t y, const CompactHeightfieldSpan& span,
                              int32_t dir) {
    const int32_t ax = x + getDirOffsetX(dir);
    const int32_t ay = y + getDirOffsetY(dir);
    return chf.cells[size_t(ax + ay * chf.width)].index + getCon(span, dir);
}

inline int32_t regionAndArea(const CompactHeightfield& chf, int32_t i) {
    return chf.spans[size_t(i)].region | (int32_t(chf.areas[size_t(i)]) << 16);
}

// Helper function to get corner height
int32_t getCornerHeight(int32_t x, int32_t y, int32_t i, int32_t dir, const CompactHeightfield& chf, bool& isBorderVertex) {
    const CompactHeightfieldSpan& s = chf.spans[size_t(i)];
    int32_t ch = s.y;
    const int32_t dirp = (dir + 1) & 0x3;

    int32_t regs[4] = {0, 0, 0, 0};

    // Combine region and area codes in order to prevent
    // border vertices which are in between two areas to be removed.
    regs[0] = regionAndArea(chf, i);

    if (getCon(s, dir) != NOT_CONNECTED) {
        const int32_t ax = x + getDirOffsetX(dir);
        const int32_t ay = y + getDirOffsetY(dir);
        const int32_t ai = chf.cells[size_t(ax + ay * chf.width)].index + getCon(s, dir);
        const CompactHeightfieldSpan& as = chf.spans[size_t(ai)];
        ch = std::max(ch, as.y);
        regs[1] = regionAndArea(chf, ai);
        if (getCon(as, dirp) != NOT_CONNECTED) {
            const int32_t ai2 = neighbourIndex(chf, ax, ay, as, dirp);
            const CompactHeightfieldSpan& as2 = chf.spans[size_t(ai2)];
            ch = std::max(ch, as2.y);
            regs[2] = regionAndArea(chf, ai2);
        }
    }
    if (getCon(s, dirp) != NOT_CONNECTED) {
        const int32_t ax = x + getDirOffsetX(dirp);
        const int32_t ay = y + getDirOffsetY(dirp);
        const int32_t ai = chf.cells[size_t(ax + ay * chf.width)].index + getCon(s, dirp);
        const CompactHeightfieldSpan& as = chf.spans[size_t(ai)];
        ch = std::max(ch, as.y);
        regs[3] = regionAndArea(chf, ai);
        if (getCon(as, dir) != NOT_CONNECTED) {
            const int32_t ai2 = neighbourIndex(chf, ax, ay, as, dir);
            const CompactHeightfieldSpan& as2 = chf.spans[size_t(ai2)];
            ch = std::max(ch, as2.y);
            regs[2] = regionAndArea(chf, ai2);
        }
    }

    // Check if the vertex is special edge vertex, these vertices will be removed later.
    for (int32_t j = 0; j < 4; ++j) {
        const int32_t a = j;
        const int32_t b = (j + 1) & 0x3;
        const int32_t c = (j + 2) & 0x3;
        const int32_t d = (j + 3) & 0x3;

        // The vertex is a border vertex there are two same exterior cells in a row,
        // followed by two interior cells and none of the regions are out of bounds.
        const bool twoSameExts = (regs[a] & regs[b] & BORDER_REG) != 0 && regs[a] == regs[b];
        const bool twoInts = ((regs[c] | regs[d]) & BORDER_REG) == 0;
        const bool intsSameArea = (regs[c] >> 16) == (regs[d] >> 16);
        const bool noZeros = regs[a] != 0 && regs[b] != 0 && regs[c] != 0 && regs[d] != 0;
        if (twoSameExts && twoInts && intsSameArea && noZeros) {
            isBorderVertex = true;
            break;
        }
    }

    return ch;
}

// Helper function to walk contour
void walkContour(BuildContext& ctx, int32_t x, int32_t y, int32_t i, const CompactHeightfield& chf, std::vector<int32_t>& flags,
                 std::vector<int32_t>& points) {
    // Choose the first non-connected edge
    int32_t dir = 0;
    while ((flags[size_t(i)] & (1 << dir)) == 0) {
        dir++;
    }

    const int32_t startDir = dir;
    const int32_t starti = i;

    const uint8_t area = chf.areas[size_t(i)];

    int32_t iter = 0;
    int32_t currentX = x;
    int32_t currentY = y;
    int32_t currentI = i;

    while (++iter < MAX_CONTOUR_WALK_ITERATIONS) {
        if (flags[size_t(currentI)] & (1 << dir)) {
            // Choose the edge corner
            bool isBorderVertex = false;
            bool isAreaBorder = false;
            int32_t px = currentX;
            const int32_t py = getCornerHeight(currentX, currentY, currentI, dir, chf, isBorderVertex);
            int32_t pz = currentY;
            switch (dir) {
            case 0:
                pz++;
                break;
            case 1:
                px++;
                pz++;
                break;
            case 2:
                px++;
                break;
            }
            int32_t r = 0;
            const CompactHeightfieldSpan& s = chf.spans[size_t(currentI)];
            if (getCon(s, dir) != NOT_CONNECTED) {
                const int32_t ai = neighbourIndex(chf, currentX, currentY, s, dir);
                r = chf.spans[size_t(ai)].region;
                if (area != chf.areas[size_t(ai)]) {
                    isAreaBorder = true;
                }
            }
            if (isBorderVertex) {
                r |= BORDER_VERTEX;
            }
            if (isAreaBorder) {
                r |= AREA_BORDER;
            }
            points.push_back(px);
            points.push_back(py);
            points.push_back(pz);
            points.push_back(r);

            flags[size_t(currentI)] &= ~(1 << dir); // Remove visited edges
            dir = (dir + 1) & 0x3;                  // Rotate CW
        } else {
            int32_t ni = -1;
            const int32_t nx = currentX + getDirOffsetX(dir);
            const int32_t ny = currentY + getDirOffsetY(dir);
            const CompactHeightfieldSpan& s = chf.spans[size_t(currentI)];
            if (getCon(s, dir) != NOT_CONNECTED) {
                const CompactHeightfieldCell& nc = chf.cells[size_t(nx + ny * chf.width)];
                ni = nc.index + getCon(s, dir);
            }
            if (ni == -1) {
                // Should not happen.
                ctx.warn("walkContour: encountered unexpected disconnected neighbour at (" + std::to_string(currentX) + ", " +
                         std::to_string(currentY) + ")");
                return;
            }
            currentX = nx;
            currentY = ny;
            currentI = ni;
            dir = (dir + 3) & 0x3; // Rotate CCW
        }

        if (starti == currentI && startDir == dir) {
            break;
        }
    }
}

// Helper function to calculate distance from point to line segment
double distancePtSeg(double x, double z, double px, double pz, double qx, double qz) {
    const double pqx = qx - px;
    const double pqz = qz - pz;
    const double dx = x - px;
    const double dz = z - pz;
    const double d = pqx * pqx + pqz * pqz;
    double t = pqx * dx + pqz * dz;
    if (d > 0) {
        t /= d;
    }
    if (t < 0) {
        t = 0;
    } else if (t > 1) {
        t = 1;
    }

    const double finalDx = px + t * pqx - x;
    const double finalDz = pz + t * pqz - z;

    return finalDx * finalDx + finalDz * finalDz;
}

/** inserts points[maxi] after simplified vertex i */
void insertSimplifiedPoint(std::vector<int32_t>& simplified, int32_t i, const std::vector<int32_t>& points, int32_t maxi) {
    // Add space for the new point.
    const size_t oldLength = simplified.size();
    simplified.resize(oldLength + 4);
    const int32_t n = int32_t(simplified.size() / 4);
    for (int32_t j = n - 1; j > i; --j) {
        simplified[size_t(j) * 4 + 0] = simplified[size_t(j - 1) * 4 + 0];
        simplified[size_t(j) * 4 + 1] = simplified[size_t(j - 1) * 4 + 1];
        simplified[size_t(j) * 4 + 2] = simplified[size_t(j - 1) * 4 + 2];
        simplified[size_t(j) * 4 + 3] = simplified[size_t(j - 1) * 4 + 3];
    }
    // Add the point.
    simplified[size_t(i + 1) * 4 + 0] = points[size_t(maxi) * 4 + 0];
    simplified[size_t(i + 1) * 4 + 1] = points[size_t(maxi) * 4 + 1];
    simplified[size_t(i + 1) * 4 + 2] = points[size_t(maxi) * 4 + 2];
    simplified[size_t(i + 1) * 4 + 3] = maxi;
}

// Helper function to simplify contour
void simplifyContour(const std::vector<int32_t>& points, std::vector<int32_t>& simplified, double maxError, double maxEdgeLen,
                     int32_t buildFlags) {
    // Add initial points.
    bool hasConnections = false;
    for (size_t i = 0; i < points.size(); i += 4) {
        if ((points[i + 3] & CONTOUR_REG_MASK) != 0) {
            hasConnections = true;
            break;
        }
    }

    if (hasConnections) {
        // The contour has some portals to other regions.
        // Add a new point to every location where the region changes.
        for (int32_t i = 0, ni = int32_t(points.size() / 4); i < ni; ++i) {
            const int32_t ii = (i + 1) % ni;
            const bool differentRegs =
                (points[size_t(i) * 4 + 3] & CONTOUR_REG_MASK) != (points[size_t(ii) * 4 + 3] & CONTOUR_REG_MASK);
            const bool areaBorders = (points[size_t(i) * 4 + 3] & AREA_BORDER) != (points[size_t(ii) * 4 + 3] & AREA_BORDER);
            if (differentRegs || areaBorders) {
                simplified.push_back(points[size_t(i) * 4 + 0]);
                simplified.push_back(points[size_t(i) * 4 + 1]);
                simplified.push_back(points[size_t(i) * 4 + 2]);
                simplified.push_back(i);
            }
        }
    }

    if (simplified.empty()) {
        // If there is no connections at all,
        // create some initial points for the simplification process.
        // Find lower-left and upper-right vertices of the contour.
        int32_t llx = points[0];
        int32_t lly = points[1];
        int32_t llz = points[2];
        int32_t lli = 0;
        int32_t urx = points[0];
        int32_t ury = points[1];
        int32_t urz = points[2];
        int32_t uri = 0;
        for (size_t i = 0; i < points.size(); i += 4) {
            const int32_t x = points[i + 0];
            const int32_t y = points[i + 1];
            const int32_t z = points[i + 2];
            if (x < llx || (x == llx && z < llz)) {
                llx = x;
                lly = y;
                llz = z;
                lli = int32_t(i / 4);
            }
            if (x > urx || (x == urx && z > urz)) {
                urx = x;
                ury = y;
                urz = z;
                uri = int32_t(i / 4);
            }
        }
        simplified.push_back(llx);
        simplified.push_back(lly);
        simplified.push_back(llz);
        simplified.push_back(lli);

        simplified.push_back(urx);
        simplified.push_back(ury);
        simplified.push_back(urz);
        simplified.push_back(uri);
    }

    // Add points until all raw points are within
    // error tolerance to the simplified shape.
    const int32_t pn = int32_t(points.size() / 4);
    for (int32_t i = 0; i < int32_t(simplified.size() / 4);) {
        const int32_t ii = (i + 1) % int32_t(simplified.size() / 4);

        const int32_t ax = simplified[size_t(i) * 4 + 0];
        const int32_t az = simplified[size_t(i) * 4 + 2];
        const int32_t ai = simplified[size_t(i) * 4 + 3];

        const int32_t bx = simplified[size_t(ii) * 4 + 0];
        const int32_t bz = simplified[size_t(ii) * 4 + 2];
        const int32_t bi = simplified[size_t(ii) * 4 + 3];

        // Find maximum deviation from the segment.
        double maxd = 0;
        int32_t maxi = -1;
        int32_t ci;
        int32_t cinc;
        int32_t endi;

        // Traverse the segment in lexilogical order so that the
        // max deviation is calculated similarly when traversing
        // opposite segments.
        int32_t segAx = ax;
        int32_t segAz = az;
        int32_t segBx = bx;
        int32_t segBz = bz;
        if (bx > ax || (bx == ax && bz > az)) {
            cinc = 1;
            ci = (ai + cinc) % pn;
            endi = bi;
        } else {
            cinc = pn - 1;
            ci = (bi + cinc) % pn;
            endi = ai;
            // Swap ax, bx and az, bz
            segAx = bx;
            segBx = ax;
            segAz = bz;
            segBz = az;
        }

        // Tessellate only outer edges or edges between areas.
        if ((points[size_t(ci) * 4 + 3] & CONTOUR_REG_MASK) == 0 || points[size_t(ci) * 4 + 3] & AREA_BORDER) {
            while (ci != endi) {
                const double d =
                    distancePtSeg(points[size_t(ci) * 4 + 0], points[size_t(ci) * 4 + 2], segAx, segAz, segBx, segBz);
                if (d > maxd) {
                    maxd = d;
                    maxi = ci;
                }
                ci = (ci + cinc) % pn;
            }
        }

        // If the max deviation is larger than accepted error,
        // add new point, else continue to next segment.
        if (maxi != -1 && maxd > maxError * maxError) {
            insertSimplifiedPoint(simplified, i, points, maxi);
        } else {
            ++i;
        }
    }

    // Split too long edges.
    if (maxEdgeLen > 0 && (buildFlags & (CONTOUR_TESS_WALL_EDGES | CONTOUR_TESS_AREA_EDGES)) != 0) {
        for (int32_t i = 0; i < int32_t(simplified.size() / 4);) {
            const int32_t ii = (i + 1) % int32_t(simplified.size() / 4);

            const int32_t ax = simplified[size_t(i) * 4 + 0];
            const int32_t az = simplified[size_t(i) * 4 + 2];
            const int32_t ai = simplified[size_t(i) * 4 + 3];

            const int32_t bx = simplified[size_t(ii) * 4 + 0];
            const int32_t bz = simplified[size_t(ii) * 4 + 2];
            const int32_t bi = simplified[size_t(ii) * 4 + 3];

            // Find maximum deviation from the segment.
            int32_t maxi = -1;
            const int32_t ci = (ai + 1) % pn;

            // Tessellate only outer edges or edges between areas.
            bool tess = false;
            // Wall edges.
            if (buildFlags & CONTOUR_TESS_WALL_EDGES && (points[size_t(ci) * 4 + 3] & CONTOUR_REG_MASK) == 0) {
                tess = true;
            }
            // Edges between areas.
            if (buildFlags & CONTOUR_TESS_AREA_EDGES && points[size_t(ci) * 4 + 3] & AREA_BORDER) {
                tess = true;
            }

            if (tess) {
                const double dx = double(bx - ax);
                const double dz = double(bz - az);
                if (dx * dx + dz * dz > maxEdgeLen * maxEdgeLen) {
                    // Round based on the segments in lexilogical order so that the
                    // max tesselation is consistent regardless in which direction
                    // segments are traversed.
                    const int32_t n = bi < ai ? bi + pn - ai : bi - ai;
                    if (n > 1) {
                        if (bx > ax || (bx == ax && bz > az)) {
                            maxi = (ai + n / 2) % pn;
                        } else {
                            maxi = (ai + (n + 1) / 2) % pn;
                        }
                    }
                }
            }

            // If an edge is too long, add a point to split it.
            if (maxi != -1) {
                insertSimplifiedPoint(simplified, i, points, maxi);
            } else {
                ++i;
            }
        }
    }

    for (size_t i = 0; i < simplified.size() / 4; ++i) {
        // The edge vertex flag is take from the current raw point,
        // and the neighbour region is take from the next raw point.
        const int32_t ai = (simplified[i * 4 + 3] + 1) % pn;
        const int32_t bi = simplified[i * 4 + 3];
        simplified[i * 4 + 3] =
            (points[size_t(ai) * 4 + 3] & (CONTOUR_REG_MASK | AREA_BORDER)) | (points[size_t(bi) * 4 + 3] & BORDER_VERTEX);
    }
}

// Helper function to calculate area of polygon
double calcAreaOfPolygon2D(const int32_t* verts, int32_t nverts) {
    double area = 0;
    for (int32_t i = 0, j = nverts - 1; i < nverts; j = i++) {
        const int32_t vi = i * 4;
        const int32_t vj = j * 4;
        area += double(verts[vi]) * double(verts[vj + 2]) - double(verts[vj]) * double(verts[vi + 2]);
    }
    return std::floor((area + 1) / 2);
}

// Helper functions for polygon operations
inline int32_t prev(int32_t i, int32_t n) { return i - 1 >= 0 ? i - 1 : n - 1; }
inline int32_t next(int32_t i, int32_t n) { return i + 1 < n ? i + 1 : 0; }

inline double area2(const Vec2& a, const Vec2& b, const Vec2& c) {
    return (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
}

// Returns true iff c is strictly to the left of the directed
// line through a to b.
inline bool left(const Vec2& a, const Vec2& b, const Vec2& c) { return area2(a, b, c) < 0; }

inline bool leftOn(const Vec2& a, const Vec2& b, const Vec2& c) { return area2(a, b, c) <= 0; }

inline bool collinear(const Vec2& a, const Vec2& b, const Vec2& c) { return area2(a, b, c) == 0; }

inline bool xorb(bool x, bool y) { return !x != !y; }

//	Returns true iff ab properly intersects cd: they share
//	a point interior to both segments.  The properness of the
//	intersection is ensured by using strict leftness.
bool intersectProp(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    // Eliminate improper cases.
    if (collinear(a, b, c) || collinear(a, b, d) || collinear(c, d, a) || collinear(c, d, b)) return false;

    return xorb(left(a, b, c), left(a, b, d)) && xorb(left(c, d, a), left(c, d, b));
}

// Returns T iff (a,b,c) are collinear and point c lies
// on the closed segment ab.
bool between(const Vec2& a, const Vec2& b, const Vec2& c) {
    if (!collinear(a, b, c)) return false;
    // If ab not vertical, check betweenness on x; else on y.
    if (a[0] != b[0])
        return (a[0] <= c[0] && c[0] <= b[0]) || (a[0] >= c[0] && c[0] >= b[0]);
    else
        return (a[1] <= c[1] && c[1] <= b[1]) || (a[1] >= c[1] && c[1] >= b[1]);
}

// Returns true iff segments ab and cd intersect, properly or improperly.
bool intersect(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    if (intersectProp(a, b, c, d))
        return true;
    else if (between(a, b, c) || between(a, b, d) || between(c, d, a) || between(c, d, b))
        return true;
    else
        return false;
}

bool intersectSegContour(const Vec2& d0, const Vec2& d1, int32_t i, int32_t n, const int32_t* verts) {
    Vec2 p0, p1;

    // For each edge (k,k+1) of P
    for (int32_t k = 0; k < n; k++) {
        const int32_t k1 = next(k, n);

        // Skip edges incident to i.
        if (i == k || i == k1) {
            continue;
        }

        vec2::set(p0, verts[k * 4], verts[k * 4 + 2]);
        vec2::set(p1, verts[k1 * 4], verts[k1 * 4 + 2]);

        if (vec2::equals(d0, p0) || vec2::equals(d1, p0) || vec2::equals(d0, p1) || vec2::equals(d1, p1)) {
            continue;
        }

        if (intersect(d0, d1, p0, p1)) {
            return true;
        }
    }

    return false;
}

bool inCone(int32_t i, int32_t n, const int32_t* verts, const Vec2& pj) {
    const int32_t piIdx = i * 4;
    const int32_t pi1Idx = next(i, n) * 4;
    const int32_t pin1Idx = prev(i, n) * 4;

    const Vec2 pi{double(verts[piIdx]), double(verts[piIdx + 2])};
    const Vec2 pi1{double(verts[pi1Idx]), double(verts[pi1Idx + 2])};
    const Vec2 pin1{double(verts[pin1Idx]), double(verts[pin1Idx + 2])};

    // If P[i] is a convex vertex [ i+1 left or on (i-1,i) ].
    if (leftOn(pin1, pi, pi1)) {
        return left(pi, pj, pin1) && left(pj, pi, pi1);
    }
    // Assume (i-1,i,i+1) not collinear.
    // else P[i] is reflex.
    return !(leftOn(pi, pj, pi1) && leftOn(pj, pi, pin1));
}

inline bool vequal(const int32_t* verticesA, int32_t vertexAIdx, const int32_t* verticesB, int32_t vertexBIdx) {
    const int32_t offsetA = vertexAIdx * 4;
    const int32_t offsetB = vertexBIdx * 4;
    return verticesA[offsetA] == verticesB[offsetB] && verticesA[offsetA + 2] == verticesB[offsetB + 2];
}

void removeDegenerateSegments(std::vector<int32_t>& simplified) {
    // Remove adjacent vertices which are equal on xz-plane,
    // or else the triangulator will get confused.
    // Iterate backwards to avoid index shifting issues when removing elements.
    int32_t npts = int32_t(simplified.size() / 4);
    for (int32_t i = npts - 1; i >= 0; --i) {
        const int32_t ni = next(i, npts);

        if (vequal(simplified.data(), i, simplified.data(), ni)) {
            // Degenerate segment, remove.
            for (int32_t j = i; j < int32_t(simplified.size() / 4) - 1; ++j) {
                simplified[size_t(j) * 4 + 0] = simplified[size_t(j + 1) * 4 + 0];
                simplified[size_t(j) * 4 + 1] = simplified[size_t(j + 1) * 4 + 1];
                simplified[size_t(j) * 4 + 2] = simplified[size_t(j + 1) * 4 + 2];
                simplified[size_t(j) * 4 + 3] = simplified[size_t(j + 1) * 4 + 3];
            }
            simplified.resize(simplified.size() - 4);
            npts--;
        }
    }
}

/**
 * Appends ca's vertices from ia (inclusive, wrapping back to ia) followed by
 * cb's from ib to the vertex storage and points ca at them. cb is emptied.
 */
bool mergeContours(ContourSet& contourSet, int32_t caIndex, int32_t cbIndex, int32_t ia, int32_t ib,
                   std::vector<int32_t>& verts) {
    const Contour& ca = contourSet.contours[size_t(caIndex)];
    const Contour& cb = contourSet.contours[size_t(cbIndex)];
    const int32_t* caVerts = contourSet.contourVertices(ca);
    const int32_t* cbVerts = contourSet.contourVertices(cb);

    verts.clear();

    // Copy contour A.
    for (int32_t i = 0; i <= ca.nVertices; ++i) {
        const int32_t srcIndex = ((ia + i) % ca.nVertices) * 4;
        verts.insert(verts.end(), caVerts + srcIndex, caVerts + srcIndex + 4);
    }

    // Copy contour B
    for (int32_t i = 0; i <= cb.nVertices; ++i) {
        const int32_t srcIndex = ((ib + i) % cb.nVertices) * 4;
        verts.insert(verts.end(), cbVerts + srcIndex, cbVerts + srcIndex + 4);
    }

    const int32_t nv = int32_t(verts.size() / 4);
    const int32_t vertBase = int32_t(contourSet.vertices.size() / 4);
    contourSet.vertices.insert(contourSet.vertices.end(), verts.begin(), verts.end());

    Contour& outCa = contourSet.contours[size_t(caIndex)];
    outCa.vertBase = vertBase;
    outCa.nVertices = nv;

    Contour& outCb = contourSet.contours[size_t(cbIndex)];
    outCb.nVertices = 0;

    return true;
}

struct ContourHole {
    int32_t contour = -1;
    int32_t minx = 0;
    int32_t minz = 0;
    int32_t leftmost = 0;
};

struct ContourRegion {
    /** contour index, -1 for none */
    int32_t outline = -1;
    std::vector<ContourHole> holes;
};

struct PotentialDiagonal {
    int32_t vert = 0;
    double dist = 0;
};

// Finds the lowest leftmost vertex of a contour.
void findLeftMostVertex(const ContourSet& contourSet, ContourHole& hole) {
    const Contour& contour = contourSet.contours[size_t(hole.contour)];
    const int32_t* vertices = contourSet.contourVertices(contour);
    int32_t minx = vertices[0];
    int32_t minz = vertices[2];
    int32_t leftmost = 0;
    for (int32_t i = 1; i < contour.nVertices; i++) {
        const int32_t x = vertices[i * 4 + 0];
        const int32_t z = vertices[i * 4 + 2];
        if (x < minx || (x == minx && z < minz)) {
            minx = x;
            minz = z;
            leftmost = i;
        }
    }
    hole.minx = minx;
    hole.minz = minz;
    hole.leftmost = leftmost;
}

/** compareHoles(a, b) < 0 */
bool compareHolesLess(const ContourHole& a, const ContourHole& b) {
    if (a.minx == b.minx) {
        return a.minz < b.minz;
    }
    return a.minx < b.minx;
}

void mergeRegionHoles(BuildContext& ctx, ContourSet& contourSet, ContourRegion& region, std::vector<int32_t>& mergeVerts) {
    // Sort holes from left to right.
    for (size_t i = 0; i < region.holes.size(); i++) {
        findLeftMostVertex(contourSet, region.holes[i]);
    }

    std::stable_sort(region.holes.begin(), region.holes.end(), compareHolesLess);

    const int32_t outlineIndex = region.outline;

    int32_t maxVerts = contourSet.contours[size_t(outlineIndex)].nVertices;
    for (size_t i = 0; i < region.holes.size(); i++) {
        maxVerts += contourSet.contours[size_t(region.holes[i].contour)].nVertices;
    }

    // initial capacity maxVerts; grows if the merged outline produces more candidates
    std::vector<PotentialDiagonal> diags(static_cast<size_t>(maxVerts));

    Vec2 corner, pt;

    // Merge holes into the outline one by one.
    for (size_t i = 0; i < region.holes.size(); i++) {
        const int32_t holeIndex = region.holes[i].contour;
        const int32_t holeNVertices = contourSet.contours[size_t(holeIndex)].nVertices;

        int32_t index = -1;
        int32_t bestVertex = region.holes[i].leftmost;
        for (int32_t iter = 0; iter < holeNVertices; iter++) {
            const Contour& outline = contourSet.contours[size_t(outlineIndex)];
            const int32_t* outlineVertices = contourSet.contourVertices(outline);
            const int32_t* holeVertices = contourSet.contourVertices(contourSet.contours[size_t(holeIndex)]);

            // Find potential diagonals.
            // The 'best' vertex must be in the cone described by 3 consecutive vertices of the outline.
            // ..o j-1
            //   |
            //   |   * best
            //   |
            // j o-----o j+1
            //         :
            int32_t ndiags = 0;
            vec2::set(corner, holeVertices[bestVertex * 4 + 0], holeVertices[bestVertex * 4 + 2]);

            for (int32_t j = 0; j < outline.nVertices; j++) {
                if (inCone(j, outline.nVertices, outlineVertices, corner)) {
                    const double dx = outlineVertices[j * 4 + 0] - corner[0];
                    const double dz = outlineVertices[j * 4 + 2] - corner[1];
                    if (size_t(ndiags) >= diags.size()) diags.emplace_back();
                    diags[size_t(ndiags)].vert = j;
                    diags[size_t(ndiags)].dist = dx * dx + dz * dz;
                    ndiags++;
                }
            }

            // Sort potential diagonals by distance, we want to make the connection as short as possible.
            if (ndiags > 1) {
                // In-place sort of the first ndiags elements
                for (int32_t a = 0; a < ndiags - 1; a++) {
                    for (int32_t b = a + 1; b < ndiags; b++) {
                        if (diags[size_t(a)].dist > diags[size_t(b)].dist) {
                            std::swap(diags[size_t(a)], diags[size_t(b)]);
                        }
                    }
                }
            }

            // Find a diagonal that is not intersecting the outline not the remaining holes.
            index = -1;
            for (int32_t j = 0; j < ndiags; j++) {
                const int32_t ptIdx = diags[size_t(j)].vert * 4;
                vec2::set(pt, outlineVertices[ptIdx], outlineVertices[ptIdx + 2]);

                bool intersects = intersectSegContour(pt, corner, diags[size_t(j)].vert, outline.nVertices, outlineVertices);
                for (size_t k = i; k < region.holes.size() && !intersects; k++) {
                    const Contour& other = contourSet.contours[size_t(region.holes[k].contour)];
                    intersects =
                        intersects || intersectSegContour(pt, corner, -1, other.nVertices, contourSet.contourVertices(other));
                }

                if (!intersects) {
                    index = diags[size_t(j)].vert;
                    break;
                }
            }

            // If found non-intersecting diagonal, stop looking.
            if (index != -1) {
                break;
            }

            // All the potential diagonals for the current vertex were intersecting, try next vertex.
            bestVertex = (bestVertex + 1) % holeNVertices;
        }

        if (index == -1) {
            ctx.warn("mergeHoles: Failed to find merge points for outline and hole.");
            continue;
        }

        if (!mergeContours(contourSet, outlineIndex, holeIndex, index, bestVertex, mergeVerts)) {
            ctx.warn("mergeHoles: Failed to merge contours.");
        }
    }
}

} // namespace

void buildContours(BuildContext& ctx, const CompactHeightfield& compactHeightfield, double maxSimplificationError,
                   double maxEdgeLength, int32_t buildFlags, ContourSet& out) {
    const CompactHeightfield& chf = compactHeightfield;
    const int32_t width = chf.width;
    const int32_t height = chf.height;
    const int32_t borderSize = chf.borderSize;

    // Initialize contour set
    out.contours.clear();
    out.vertices.clear();
    out.bounds = chf.bounds;
    out.cellSize = chf.cellSize;
    out.cellHeight = chf.cellHeight;
    out.width = chf.width - chf.borderSize * 2;
    out.height = chf.height - chf.borderSize * 2;
    out.borderSize = chf.borderSize;
    out.maxError = maxSimplificationError;

    // If the heightfield was build with borderSize, remove the offset.
    if (borderSize > 0) {
        const double pad = borderSize * chf.cellSize;
        out.bounds[0] += pad;
        out.bounds[2] += pad;
        out.bounds[3] -= pad;
        out.bounds[5] -= pad;
    }

    std::vector<int32_t> flags(size_t(chf.spanCount), 0);

    // Mark boundaries.
    for (int32_t y = 0; y < height; ++y) {
        for (int32_t x = 0; x < width; ++x) {
            const CompactHeightfieldCell& c = chf.cells[size_t(x + y * width)];
            for (int32_t i = c.index; i < c.index + c.count; ++i) {
                int32_t res = 0;
                const CompactHeightfieldSpan& s = chf.spans[size_t(i)];
                if (!s.region || s.region & BORDER_REG) {
                    flags[size_t(i)] = 0;
                    continue;
                }
                for (int32_t dir = 0; dir < 4; ++dir) {
                    int32_t r = 0;
                    if (getCon(s, dir) != NOT_CONNECTED) {
                        const int32_t ai = neighbourIndex(chf, x, y, s, dir);
                        r = chf.spans[size_t(ai)].region;
                    }
                    if (r == s.region) {
                        res |= 1 << dir;
                    }
                }
                flags[size_t(i)] = res ^ 0xf; // Inverse, mark non connected edges.
            }
        }
    }

    std::vector<int32_t> verts;
    std::vector<int32_t> simplified;

    for (int32_t y = 0; y < height; ++y) {
        for (int32_t x = 0; x < width; ++x) {
            const CompactHeightfieldCell& c = chf.cells[size_t(x + y * width)];
            for (int32_t i = c.index; i < c.index + c.count; ++i) {
                if (flags[size_t(i)] == 0 || flags[size_t(i)] == 0xf) {
                    flags[size_t(i)] = 0;
                    continue;
                }
                const int32_t region = chf.spans[size_t(i)].region;
                if (!region || region & BORDER_REG) {
                    continue;
                }
                const int32_t area = chf.areas[size_t(i)];

                verts.clear();
                simplified.clear();

                walkContour(ctx, x, y, i, chf, flags, verts);
                simplifyContour(verts, simplified, maxSimplificationError, maxEdgeLength, buildFlags);
                removeDegenerateSegments(simplified);

                // Create contour.
                if (simplified.size() / 4 >= 3) {
                    Contour contour;
                    contour.vertBase = int32_t(out.vertices.size() / 4);
                    contour.nVertices = int32_t(simplified.size() / 4);
                    contour.reg = region;
                    contour.area = area;

                    out.vertices.insert(out.vertices.end(), simplified.begin(), simplified.end());

                    if (borderSize > 0) {
                        // If the heightfield was build with bordersize, remove the offset.
                        int32_t* contourVertices = out.vertices.data() + size_t(contour.vertBase) * 4;
                        for (int32_t j = 0; j < contour.nVertices; ++j) {
                            contourVertices[j * 4 + 0] -= borderSize;
                            contourVertices[j * 4 + 2] -= borderSize;
                        }
                    }

                    out.contours.push_back(contour);
                }
            }
        }
    }

    // Merge holes if needed.
    if (!out.contours.empty()) {
        // Calculate winding of all polygons.
        const size_t ncontours = out.contours.size();
        std::vector<int32_t> winding(ncontours);
        int32_t nholes = 0;
        for (size_t i = 0; i < ncontours; ++i) {
            const Contour& contour = out.contours[i];
            // If the contour is wound backwards, it is a hole.
            winding[i] = calcAreaOfPolygon2D(out.contourVertices(contour), contour.nVertices) < 0 ? -1 : 1;
            if (winding[i] < 0) {
                nholes++;
            }
        }

        if (nholes > 0) {
            // Collect outline contour and holes contours per region.
            // We assume that there is one outline and multiple holes.
            const int32_t nregions = chf.maxRegions + 1;
            std::vector<ContourRegion> regions(static_cast<size_t>(nregions));

            for (size_t i = 0; i < ncontours; ++i) {
                const Contour& contour = out.contours[i];
                ContourRegion& region = regions[size_t(contour.reg)];

                // Positively wound contours are outlines, negative holes.
                if (winding[i] > 0) {
                    if (region.outline != -1) {
                        ctx.error("buildContours: Multiple outlines for region " + std::to_string(contour.reg) + ".");
                    }
                    region.outline = int32_t(i);
                } else {
                    ContourHole hole;
                    hole.contour = int32_t(i);
                    region.holes.push_back(hole);
                }
            }

            // Finally merge each regions holes into the outline.
            std::vector<int32_t> mergeVerts;
            for (int32_t i = 0; i < nregions; i++) {
                ContourRegion& region = regions[size_t(i)];
                if (region.holes.empty()) continue;

                if (region.outline != -1) {
                    mergeRegionHoles(ctx, out, region, mergeVerts);
                } else {
                    // The region does not have an outline.
                    // This can happen if the contour becaomes selfoverlapping because of
                    // too aggressive simplification settings.
                    ctx.error("buildContours: Bad outline for region " + std::to_string(i) +
                              ", contour simplification is likely too aggressive.");
                }
            }
        }
    }
}

} // namespace navcat
