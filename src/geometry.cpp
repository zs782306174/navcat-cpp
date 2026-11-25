#include "navcat/geometry.h"

namespace navcat::geometry {

namespace {
constexpr double EPS = 1e-6;
}

bool pointInPoly(const Vec3& point, const double* vertices, int nVertices) {
    bool inside = false;
    const double x = point[0];
    const double z = point[2];

    for (int l = nVertices, i = 0, j = l - 1; i < l; j = i++) {
        const double xj = vertices[j * 3], zj = vertices[j * 3 + 2], xi = vertices[i * 3], zi = vertices[i * 3 + 2];
        const double where = (zi - zj) * (x - xi) - (xi - xj) * (z - zi);
        if (zj < zi) {
            if (z >= zj && z < zi) {
                if (where == 0) return true; // point on the line
                if (where > 0) {
                    if (z == zj) {
                        // ray intersects vertex
                        if (z > vertices[(j == 0 ? l - 1 : j - 1) * 3 + 2]) inside = !inside;
                    } else {
                        inside = !inside;
                    }
                }
            }
        } else if (zi < zj) {
            if (z > zi && z <= zj) {
                if (where == 0) return true; // point on the line
                if (where < 0) {
                    if (z == zj) {
                        // ray intersects vertex
                        if (z < vertices[(j == 0 ? l - 1 : j - 1) * 3 + 2]) inside = !inside;
                    } else {
                        inside = !inside;
                    }
                }
            }
        } else if (z == zi && ((x >= xj && x <= xi) || (x >= xi && x <= xj))) {
            // point on horizontal edge
            return true;
        }
    }

    return inside;
}

double distPtTri(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 v0, v1, v2;
    vec3::subtract(v0, c, a);
    vec3::subtract(v1, b, a);
    vec3::subtract(v2, p, a);

    const Vec2 v0xz{v0[0], v0[2]};
    const Vec2 v1xz{v1[0], v1[2]};
    const Vec2 v2xz{v2[0], v2[2]};

    const double dot00 = vec2::dot(v0xz, v0xz);
    const double dot01 = vec2::dot(v0xz, v1xz);
    const double dot02 = vec2::dot(v0xz, v2xz);
    const double dot11 = vec2::dot(v1xz, v1xz);
    const double dot12 = vec2::dot(v1xz, v2xz);

    // compute barycentric coordinates
    const double invDenom = 1.0 / (dot00 * dot11 - dot01 * dot01);
    const double u = (dot11 * dot02 - dot01 * dot12) * invDenom;
    const double v = (dot00 * dot12 - dot01 * dot02) * invDenom;

    // if point lies inside the triangle, return interpolated y-coord
    constexpr double EPS_TRI = 1e-4;
    if (u >= -EPS_TRI && v >= -EPS_TRI && u + v <= 1 + EPS_TRI) {
        const double y = a[1] + v0[1] * u + v1[1] * v;
        return std::fabs(y - p[1]);
    }
    return MAX_VALUE;
}

double distancePtSeg(const Vec3& pt, const Vec3& p, const Vec3& q) {
    Vec3 pq, d;
    vec3::subtract(pq, q, p);
    vec3::subtract(d, pt, p);

    const double dd = vec3::dot(pq, pq);
    double t = vec3::dot(pq, d);
    if (dd > 0) t /= dd;
    if (t < 0)
        t = 0;
    else if (t > 1)
        t = 1;

    // closest point on segment: p + t * pq, then the vector to pt
    vec3::scale(pq, pq, t);
    vec3::add(pq, p, pq);
    vec3::subtract(pq, pq, pt);

    return vec3::dot(pq, pq);
}

DistPtSeg2dResult& distancePtSeg2d(DistPtSeg2dResult& out, const Vec3& pt, const Vec3& p, const Vec3& q) {
    const double pqx = q[0] - p[0];
    const double pqz = q[2] - p[2];
    const double dx = pt[0] - p[0];
    const double dz = pt[2] - p[2];

    const double d = pqx * pqx + pqz * pqz;
    double t = pqx * dx + pqz * dz;
    if (d > 0) t /= d;
    if (t < 0)
        t = 0;
    else if (t > 1)
        t = 1;

    const double closeDx = p[0] + t * pqx - pt[0];
    const double closeDz = p[2] + t * pqz - pt[2];

    out.dist = closeDx * closeDx + closeDz * closeDz;
    out.t = t;
    return out;
}

DistancePtSegSqr2dResult& distancePtSegSqr2d(DistancePtSegSqr2dResult& out, const Vec3& pt, const Vec3& p, const Vec3& q) {
    const double pqx = q[0] - p[0];
    const double pqz = q[2] - p[2];
    const double dx = pt[0] - p[0];
    const double dz = pt[2] - p[2];

    const double d = pqx * pqx + pqz * pqz;
    double t = pqx * dx + pqz * dz;
    if (d > 0) t /= d;
    if (t < 0)
        t = 0;
    else if (t > 1)
        t = 1;

    const double closestX = p[0] + t * pqx;
    const double closestZ = p[2] + t * pqz;

    const double distX = closestX - pt[0];
    const double distZ = closestZ - pt[2];

    out.distSqr = distX * distX + distZ * distZ;
    out.t = t;
    return out;
}

double distToTriMesh(const Vec3& p, const double* verts, const int32_t* tris, int ntris) {
    double dmin = MAX_VALUE;
    Vec3 a, b, c;
    for (int i = 0; i < ntris; ++i) {
        vec3::fromBuffer(a, verts, tris[i * 4 + 0] * 3);
        vec3::fromBuffer(b, verts, tris[i * 4 + 1] * 3);
        vec3::fromBuffer(c, verts, tris[i * 4 + 2] * 3);

        const double d = distPtTri(p, a, b, c);
        if (d < dmin) dmin = d;
    }
    if (dmin == MAX_VALUE) return -1;
    return dmin;
}

double distToPoly(int nvert, const double* verts, const Vec3& p) {
    double dmin = MAX_VALUE;
    int c = 0;
    Vec3 vjv, viv;
    DistPtSeg2dResult segResult;

    for (int i = 0, j = nvert - 1; i < nvert; j = i++) {
        const int vi = i * 3;
        const int vj = j * 3;
        if ((verts[vi + 2] > p[2]) != (verts[vj + 2] > p[2]) &&
            p[0] < ((verts[vj] - verts[vi]) * (p[2] - verts[vi + 2])) / (verts[vj + 2] - verts[vi + 2]) + verts[vi]) {
            c = c == 0 ? 1 : 0;
        }

        vec3::fromBuffer(vjv, verts, vj);
        vec3::fromBuffer(viv, verts, vi);

        distancePtSeg2d(segResult, p, vjv, viv);
        dmin = js::min(dmin, segResult.dist);
    }
    return c ? -dmin : dmin;
}

double closestHeightPointTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const double v0x = c[0] - a[0];
    const double v0y = c[1] - a[1];
    const double v0z = c[2] - a[2];

    const double v1x = b[0] - a[0];
    const double v1y = b[1] - a[1];
    const double v1z = b[2] - a[2];

    const double v2x = p[0] - a[0];
    const double v2z = p[2] - a[2];

    // compute scaled barycentric coordinates
    double denom = v0x * v1z - v0z * v1x;
    if (std::fabs(denom) < EPS) return std::numeric_limits<double>::quiet_NaN();

    double u = v1z * v2x - v1x * v2z;
    double v = v0x * v2z - v0z * v2x;

    if (denom < 0) {
        denom = -denom;
        u = -u;
        v = -v;
    }

    // if point lies inside the triangle, return interpolated y-coord
    if (u >= 0.0 && v >= 0.0 && u + v <= denom) return a[1] + (v0y * u + v1y * v) / denom;

    return std::numeric_limits<double>::quiet_NaN();
}

bool overlapSegSeg2d(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    Vec2 ab, ad, ac;
    vec2::subtract(ab, b, a);
    vec2::subtract(ad, d, a);
    const double a1 = ab[0] * ad[1] - ab[1] * ad[0];

    vec2::subtract(ac, c, a);
    const double a2 = ab[0] * ac[1] - ab[1] * ac[0];

    if (a1 * a2 < 0.0) {
        Vec2 cd, ca;
        vec2::subtract(cd, d, c);
        vec2::subtract(ca, a, c);
        const double a3 = cd[0] * ca[1] - cd[1] * ca[0];
        const double a4 = a3 + a2 - a1;
        if (a3 * a4 < 0.0) return true;
    }
    return false;
}

IntersectSegSeg2DResult& intersectSegSeg2D(IntersectSegSeg2DResult& out, const Vec3& a, const Vec3& b, const Vec3& c,
                                           const Vec3& d) {
    const double bax = b[0] - a[0];
    const double baz = b[2] - a[2];
    const double dcx = d[0] - c[0];
    const double dcz = d[2] - c[2];
    const double acx = a[0] - c[0];
    const double acz = a[2] - c[2];
    const double denom = dcz * bax - dcx * baz;
    if (std::fabs(denom) < 1e-12) {
        out.hit = false;
        out.s = 0;
        out.t = 0;
        return out;
    }
    const double s = (dcx * acz - dcz * acx) / denom;
    const double t = (bax * acz - baz * acx) / denom;
    out.hit = !(s < 0 || s > 1 || t < 0 || t > 1);
    out.s = s;
    out.t = t;
    return out;
}

double polyMinExtent(const double* verts, int nverts) {
    double minDist = MAX_VALUE;
    Vec3 pt, p1, p2;
    DistPtSeg2dResult segResult;

    for (int i = 0; i < nverts; i++) {
        const int ni = (i + 1) % nverts;
        double maxEdgeDist = 0;
        for (int j = 0; j < nverts; j++) {
            if (j == i || j == ni) continue;

            vec3::fromBuffer(pt, verts, j * 3);
            vec3::fromBuffer(p1, verts, i * 3);
            vec3::fromBuffer(p2, verts, ni * 3);

            distancePtSeg2d(segResult, pt, p1, p2);
            maxEdgeDist = js::max(maxEdgeDist, segResult.dist);
        }
        minDist = js::min(minDist, maxEdgeDist);
    }

    return std::sqrt(minDist);
}

namespace {
/** xz-plane perp product (uz*vx - ux*vz) */
inline double vperp2D(const Vec3& u, const Vec3& v) { return u[2] * v[0] - u[0] * v[2]; }
} // namespace

IntersectSegmentPoly2DResult& intersectSegmentPoly2D(IntersectSegmentPoly2DResult& result, const Vec3& startPosition,
                                                     const Vec3& endPosition, int nv, const double* verts) {
    result.intersects = false;
    result.tmin = 0;
    result.tmax = 1;
    result.segMin = -1;
    result.segMax = -1;

    Vec3 dir, vi, vj, edge, diff;
    vec3::subtract(dir, endPosition, startPosition);

    for (int i = 0, j = nv - 1; i < nv; j = i, i++) {
        vec3::fromBuffer(vi, verts, i * 3);
        vec3::fromBuffer(vj, verts, j * 3);

        vec3::subtract(edge, vi, vj);
        vec3::subtract(diff, startPosition, vj);

        const double n = vperp2D(edge, diff);
        const double d = vperp2D(dir, edge);

        if (std::fabs(d) < EPS) {
            // S is nearly parallel to this edge
            if (n < 0) return result;
            continue;
        }

        const double t = n / d;

        if (d < 0) {
            // segment S is entering across this edge
            if (t > result.tmin) {
                result.tmin = t;
                result.segMin = j;
                // S enters after leaving polygon
                if (result.tmin > result.tmax) return result;
            }
        } else {
            // segment S is leaving across this edge
            if (t < result.tmax) {
                result.tmax = t;
                result.segMax = j;
                // S leaves before entering polygon
                if (result.tmax < result.tmin) return result;
            }
        }
    }

    result.intersects = true;
    return result;
}

namespace {
inline bool separatedOnEdgeNormals(const double* edges, int nedges, const double* vertsA, int nvertsA, const double* vertsB,
                                   int nvertsB) {
    constexpr double eps = 1e-4;
    for (int i = 0, j = nedges - 1; i < nedges; j = i++) {
        // edge normal: n = { iz-jz, -(ix-jx) }
        const double nx = edges[i * 2 + 1] - edges[j * 2 + 1];
        const double nz = -(edges[i * 2] - edges[j * 2]);

        double minA = nx * vertsA[0] + nz * vertsA[1];
        double maxA = minA;
        double minB = nx * vertsB[0] + nz * vertsB[1];
        double maxB = minB;

        for (int k = 1; k < nvertsA; k++) {
            const double dot = nx * vertsA[k * 2] + nz * vertsA[k * 2 + 1];
            if (dot < minA)
                minA = dot;
            else if (dot > maxA)
                maxA = dot;
        }
        for (int k = 1; k < nvertsB; k++) {
            const double dot = nx * vertsB[k * 2] + nz * vertsB[k * 2 + 1];
            if (dot < minB)
                minB = dot;
            else if (dot > maxB)
                maxB = dot;
        }

        // found separating axis
        if (minA + eps > maxB || maxA - eps < minB) return true;
    }
    return false;
}
} // namespace

bool overlapPolyPoly2DFlatXZ(const double* vertsA, int nvertsA, const double* vertsB, int nvertsB) {
    if (nvertsA < 3 || nvertsB < 3) return false;
    if (separatedOnEdgeNormals(vertsA, nvertsA, vertsA, nvertsA, vertsB, nvertsB)) return false;
    if (separatedOnEdgeNormals(vertsB, nvertsB, vertsA, nvertsA, vertsB, nvertsB)) return false;
    return true;
}

} // namespace navcat::geometry
