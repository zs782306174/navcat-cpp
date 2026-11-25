#pragma once

#include "navcat/math.h"

namespace navcat::geometry {

/** Tests if a point is inside a polygon in 2D (XZ plane). Points on an edge count as inside. */
bool pointInPoly(const Vec3& point, const double* vertices, int nVertices);

/** Height difference to the triangle if the point is inside it (XZ), otherwise MAX_VALUE. */
double distPtTri(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c);

/** Squared 3D distance from `pt` to segment pq. */
double distancePtSeg(const Vec3& pt, const Vec3& p, const Vec3& q);

struct DistPtSeg2dResult {
    /** squared distance in the XZ plane */
    double dist = 0;
    double t = 0;
};

/** Squared XZ distance from `pt` to segment pq; `out.dist` holds the squared distance. */
DistPtSeg2dResult& distancePtSeg2d(DistPtSeg2dResult& out, const Vec3& pt, const Vec3& p, const Vec3& q);

struct DistancePtSegSqr2dResult {
    double distSqr = 0;
    double t = 0;
};

DistancePtSegSqr2dResult& distancePtSegSqr2d(DistancePtSegSqr2dResult& out, const Vec3& pt, const Vec3& p, const Vec3& q);

/** Minimum distPtTri over a detail triangle list (4 ints per triangle), or -1 if no triangle contains p. */
double distToTriMesh(const Vec3& p, const double* verts, const int32_t* tris, int ntris);

/** Signed XZ squared distance to the polygon boundary: negative inside. */
double distToPoly(int nvert, const double* verts, const Vec3& p);

/** Height of the triangle at p (XZ), or NaN if p is outside it. */
double closestHeightPointTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c);

/** Proper 2D segment intersection test (shared endpoints do not overlap). */
bool overlapSegSeg2d(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d);

/** 2D signed area in the XZ plane (positive if c is to the left of ab). */
inline double triArea2D(const Vec3& a, const Vec3& b, const Vec3& c) {
    const double abx = b[0] - a[0];
    const double abz = b[2] - a[2];
    const double acx = c[0] - a[0];
    const double acz = c[2] - a[2];
    return acx * abz - abx * acz;
}

struct IntersectSegSeg2DResult {
    bool hit = false;
    double s = 0;
    double t = 0;
};

IntersectSegSeg2DResult& intersectSegSeg2D(IntersectSegSeg2DResult& out, const Vec3& a, const Vec3& b, const Vec3& c,
                                           const Vec3& d);

/** Minimum extent of a convex polygon. */
double polyMinExtent(const double* verts, int nverts);

struct IntersectSegmentPoly2DResult {
    bool intersects = false;
    double tmin = 0;
    double tmax = 0;
    int segMin = -1;
    int segMax = -1;
};

IntersectSegmentPoly2DResult& intersectSegmentPoly2D(IntersectSegmentPoly2DResult& result, const Vec3& startPosition,
                                                     const Vec3& endPosition, int nv, const double* verts);

/** Separating axis overlap test of two convex polygons given as flat [x, z, x, z, ...]. */
bool overlapPolyPoly2DFlatXZ(const double* vertsA, int nvertsA, const double* vertsB, int nvertsB);

} // namespace navcat::geometry
