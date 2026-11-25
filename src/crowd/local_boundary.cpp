#include "navcat/crowd.h"

namespace navcat::local_boundary {

namespace {

/**
 * Calculates squared distance from point to line segment in 2D (XZ plane).
 * Operates on the flat [x1,y1,z1,x2,y2,z2,...] wall-segment layout used by
 * getPolyWallSegments to avoid materializing Vec3 tuples per segment.
 */
double distancePtSegVertsSqr2d(double positionX, double positionZ, const double* segmentVerts, size_t offset) {
    const double ax = segmentVerts[offset];
    const double az = segmentVerts[offset + 2];
    const double pqx = segmentVerts[offset + 3] - ax;
    const double pqz = segmentVerts[offset + 5] - az;
    const double dx = positionX - ax;
    const double dz = positionZ - az;

    const double d = pqx * pqx + pqz * pqz;
    double t = pqx * dx + pqz * dz;
    if (d > 0) t /= d;
    if (t < 0)
        t = 0;
    else if (t > 1)
        t = 1;

    const double distX = dx - t * pqx;
    const double distZ = dz - t * pqz;

    return distX * distX + distZ * distZ;
}

/**
 * Adds a wall segment to the boundary, sorted by distance: insert at the first
 * index whose distance is >= dist, dropping the last segment when full.
 */
void addSegmentToBoundary(LocalBoundary& boundary, double dist, const double* segmentVerts, size_t offset) {
    const int segmentCount = boundary.segmentCount;

    // find insertion point based on distance
    int insertIdx = 0;
    for (int i = 0; i < segmentCount; i++) {
        if (dist <= boundary.segments[size_t(i)].d) {
            insertIdx = i;
            break;
        }
        insertIdx = i + 1;
    }

    // don't exceed max segments
    if (segmentCount >= MAX_LOCAL_SEGS && insertIdx >= MAX_LOCAL_SEGS) {
        return;
    }

    const int end = segmentCount < MAX_LOCAL_SEGS - 1 ? segmentCount : MAX_LOCAL_SEGS - 1;
    for (int i = end; i > insertIdx; i--) {
        boundary.segments[size_t(i)] = boundary.segments[size_t(i - 1)];
    }

    LocalBoundarySegment& segment = boundary.segments[size_t(insertIdx)];
    segment.d = dist;
    for (size_t k = 0; k < 6; k++) segment.s[k] = segmentVerts[offset + k];

    if (segmentCount < MAX_LOCAL_SEGS) boundary.segmentCount = segmentCount + 1;
}

} // namespace

LocalBoundary create() { return LocalBoundary{}; }

void resetLocalBoundary(LocalBoundary& boundary) {
    vec3::set(boundary.center, MAX_VALUE, MAX_VALUE, MAX_VALUE);
    boundary.segmentCount = 0;
    boundary.polys.clear();
    boundary.navMeshRevision = -1;
    boundary.queryFilterId = -1;
}

void updateLocalBoundary(LocalBoundary& boundary, NodeRef nodeRef, const Vec3& position, double collisionQueryRange,
                         const NavMesh& navMesh, const QueryFilter& filter, Scratch& scratch) {
    if (!isValidNodeRef(navMesh, nodeRef)) {
        resetLocalBoundary(boundary);
        return;
    }

    vec3::copy(boundary.center, position);
    boundary.navMeshRevision = int64_t(navMesh.revision);
    boundary.queryFilterId = int64_t(filter.id);

    // first query non-overlapping polygons
    const FindLocalNeighbourhoodResult& neighbourhoodResult =
        findLocalNeighbourhood(navMesh, nodeRef, position, collisionQueryRange, filter, scratch.neighbourhood);

    if (!neighbourhoodResult.success) {
        boundary.segmentCount = 0;
        boundary.polys.clear();
        return;
    }

    // store found polygons (limit to max)
    boundary.polys.clear();
    const size_t polygonCount = neighbourhoodResult.nodeRefs.size() < size_t(MAX_LOCAL_POLYS)
                                    ? neighbourhoodResult.nodeRefs.size()
                                    : size_t(MAX_LOCAL_POLYS);
    for (size_t i = 0; i < polygonCount; i++) {
        boundary.polys.push_back(neighbourhoodResult.nodeRefs[i]);
    }

    // clear existing segments
    boundary.segmentCount = 0;

    // store all polygon wall segments
    const double collisionQueryRangeSqr = collisionQueryRange * collisionQueryRange;
    const double positionX = position[0];
    const double positionZ = position[2];

    for (const NodeRef polyRef : boundary.polys) {
        const PolyWallSegmentsResult& wallSegmentsResult =
            getPolyWallSegments(navMesh, polyRef, filter, false, scratch.wallSegments);

        if (!wallSegmentsResult.success) continue;

        const double* segmentVerts = wallSegmentsResult.segmentVerts.data();
        const size_t segmentCount = wallSegmentsResult.segmentVerts.size() / 6;
        for (size_t k = 0; k < segmentCount; ++k) {
            const size_t segStart = k * 6;
            // skip distant segments
            const double distSqr = distancePtSegVertsSqr2d(positionX, positionZ, segmentVerts, segStart);

            if (distSqr > collisionQueryRangeSqr) {
                continue;
            }

            addSegmentToBoundary(boundary, distSqr, segmentVerts, segStart);
        }
    }
}

bool isLocalBoundaryValid(const LocalBoundary& boundary, const NavMesh& navMesh, const QueryFilter& filter) {
    if (boundary.polys.empty()) {
        return false;
    }

    // check that all polygons still pass query filter
    for (const NodeRef polyRef : boundary.polys) {
        if (!isValidNodeRef(navMesh, polyRef)) {
            return false;
        }

        // check filter if available
        if (!filter.passFilter(polyRef, navMesh)) {
            return false;
        }
    }

    return true;
}

} // namespace navcat::local_boundary
