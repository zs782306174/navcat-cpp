#include "navcat/generate.h"

namespace navcat {

namespace {

/** Normal of the triangle (inV1 - inV0) x (inV2 - inV0), normalized */
void calcTriNormal(const Vec3& inV0, const Vec3& inV1, const Vec3& inV2, Vec3& outFaceNormal) {
    Vec3 edge0, edge1;
    vec3::subtract(edge0, inV1, inV0);
    vec3::subtract(edge1, inV2, inV0);
    vec3::cross(outFaceNormal, edge0, edge1);
    vec3::normalize(outFaceNormal, outFaceNormal);
}

inline void loadVertex(Vec3& out, const double* vertices, uint32_t index) {
    const size_t i = size_t(index) * 3;
    out[0] = vertices[i];
    out[1] = vertices[i + 1];
    out[2] = vertices[i + 2];
}

} // namespace

void markWalkableTriangles(const double* inVertices, const uint32_t* inIndices, int indexCount, uint8_t* outTriAreaIds,
                           double walkableSlopeAngle) {
    // convert walkable slope angle to threshold using cosine (Math.cos)
    const double walkableThr = js::cos((walkableSlopeAngle / 180.0) * PI);

    const int numTris = indexCount / 3;

    Vec3 v0, v1, v2, triangleNormal;
    for (int i = 0; i < numTris; ++i) {
        const int triStartIndex = i * 3;

        loadVertex(v0, inVertices, inIndices[triStartIndex]);
        loadVertex(v1, inVertices, inIndices[triStartIndex + 1]);
        loadVertex(v2, inVertices, inIndices[triStartIndex + 2]);

        calcTriNormal(v0, v1, v2, triangleNormal);

        if (triangleNormal[1] > walkableThr) {
            outTriAreaIds[i] = WALKABLE_AREA;
        }
    }
}

Box3& calculateMeshBounds(Box3& outBounds, const double* inVertices, const uint32_t* inIndices, int indexCount) {
    outBounds[0] = INF;
    outBounds[1] = INF;
    outBounds[2] = INF;

    outBounds[3] = -INF;
    outBounds[4] = -INF;
    outBounds[5] = -INF;

    const int numTris = indexCount / 3;

    for (int i = 0; i < numTris; ++i) {
        const int triStartIndex = i * 3;

        for (int j = 0; j < 3; ++j) {
            const size_t index = size_t(inIndices[triStartIndex + j]) * 3;
            const double x = inVertices[index];
            const double y = inVertices[index + 1];
            const double z = inVertices[index + 2];

            outBounds[0] = js::min(outBounds[0], x);
            outBounds[1] = js::min(outBounds[1], y);
            outBounds[2] = js::min(outBounds[2], z);

            outBounds[3] = js::max(outBounds[3], x);
            outBounds[4] = js::max(outBounds[4], y);
            outBounds[5] = js::max(outBounds[5], z);
        }
    }

    return outBounds;
}

} // namespace navcat
