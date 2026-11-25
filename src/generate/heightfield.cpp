#include <algorithm>
#include <cstdlib>
#include <utility>

#include "navcat/generate.h"

namespace navcat {

namespace {

constexpr int32_t SPAN_MAX_HEIGHT = 0x1fff; // 8191
constexpr int32_t MAX_HEIGHTFIELD_HEIGHT = 0xffff;

/** clipping buffers: a triangle clipped to a cell has at most 7 vertices, keep some headroom */
constexpr int CLIP_BUFFER_VERTS = 12;

int32_t allocSpan(Heightfield& heightfield) {
    if (heightfield.freeSpan != -1) {
        const int32_t index = heightfield.freeSpan;
        heightfield.freeSpan = heightfield.spanPool[size_t(index)].next;
        return index;
    }
    heightfield.spanPool.emplace_back();
    return int32_t(heightfield.spanPool.size() - 1);
}

void releaseSpan(Heightfield& heightfield, int32_t index) {
    heightfield.spanPool[size_t(index)].next = heightfield.freeSpan;
    heightfield.freeSpan = index;
}

struct DividePolyResult {
    int nv1 = 0;
    int nv2 = 0;
};

/**
 * Divides a convex polygon of max 12 vertices into two convex polygons
 * across a separating axis.
 */
void dividePoly(DividePolyResult& out, const double* inVerts, int inVertsCount, double* outVerts1, double* outVerts2,
                double axisOffset, int axis) {
    // How far positive or negative away from the separating axis is each vertex
    double inVertAxisDelta[CLIP_BUFFER_VERTS];
    for (int inVert = 0; inVert < inVertsCount; ++inVert) {
        inVertAxisDelta[inVert] = axisOffset - inVerts[inVert * 3 + axis];
    }

    int poly1Vert = 0;
    int poly2Vert = 0;

    for (int inVertA = 0, inVertB = inVertsCount - 1; inVertA < inVertsCount; inVertB = inVertA, ++inVertA) {
        // If the two vertices are on the same side of the separating axis
        const bool sameSide = (inVertAxisDelta[inVertA] >= 0) == (inVertAxisDelta[inVertB] >= 0);

        if (!sameSide) {
            const double s = inVertAxisDelta[inVertB] / (inVertAxisDelta[inVertB] - inVertAxisDelta[inVertA]);
            outVerts1[poly1Vert * 3 + 0] = inVerts[inVertB * 3 + 0] + (inVerts[inVertA * 3 + 0] - inVerts[inVertB * 3 + 0]) * s;
            outVerts1[poly1Vert * 3 + 1] = inVerts[inVertB * 3 + 1] + (inVerts[inVertA * 3 + 1] - inVerts[inVertB * 3 + 1]) * s;
            outVerts1[poly1Vert * 3 + 2] = inVerts[inVertB * 3 + 2] + (inVerts[inVertA * 3 + 2] - inVerts[inVertB * 3 + 2]) * s;

            // Copy to second polygon
            outVerts2[poly2Vert * 3 + 0] = outVerts1[poly1Vert * 3 + 0];
            outVerts2[poly2Vert * 3 + 1] = outVerts1[poly1Vert * 3 + 1];
            outVerts2[poly2Vert * 3 + 2] = outVerts1[poly1Vert * 3 + 2];

            poly1Vert++;
            poly2Vert++;

            // Add the inVertA point to the right polygon. Do NOT add points that are on the dividing line
            // since these were already added above
            if (inVertAxisDelta[inVertA] > 0) {
                outVerts1[poly1Vert * 3 + 0] = inVerts[inVertA * 3 + 0];
                outVerts1[poly1Vert * 3 + 1] = inVerts[inVertA * 3 + 1];
                outVerts1[poly1Vert * 3 + 2] = inVerts[inVertA * 3 + 2];
                poly1Vert++;
            } else if (inVertAxisDelta[inVertA] < 0) {
                outVerts2[poly2Vert * 3 + 0] = inVerts[inVertA * 3 + 0];
                outVerts2[poly2Vert * 3 + 1] = inVerts[inVertA * 3 + 1];
                outVerts2[poly2Vert * 3 + 2] = inVerts[inVertA * 3 + 2];
                poly2Vert++;
            }
        } else {
            // Add the inVertA point to the right polygon. Addition is done even for points on the dividing line
            if (inVertAxisDelta[inVertA] >= 0) {
                outVerts1[poly1Vert * 3 + 0] = inVerts[inVertA * 3 + 0];
                outVerts1[poly1Vert * 3 + 1] = inVerts[inVertA * 3 + 1];
                outVerts1[poly1Vert * 3 + 2] = inVerts[inVertA * 3 + 2];
                poly1Vert++;
                if (inVertAxisDelta[inVertA] != 0) {
                    continue;
                }
            }
            outVerts2[poly2Vert * 3 + 0] = inVerts[inVertA * 3 + 0];
            outVerts2[poly2Vert * 3 + 1] = inVerts[inVertA * 3 + 1];
            outVerts2[poly2Vert * 3 + 2] = inVerts[inVertA * 3 + 2];
            poly2Vert++;
        }
    }

    out.nv1 = poly1Vert;
    out.nv2 = poly2Vert;
}

/**
 * Rasterize a single triangle to the heightfield
 */
bool rasterizeTriangle(const Vec3& v0, const Vec3& v1, const Vec3& v2, int32_t areaID, Heightfield& heightfield,
                       double flagMergeThreshold) {
    // Calculate the bounding box of the triangle
    Vec3 triMin = v0;
    vec3::min(triMin, triMin, v1);
    vec3::min(triMin, triMin, v2);

    Vec3 triMax = v0;
    vec3::max(triMax, triMax, v1);
    vec3::max(triMax, triMax, v2);

    const Box3 triangleBounds{triMin[0], triMin[1], triMin[2], triMax[0], triMax[1], triMax[2]};

    const Box3& bounds = heightfield.bounds;

    // If the triangle does not touch the bounding box of the heightfield, skip the triangle
    if (!box3::intersectsBox3(triangleBounds, bounds)) {
        return true;
    }

    const double w = heightfield.width;
    const double h = heightfield.height;
    const double by = bounds[4] - bounds[1];
    const double cellSize = heightfield.cellSize;
    const double cellHeight = heightfield.cellHeight;
    const double inverseCellSize = 1.0 / cellSize;
    const double inverseCellHeight = 1.0 / cellHeight;

    // Calculate the footprint of the triangle on the grid's z-axis
    double z0 = std::floor((triMin[2] - bounds[2]) * inverseCellSize);
    double z1 = std::floor((triMax[2] - bounds[2]) * inverseCellSize);

    // Use -1 rather than 0 to cut the polygon properly at the start of the tile
    z0 = clamp(z0, -1, h - 1);
    z1 = clamp(z1, 0, h - 1);

    // Clip the triangle into all grid cells it touches
    double bufInVerts[CLIP_BUFFER_VERTS * 3];
    double bufInRow[CLIP_BUFFER_VERTS * 3];
    double bufP1[CLIP_BUFFER_VERTS * 3];
    double bufP2[CLIP_BUFFER_VERTS * 3];
    double* inVerts = bufInVerts;
    double* inRow = bufInRow;
    double* p1 = bufP1;
    double* p2 = bufP2;

    // Copy triangle vertices
    inVerts[0] = v0[0];
    inVerts[1] = v0[1];
    inVerts[2] = v0[2];
    inVerts[3] = v1[0];
    inVerts[4] = v1[1];
    inVerts[5] = v1[2];
    inVerts[6] = v2[0];
    inVerts[7] = v2[1];
    inVerts[8] = v2[2];

    int nvIn = 3;
    DividePolyResult dividePolyResult;

    // loop counters stay doubles (whole after the clamps, never NaN for finite input)
    for (double z = z0; z <= z1; ++z) {
        // Clip polygon to row. Store the remaining polygon as well
        const double cellZ = bounds[2] + z * cellSize;
        dividePoly(dividePolyResult, inVerts, nvIn, inRow, p1, cellZ + cellSize, AXIS_Z);
        const int nvRow = dividePolyResult.nv1;
        const int nvIn2 = dividePolyResult.nv2;

        // Swap arrays
        std::swap(inVerts, p1);
        nvIn = nvIn2;

        if (nvRow < 3) {
            continue;
        }
        if (z < 0) {
            continue;
        }

        // Find X-axis bounds of the row
        double minX = inRow[0];
        double maxX = inRow[0];
        for (int vert = 1; vert < nvRow; ++vert) {
            if (minX > inRow[vert * 3]) {
                minX = inRow[vert * 3];
            }
            if (maxX < inRow[vert * 3]) {
                maxX = inRow[vert * 3];
            }
        }

        double x0 = std::floor((minX - bounds[0]) * inverseCellSize);
        double x1 = std::floor((maxX - bounds[0]) * inverseCellSize);
        if (x1 < 0 || x0 >= w) {
            continue;
        }
        x0 = clamp(x0, -1, w - 1);
        x1 = clamp(x1, 0, w - 1);

        int nv2 = nvRow;

        for (double x = x0; x <= x1; ++x) {
            // Clip polygon to column. Store the remaining polygon as well
            const double cx = bounds[0] + x * cellSize;
            dividePoly(dividePolyResult, inRow, nv2, p1, p2, cx + cellSize, AXIS_X);
            const int nv = dividePolyResult.nv1;
            const int nv2New = dividePolyResult.nv2;

            // Swap arrays
            std::swap(inRow, p2);
            nv2 = nv2New;

            if (nv < 3) {
                continue;
            }
            if (x < 0) {
                continue;
            }

            // Calculate min and max of the span
            double spanMin = p1[1];
            double spanMax = p1[1];
            for (int vert = 1; vert < nv; ++vert) {
                spanMin = js::min(spanMin, p1[vert * 3 + 1]);
                spanMax = js::max(spanMax, p1[vert * 3 + 1]);
            }
            spanMin -= bounds[1];
            spanMax -= bounds[1];

            // Skip the span if it's completely outside the heightfield bounding box
            if (spanMax < 0.0) {
                continue;
            }
            if (spanMin > by) {
                continue;
            }

            // Clamp the span to the heightfield bounding box
            if (spanMin < 0.0) {
                spanMin = 0;
            }
            if (spanMax > by) {
                spanMax = by;
            }

            // Snap the span to the heightfield height grid
            const double spanMinCellIndex = clamp(std::floor(spanMin * inverseCellHeight), 0, SPAN_MAX_HEIGHT);
            const double spanMaxCellIndex = clamp(std::ceil(spanMax * inverseCellHeight), spanMinCellIndex + 1, SPAN_MAX_HEIGHT);

            // only reachable with non-finite input, where the span heights would be NaN
            if (spanMinCellIndex != spanMinCellIndex || spanMaxCellIndex != spanMaxCellIndex) {
                continue;
            }

            if (!addHeightfieldSpan(heightfield, int32_t(x), int32_t(z), int32_t(spanMinCellIndex), int32_t(spanMaxCellIndex),
                                    areaID, flagMergeThreshold)) {
                return false;
            }
        }
    }

    return true;
}

} // namespace

Vec2& calculateGridSize(Vec2& outGridSize, const Box3& bounds, double cellSize) {
    outGridSize[0] = std::floor((bounds[3] - bounds[0]) / cellSize + 0.5);
    outGridSize[1] = std::floor((bounds[5] - bounds[2]) / cellSize + 0.5);
    return outGridSize;
}

void createHeightfield(Heightfield& out, int32_t width, int32_t height, const Box3& bounds, double cellSize, double cellHeight) {
    const int32_t numSpans = width > 0 && height > 0 ? width * height : 0;

    out.width = width;
    out.height = height;
    out.bounds = bounds;
    out.cellHeight = cellHeight;
    out.cellSize = cellSize;
    out.spans.assign(size_t(numSpans), -1);
    out.spanPool.clear();
    out.freeSpan = -1;
}

bool addHeightfieldSpan(Heightfield& heightfield, int32_t x, int32_t z, int32_t min, int32_t max, int32_t areaID,
                        double flagMergeThreshold) {
    // the new span, inserted once merging is done
    int32_t newMin = min;
    int32_t newMax = max;
    int32_t newArea = areaID;

    const size_t columnIndex = size_t(x) + size_t(z) * size_t(heightfield.width);
    int32_t previousSpan = -1;
    int32_t currentSpan = heightfield.spans[columnIndex];

    // Insert the new span, possibly merging it with existing spans
    while (currentSpan != -1) {
        const HeightfieldSpan& current = heightfield.spanPool[size_t(currentSpan)];

        if (current.min > newMax) {
            // Current span is completely after the new span, break
            break;
        }

        if (current.max < newMin) {
            // Current span is completely before the new span. Keep going
            previousSpan = currentSpan;
            currentSpan = current.next;
        } else {
            // The new span overlaps with an existing span. Merge them
            if (current.min < newMin) {
                newMin = current.min;
            }
            if (current.max > newMax) {
                newMax = current.max;
            }

            // Merge flags
            if (std::fabs(double(newMax - current.max)) <= flagMergeThreshold) {
                // Higher area ID numbers indicate higher resolution priority
                newArea = std::max(newArea, current.area);
            }

            // Remove the current span since it's now merged with newSpan
            const int32_t next = current.next;
            if (previousSpan != -1) {
                heightfield.spanPool[size_t(previousSpan)].next = next;
            } else {
                heightfield.spans[columnIndex] = next;
            }
            releaseSpan(heightfield, currentSpan);
            currentSpan = next;
        }
    }

    const int32_t newSpan = allocSpan(heightfield);
    HeightfieldSpan& span = heightfield.spanPool[size_t(newSpan)];
    span.min = newMin;
    span.max = newMax;
    span.area = newArea;

    // Insert new span after prev
    if (previousSpan != -1) {
        HeightfieldSpan& prev = heightfield.spanPool[size_t(previousSpan)];
        span.next = prev.next;
        prev.next = newSpan;
    } else {
        // This span should go before the others in the list
        span.next = heightfield.spans[columnIndex];
        heightfield.spans[columnIndex] = newSpan;
    }

    return true;
}

bool rasterizeTriangles(BuildContext& ctx, Heightfield& heightfield, const double* vertices, const uint32_t* indices,
                        int indexCount, const uint8_t* triAreaIds, double flagMergeThreshold) {
    // a zero width or height heightfield has no span array to index into; nothing can be rasterized into it, so skip it.
    if (heightfield.width <= 0 || heightfield.height <= 0) return true;

    const int numTris = indexCount / 3;

    Vec3 v0, v1, v2;
    for (int triIndex = 0; triIndex < numTris; ++triIndex) {
        const size_t i0 = size_t(indices[triIndex * 3 + 0]) * 3;
        const size_t i1 = size_t(indices[triIndex * 3 + 1]) * 3;
        const size_t i2 = size_t(indices[triIndex * 3 + 2]) * 3;

        vec3::set(v0, vertices[i0], vertices[i0 + 1], vertices[i0 + 2]);
        vec3::set(v1, vertices[i1], vertices[i1 + 1], vertices[i1 + 2]);
        vec3::set(v2, vertices[i2], vertices[i2 + 1], vertices[i2 + 2]);

        const int32_t areaId = triAreaIds[triIndex];

        if (!rasterizeTriangle(v0, v1, v2, areaId, heightfield, flagMergeThreshold)) {
            ctx.error("Failed to rasterize triangle");
            return false;
        }
    }

    return true;
}

void filterLowHangingWalkableObstacles(Heightfield& heightfield, double walkableClimb) {
    const int32_t xSize = heightfield.width;
    const int32_t zSize = heightfield.height;

    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            int32_t previousSpan = -1;
            bool previousWasWalkable = false;
            int32_t previousAreaID = NULL_AREA;

            // For each span in the column...
            const size_t columnIndex = size_t(x) + size_t(z) * size_t(xSize);
            int32_t spanIndex = heightfield.spans[columnIndex];

            while (spanIndex != -1) {
                HeightfieldSpan& span = heightfield.spanPool[size_t(spanIndex)];
                const bool walkable = span.area != NULL_AREA;

                // If current span is not walkable, but there is walkable span just below it and the height difference
                // is small enough for the agent to walk over, mark the current span as walkable too.
                if (!walkable && previousWasWalkable && previousSpan != -1 &&
                    double(span.max - heightfield.spanPool[size_t(previousSpan)].max) <= walkableClimb) {
                    span.area = previousAreaID;
                }

                // Copy the original walkable value regardless of whether we changed it.
                // This prevents multiple consecutive non-walkable spans from being erroneously marked as walkable.
                previousWasWalkable = walkable;
                previousAreaID = span.area;
                previousSpan = spanIndex;
                spanIndex = span.next;
            }
        }
    }
}

void filterLedgeSpans(Heightfield& heightfield, double walkableHeight, double walkableClimb) {
    const int32_t xSize = heightfield.width;
    const int32_t zSize = heightfield.height;
    const std::vector<HeightfieldSpan>& pool = heightfield.spanPool;

    // Mark spans that are adjacent to a ledge as unwalkable
    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            const size_t columnIndex = size_t(x) + size_t(z) * size_t(xSize);
            int32_t spanIndex = heightfield.spans[columnIndex];

            while (spanIndex != -1) {
                HeightfieldSpan& span = heightfield.spanPool[size_t(spanIndex)];

                // Skip non-walkable spans
                if (span.area == NULL_AREA) {
                    spanIndex = span.next;
                    continue;
                }

                const int32_t floor = span.max;
                const int32_t ceiling = span.next != -1 ? pool[size_t(span.next)].min : MAX_HEIGHTFIELD_HEIGHT;

                // The difference between this walkable area and the lowest neighbor walkable area.
                // This is the difference between the current span and all neighbor spans that have
                // enough space for an agent to move between, but not accounting at all for surface slope.
                double lowestNeighborFloorDifference = MAX_HEIGHTFIELD_HEIGHT;

                // Min and max height of accessible neighbours.
                int32_t lowestTraversableNeighborFloor = span.max;
                int32_t highestTraversableNeighborFloor = span.max;

                for (int32_t direction = 0; direction < 4; ++direction) {
                    const int32_t neighborX = x + getDirOffsetX(direction);
                    const int32_t neighborZ = z + getDirOffsetY(direction);

                    // Skip neighbours which are out of bounds.
                    if (neighborX < 0 || neighborZ < 0 || neighborX >= xSize || neighborZ >= zSize) {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    const size_t neighborColumnIndex = size_t(neighborX) + size_t(neighborZ) * size_t(xSize);
                    int32_t neighborSpan = heightfield.spans[neighborColumnIndex];

                    // The most we can step down to the neighbor is the walkableClimb distance.
                    // Start with the area under the neighbor span
                    int32_t neighborCeiling = neighborSpan != -1 ? pool[size_t(neighborSpan)].min : MAX_HEIGHTFIELD_HEIGHT;

                    // Skip neighbour if the gap between the spans is too small.
                    if (double(std::min(ceiling, neighborCeiling) - floor) >= walkableHeight) {
                        lowestNeighborFloorDifference = -walkableClimb - 1;
                        break;
                    }

                    // For each span in the neighboring column...
                    while (neighborSpan != -1) {
                        const HeightfieldSpan& neighbor = pool[size_t(neighborSpan)];
                        const int32_t neighborFloor = neighbor.max;
                        neighborCeiling = neighbor.next != -1 ? pool[size_t(neighbor.next)].min : MAX_HEIGHTFIELD_HEIGHT;

                        // Only consider neighboring areas that have enough overlap to be potentially traversable.
                        if (double(std::min(ceiling, neighborCeiling) - std::max(floor, neighborFloor)) < walkableHeight) {
                            // No space to traverse between them.
                            neighborSpan = neighbor.next;
                            continue;
                        }

                        const int32_t neighborFloorDifference = neighborFloor - floor;
                        lowestNeighborFloorDifference = js::min(lowestNeighborFloorDifference, double(neighborFloorDifference));

                        // Find min/max accessible neighbor height.
                        // Only consider neighbors that are at most walkableClimb away.
                        if (double(std::abs(neighborFloorDifference)) <= walkableClimb) {
                            // There is space to move to the neighbor cell and the slope isn't too much.
                            lowestTraversableNeighborFloor = std::min(lowestTraversableNeighborFloor, neighborFloor);
                            highestTraversableNeighborFloor = std::max(highestTraversableNeighborFloor, neighborFloor);
                        } else if (double(neighborFloorDifference) < -walkableClimb) {
                            // We already know this will be considered a ledge span so we can early-out
                            break;
                        }

                        neighborSpan = neighbor.next;
                    }
                }

                // The current span is close to a ledge if the magnitude of the drop to any neighbour span is greater than the
                // walkableClimb distance. That is, there is a gap that is large enough to let an agent move between them, but the
                // drop (surface slope) is too large to allow it.
                if (lowestNeighborFloorDifference < -walkableClimb) {
                    span.area = NULL_AREA;
                }
                // If the difference between all neighbor floors is too large, this is a steep slope, so mark the span as an
                // unwalkable ledge.
                else if (double(highestTraversableNeighborFloor - lowestTraversableNeighborFloor) > walkableClimb) {
                    span.area = NULL_AREA;
                }

                spanIndex = span.next;
            }
        }
    }
}

void filterWalkableLowHeightSpans(Heightfield& heightfield, double walkableHeight) {
    const int32_t xSize = heightfield.width;
    const int32_t zSize = heightfield.height;

    // Remove walkable flag from spans which do not have enough
    // space above them for the agent to stand there.
    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            const size_t columnIndex = size_t(x) + size_t(z) * size_t(xSize);
            int32_t spanIndex = heightfield.spans[columnIndex];

            while (spanIndex != -1) {
                HeightfieldSpan& span = heightfield.spanPool[size_t(spanIndex)];
                const int32_t floor = span.max;
                const int32_t ceiling = span.next != -1 ? heightfield.spanPool[size_t(span.next)].min : MAX_HEIGHTFIELD_HEIGHT;

                if (double(ceiling - floor) < walkableHeight) {
                    span.area = NULL_AREA;
                }

                spanIndex = span.next;
            }
        }
    }
}

} // namespace navcat
