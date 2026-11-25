#include <algorithm>
#include <cstdlib>

#include "navcat/generate.h"

namespace navcat {

namespace {

constexpr int32_t MAX_DISTANCE = 255;

/** Count the number of walkable spans in the heightfield */
int32_t getHeightFieldSpanCount(const Heightfield& heightfield) {
    const size_t numCols = size_t(heightfield.width) * size_t(heightfield.height);
    int32_t spanCount = 0;

    for (size_t columnIndex = 0; columnIndex < numCols; ++columnIndex) {
        int32_t span = heightfield.spans[columnIndex];
        while (span != -1) {
            const HeightfieldSpan& s = heightfield.spanPool[size_t(span)];
            if (s.area != NULL_AREA) {
                spanCount++;
            }
            span = s.next;
        }
    }

    return spanCount;
}

/**
 * Computes a distance field for the compact heightfield.
 * Each span gets a distance value representing how far it is from any boundary or obstacle.
 */
void computeDistanceToBoundary(const CompactHeightfield& compactHeightfield, std::vector<uint8_t>& distanceToBoundary) {
    const int32_t xSize = compactHeightfield.width;
    const int32_t zSize = compactHeightfield.height;
    const int32_t zStride = xSize; // for readability
    const auto& cells = compactHeightfield.cells;
    const auto& spans = compactHeightfield.spans;
    const auto& areas = compactHeightfield.areas;

    // initialize distance array
    distanceToBoundary.assign(size_t(compactHeightfield.spanCount), MAX_DISTANCE);

    // mark boundary cells
    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + z * zStride)];
            for (int32_t spanIndex = cell.index; spanIndex < cell.index + cell.count; ++spanIndex) {
                if (areas[size_t(spanIndex)] == NULL_AREA) {
                    distanceToBoundary[size_t(spanIndex)] = 0;
                    continue;
                }

                const CompactHeightfieldSpan& span = spans[size_t(spanIndex)];

                // check that there is a non-null adjacent span in each of the 4 cardinal directions
                int32_t neighborCount = 0;
                for (int32_t direction = 0; direction < 4; ++direction) {
                    const int32_t neighborConnection = getCon(span, direction);
                    if (neighborConnection == NOT_CONNECTED) {
                        break;
                    }

                    const int32_t neighborX = x + DIR_OFFSETS[direction][0];
                    const int32_t neighborZ = z + DIR_OFFSETS[direction][1];
                    const int32_t neighborSpanIndex = cells[size_t(neighborX + neighborZ * zStride)].index + neighborConnection;

                    if (areas[size_t(neighborSpanIndex)] == NULL_AREA) {
                        break;
                    }
                    neighborCount++;
                }

                // at least one missing neighbour, so this is a boundary cell
                if (neighborCount != 4) {
                    distanceToBoundary[size_t(spanIndex)] = 0;
                }
            }
        }
    }

    // relax spanIndex from neighbour a (direction dirA) and the diagonal b reached from a (direction dirB)
    const auto relax = [&](int32_t x, int32_t z, int32_t spanIndex, int32_t dirA, int32_t dirB) {
        const CompactHeightfieldSpan& span = spans[size_t(spanIndex)];
        if (getCon(span, dirA) == NOT_CONNECTED) return;

        const int32_t aX = x + DIR_OFFSETS[dirA][0];
        const int32_t aY = z + DIR_OFFSETS[dirA][1];
        const int32_t aIndex = cells[size_t(aX + aY * xSize)].index + getCon(span, dirA);
        const CompactHeightfieldSpan& aSpan = spans[size_t(aIndex)];
        int32_t newDistance = std::min(distanceToBoundary[size_t(aIndex)] + 2, 255);
        if (newDistance < distanceToBoundary[size_t(spanIndex)]) {
            distanceToBoundary[size_t(spanIndex)] = uint8_t(newDistance);
        }

        if (getCon(aSpan, dirB) != NOT_CONNECTED) {
            const int32_t bX = aX + DIR_OFFSETS[dirB][0];
            const int32_t bY = aY + DIR_OFFSETS[dirB][1];
            const int32_t bIndex = cells[size_t(bX + bY * xSize)].index + getCon(aSpan, dirB);
            newDistance = std::min(distanceToBoundary[size_t(bIndex)] + 3, 255);
            if (newDistance < distanceToBoundary[size_t(spanIndex)]) {
                distanceToBoundary[size_t(spanIndex)] = uint8_t(newDistance);
            }
        }
    };

    // pass 1: Forward pass (top-left to bottom-right)
    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + z * zStride)];
            const int32_t maxSpanIndex = cell.index + cell.count;

            for (int32_t spanIndex = cell.index; spanIndex < maxSpanIndex; ++spanIndex) {
                // (-1,0) - West neighbor, then (-1,-1) - Northwest diagonal
                relax(x, z, spanIndex, 0, 3);
                // (0,-1) - North neighbor, then (1,-1) - Northeast diagonal
                relax(x, z, spanIndex, 3, 2);
            }
        }
    }

    // pass 2: Backward pass (bottom-right to top-left)
    for (int32_t z = zSize - 1; z >= 0; --z) {
        for (int32_t x = xSize - 1; x >= 0; --x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + z * zStride)];
            const int32_t maxSpanIndex = cell.index + cell.count;

            for (int32_t spanIndex = cell.index; spanIndex < maxSpanIndex; ++spanIndex) {
                // (1,0) - East neighbor, then (1,1) - Southeast diagonal
                relax(x, z, spanIndex, 2, 1);
                // (0,1) - South neighbor, then (-1,1) - Southwest diagonal
                relax(x, z, spanIndex, 1, 0);
            }
        }
    }
}

} // namespace

void buildCompactHeightfield(BuildContext& ctx, double walkableHeightVoxels, double walkableClimbVoxels,
                             const Heightfield& heightfield, CompactHeightfield& out) {
    const int32_t xSize = heightfield.width;
    const int32_t zSize = heightfield.height;
    const int32_t spanCount = getHeightFieldSpanCount(heightfield);
    const size_t numColumns = size_t(xSize) * size_t(zSize);

    out.width = xSize;
    out.height = zSize;
    out.spanCount = spanCount;
    out.walkableHeightVoxels = walkableHeightVoxels;
    out.walkableClimbVoxels = walkableClimbVoxels;
    out.borderSize = 0;
    out.maxDistance = 0;
    out.maxRegions = 0;
    out.bounds = heightfield.bounds;
    out.cellSize = heightfield.cellSize;
    out.cellHeight = heightfield.cellHeight;
    out.cells.assign(numColumns, CompactHeightfieldCell{});
    out.spans.assign(size_t(spanCount), CompactHeightfieldSpan{});
    out.areas.assign(size_t(spanCount), NULL_AREA);
    out.distances.assign(size_t(spanCount), 0);

    // adjust upper bound to account for walkable height
    out.bounds[4] += walkableHeightVoxels * heightfield.cellHeight;

    // fill in cells and spans
    int32_t currentCellIndex = 0;

    for (size_t columnIndex = 0; columnIndex < numColumns; ++columnIndex) {
        int32_t span = heightfield.spans[columnIndex];

        // if there are no spans at this cell, just leave the data to index=0, count=0.
        if (span == -1) {
            continue;
        }

        CompactHeightfieldCell& cell = out.cells[columnIndex];
        cell.index = currentCellIndex;
        cell.count = 0;

        while (span != -1) {
            const HeightfieldSpan& s = heightfield.spanPool[size_t(span)];
            if (s.area != NULL_AREA) {
                const int32_t bot = s.max;
                const int32_t top = s.next != -1 ? heightfield.spanPool[size_t(s.next)].min : MAX_HEIGHT;

                out.spans[size_t(currentCellIndex)].y = std::min(std::max(bot, 0), 0xffff);
                out.spans[size_t(currentCellIndex)].h = std::min(std::max(top - bot, 0), 0xff);
                out.areas[size_t(currentCellIndex)] = uint8_t(s.area);

                currentCellIndex++;
                cell.count++;
            }
            span = s.next;
        }
    }

    // find neighbour connections
    int32_t maxLayerIndex = 0;
    const int32_t zStride = xSize;

    for (int32_t z = 0; z < zSize; ++z) {
        for (int32_t x = 0; x < xSize; ++x) {
            const CompactHeightfieldCell cell = out.cells[size_t(x + z * zStride)];

            for (int32_t i = cell.index; i < cell.index + cell.count; ++i) {
                CompactHeightfieldSpan& span = out.spans[size_t(i)];

                for (int32_t dir = 0; dir < 4; ++dir) {
                    setCon(span, dir, NOT_CONNECTED);

                    const int32_t neighborX = x + DIR_OFFSETS[dir][0];
                    const int32_t neighborZ = z + DIR_OFFSETS[dir][1];

                    // first check that the neighbour cell is in bounds.
                    if (neighborX < 0 || neighborZ < 0 || neighborX >= xSize || neighborZ >= zSize) {
                        continue;
                    }

                    // iterate over all neighbour spans and check if any of them is
                    // accessible from current cell.
                    const CompactHeightfieldCell& neighborCell = out.cells[size_t(neighborX + neighborZ * zStride)];

                    for (int32_t k = neighborCell.index; k < neighborCell.index + neighborCell.count; ++k) {
                        const CompactHeightfieldSpan& neighborSpan = out.spans[size_t(k)];
                        const int32_t bot = std::max(span.y, neighborSpan.y);
                        const int32_t top = std::min(span.y + span.h, neighborSpan.y + neighborSpan.h);

                        // check that the gap between the spans is walkable,
                        // and that the climb height between the gaps is not too high.
                        if (double(top - bot) >= walkableHeightVoxels &&
                            double(std::abs(neighborSpan.y - span.y)) <= walkableClimbVoxels) {
                            // Mark direction as walkable.
                            const int32_t layerIndex = k - neighborCell.index;
                            if (layerIndex < 0 || layerIndex > MAX_LAYERS) {
                                maxLayerIndex = std::max(maxLayerIndex, layerIndex);
                                continue;
                            }
                            setCon(span, dir, layerIndex);
                            break;
                        }
                    }
                }
            }
        }
    }

    if (maxLayerIndex > MAX_LAYERS) {
        ctx.warn("buildCompactHeightfield: Heightfield has too many layers " + std::to_string(maxLayerIndex) +
                 " (max: " + std::to_string(MAX_LAYERS) + ")");
    }
}

void erodeWalkableArea(double walkableRadiusVoxels, CompactHeightfield& compactHeightfield) {
    std::vector<uint8_t> distanceToBoundary;
    computeDistanceToBoundary(compactHeightfield, distanceToBoundary);

    // erode areas that are too close to boundaries
    const double minBoundaryDistance = walkableRadiusVoxels * 2;
    for (int32_t spanIndex = 0; spanIndex < compactHeightfield.spanCount; ++spanIndex) {
        if (double(distanceToBoundary[size_t(spanIndex)]) < minBoundaryDistance) {
            compactHeightfield.areas[size_t(spanIndex)] = NULL_AREA;
        }
    }
}

} // namespace navcat
