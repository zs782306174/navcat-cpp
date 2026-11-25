#include <algorithm>

#include "navcat/generate.h"

namespace navcat {

namespace {

constexpr int32_t LOG_NB_STACKS = 3;
constexpr int32_t NB_STACKS = 1 << LOG_NB_STACKS;
constexpr int32_t EXPAND_ITERS = 8;

inline int32_t neighbourIndex(const CompactHeightfield& chf, int32_t x, int32_t y, const CompactHeightfieldSpan& span,
                              int32_t dir) {
    const int32_t ax = x + DIR_OFFSETS[dir][0];
    const int32_t ay = y + DIR_OFFSETS[dir][1];
    return chf.cells[size_t(ax + ay * chf.width)].index + getCon(span, dir);
}

/**
 * Calculate distance field using a two-pass distance transform algorithm
 */
int32_t calculateDistanceField(const CompactHeightfield& chf, std::vector<uint16_t>& distances) {
    const int32_t w = chf.width;
    const int32_t h = chf.height;
    const auto& cells = chf.cells;
    const auto& spans = chf.spans;

    // initialize distance values to maximum
    std::fill(distances.begin(), distances.end(), uint16_t(0xffff));

    // mark boundary cells
    for (int32_t y = 0; y < h; ++y) {
        for (int32_t x = 0; x < w; ++x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; ++i) {
                const CompactHeightfieldSpan& span = spans[size_t(i)];
                const uint8_t area = chf.areas[size_t(i)];

                int32_t neighborCount = 0;
                for (int32_t dir = 0; dir < 4; ++dir) {
                    if (getCon(span, dir) != NOT_CONNECTED) {
                        const int32_t ai = neighbourIndex(chf, x, y, span, dir);
                        if (area == chf.areas[size_t(ai)]) {
                            neighborCount++;
                        }
                    }
                }
                if (neighborCount != 4) {
                    distances[size_t(i)] = 0;
                }
            }
        }
    }

    // relax i from neighbour a (direction dirA) and the diagonal reached from a (direction dirB)
    const auto relax = [&](int32_t x, int32_t y, int32_t i, int32_t dirA, int32_t dirB) {
        const CompactHeightfieldSpan& span = spans[size_t(i)];
        if (getCon(span, dirA) == NOT_CONNECTED) return;

        const int32_t ax = x + DIR_OFFSETS[dirA][0];
        const int32_t ay = y + DIR_OFFSETS[dirA][1];
        const int32_t ai = cells[size_t(ax + ay * w)].index + getCon(span, dirA);
        const CompactHeightfieldSpan& aSpan = spans[size_t(ai)];
        if (distances[size_t(ai)] + 2 < distances[size_t(i)]) {
            distances[size_t(i)] = uint16_t(distances[size_t(ai)] + 2);
        }

        if (getCon(aSpan, dirB) != NOT_CONNECTED) {
            const int32_t aai = neighbourIndex(chf, ax, ay, aSpan, dirB);
            if (distances[size_t(aai)] + 3 < distances[size_t(i)]) {
                distances[size_t(i)] = uint16_t(distances[size_t(aai)] + 3);
            }
        }
    };

    // pass 1: forward pass
    for (int32_t y = 0; y < h; ++y) {
        for (int32_t x = 0; x < w; ++x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; ++i) {
                // (-1,0) - west, then (-1,-1) - northwest
                relax(x, y, i, 0, 3);
                // (0,-1) - north, then (1,-1) - northeast
                relax(x, y, i, 3, 2);
            }
        }
    }

    // pass 2: backward pass
    for (int32_t y = h - 1; y >= 0; --y) {
        for (int32_t x = w - 1; x >= 0; --x) {
            const CompactHeightfieldCell& cell = cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; ++i) {
                // (1,0) - east, then (1,1) - southeast
                relax(x, y, i, 2, 1);
                // (0,1) - south, then (-1,1) - southwest
                relax(x, y, i, 1, 0);
            }
        }
    }

    // find maximum distance
    int32_t maxDist = 0;
    for (int32_t i = 0; i < chf.spanCount; ++i) {
        maxDist = std::max(int32_t(distances[size_t(i)]), maxDist);
    }

    return maxDist;
}

/**
 * Apply box blur filter to smooth distance values
 */
void boxBlur(const CompactHeightfield& chf, int32_t threshold, const std::vector<uint16_t>& srcDistances,
             std::vector<uint16_t>& dstDistances) {
    const int32_t w = chf.width;
    const int32_t h = chf.height;

    const int32_t scaledThreshold = threshold * 2;

    for (int32_t y = 0; y < h; ++y) {
        for (int32_t x = 0; x < w; ++x) {
            const CompactHeightfieldCell& cell = chf.cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; ++i) {
                const CompactHeightfieldSpan& span = chf.spans[size_t(i)];
                const int32_t cd = srcDistances[size_t(i)];

                if (cd <= scaledThreshold) {
                    dstDistances[size_t(i)] = uint16_t(cd);
                    continue;
                }

                int32_t d = cd;
                for (int32_t dir = 0; dir < 4; ++dir) {
                    if (getCon(span, dir) != NOT_CONNECTED) {
                        const int32_t ax = x + DIR_OFFSETS[dir][0];
                        const int32_t ay = y + DIR_OFFSETS[dir][1];
                        const int32_t ai = chf.cells[size_t(ax + ay * w)].index + getCon(span, dir);
                        d += srcDistances[size_t(ai)];

                        const CompactHeightfieldSpan& aSpan = chf.spans[size_t(ai)];
                        const int32_t dir2 = (dir + 1) & 0x3;
                        if (getCon(aSpan, dir2) != NOT_CONNECTED) {
                            const int32_t ai2 = neighbourIndex(chf, ax, ay, aSpan, dir2);
                            d += srcDistances[size_t(ai2)];
                        } else {
                            d += cd;
                        }
                    } else {
                        d += cd * 2;
                    }
                }
                // Math.floor((d + 5) / 9) on a non-negative integer
                dstDistances[size_t(i)] = uint16_t((d + 5) / 9);
            }
        }
    }
}

struct LevelStackEntry {
    int32_t x;
    int32_t y;
    int32_t index;
};

using LevelStack = std::vector<LevelStackEntry>;

/**
 * Paint a rectangular region with the given region ID
 */
void paintRectRegion(int32_t minx, int32_t maxx, int32_t miny, int32_t maxy, int32_t regId, const CompactHeightfield& chf,
                     std::vector<int32_t>& srcReg) {
    const int32_t w = chf.width;
    for (int32_t y = miny; y < maxy; y++) {
        for (int32_t x = minx; x < maxx; x++) {
            const CompactHeightfieldCell& cell = chf.cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; i++) {
                if (chf.areas[size_t(i)] != NULL_AREA) {
                    srcReg[size_t(i)] = regId;
                }
            }
        }
    }
}

/**
 * Sort cells by their distance level into stacks
 */
void sortCellsByLevel(int32_t startLevel, const CompactHeightfield& chf, const std::vector<int32_t>& srcReg, int32_t nbStacks,
                      LevelStack* stacks, int32_t logLevelsPerStack) {
    const int32_t w = chf.width;
    const int32_t h = chf.height;
    const int32_t adjustedStartLevel = startLevel >> logLevelsPerStack;

    // clear all stacks
    for (int32_t j = 0; j < nbStacks; j++) {
        stacks[j].clear();
    }

    // put all cells in the level range into appropriate stacks
    for (int32_t y = 0; y < h; y++) {
        for (int32_t x = 0; x < w; x++) {
            const CompactHeightfieldCell& cell = chf.cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; i++) {
                if (chf.areas[size_t(i)] == NULL_AREA || srcReg[size_t(i)] != 0) {
                    continue;
                }

                const int32_t level = chf.distances[size_t(i)] >> logLevelsPerStack;
                int32_t sId = adjustedStartLevel - level;
                if (sId >= nbStacks) {
                    continue;
                }
                if (sId < 0) {
                    sId = 0;
                }

                stacks[sId].push_back({x, y, i});
            }
        }
    }
}

/**
 * Append entries from source stack to destination stack
 */
void appendStacks(const LevelStack& srcStack, LevelStack& dstStack, const std::vector<int32_t>& srcReg) {
    for (size_t j = 0; j < srcStack.size(); j++) {
        const LevelStackEntry& entry = srcStack[j];
        if (entry.index < 0 || srcReg[size_t(entry.index)] != 0) {
            continue;
        }
        dstStack.push_back(entry);
    }
}

/**
 * Flood fill a region starting from a given point
 */
bool floodRegion(int32_t x, int32_t y, int32_t i, int32_t level, int32_t r, const CompactHeightfield& chf,
                 std::vector<int32_t>& srcReg, std::vector<int32_t>& srcDist, LevelStack& stack) {
    const int32_t w = chf.width;
    const uint8_t area = chf.areas[size_t(i)];

    // flood fill mark region
    stack.clear();
    stack.push_back({x, y, i});
    srcReg[size_t(i)] = r;
    srcDist[size_t(i)] = 0;

    const int32_t lev = level >= 2 ? level - 2 : 0;
    int32_t count = 0;

    while (!stack.empty()) {
        const LevelStackEntry current = stack.back();
        stack.pop_back();
        const int32_t cx = current.x;
        const int32_t cy = current.y;
        const int32_t ci = current.index;

        const CompactHeightfieldSpan& span = chf.spans[size_t(ci)];

        // check if any neighbors already have a valid region set
        int32_t ar = 0;
        for (int32_t dir = 0; dir < 4; dir++) {
            if (getCon(span, dir) != NOT_CONNECTED) {
                const int32_t ax = cx + DIR_OFFSETS[dir][0];
                const int32_t ay = cy + DIR_OFFSETS[dir][1];
                const int32_t ai = chf.cells[size_t(ax + ay * w)].index + getCon(span, dir);

                if (chf.areas[size_t(ai)] != area) {
                    continue;
                }

                const int32_t nr = srcReg[size_t(ai)];
                if (nr & BORDER_REG) {
                    continue;
                }
                if (nr != 0 && nr != r) {
                    ar = nr;
                    break;
                }

                const CompactHeightfieldSpan& aSpan = chf.spans[size_t(ai)];
                const int32_t dir2 = (dir + 1) & 0x3;
                if (getCon(aSpan, dir2) != NOT_CONNECTED) {
                    const int32_t ai2 = neighbourIndex(chf, ax, ay, aSpan, dir2);

                    if (chf.areas[size_t(ai2)] != area) {
                        continue;
                    }

                    const int32_t nr2 = srcReg[size_t(ai2)];
                    if (nr2 != 0 && nr2 != r) {
                        ar = nr2;
                        break;
                    }
                }
            }
        }

        if (ar != 0) {
            srcReg[size_t(ci)] = 0;
            continue;
        }

        count++;

        // expand neighbors
        for (int32_t dir = 0; dir < 4; dir++) {
            if (getCon(span, dir) != NOT_CONNECTED) {
                const int32_t ax = cx + DIR_OFFSETS[dir][0];
                const int32_t ay = cy + DIR_OFFSETS[dir][1];
                const int32_t ai = chf.cells[size_t(ax + ay * w)].index + getCon(span, dir);

                if (chf.areas[size_t(ai)] != area) {
                    continue;
                }
                if (chf.distances[size_t(ai)] >= lev && srcReg[size_t(ai)] == 0) {
                    srcReg[size_t(ai)] = r;
                    srcDist[size_t(ai)] = 0;
                    stack.push_back({ax, ay, ai});
                }
            }
        }
    }

    return count > 0;
}

struct DirtyEntry {
    int32_t index;
    int32_t region;
    int32_t distance2;
};

/**
 * Expand regions iteratively
 */
void expandRegions(int32_t maxIter, int32_t level, const CompactHeightfield& chf, std::vector<int32_t>& srcReg,
                   std::vector<int32_t>& srcDist, LevelStack& stack, bool fillStack, std::vector<DirtyEntry>& dirtyEntries) {
    const int32_t w = chf.width;
    const int32_t h = chf.height;

    if (fillStack) {
        // find cells revealed by the raised level
        stack.clear();
        for (int32_t y = 0; y < h; y++) {
            for (int32_t x = 0; x < w; x++) {
                const CompactHeightfieldCell& cell = chf.cells[size_t(x + y * w)];
                for (int32_t i = cell.index; i < cell.index + cell.count; i++) {
                    if (chf.distances[size_t(i)] >= level && srcReg[size_t(i)] == 0 && chf.areas[size_t(i)] != NULL_AREA) {
                        stack.push_back({x, y, i});
                    }
                }
            }
        }
    } else {
        // mark cells which already have a region
        for (size_t j = 0; j < stack.size(); j++) {
            const int32_t i = stack[j].index;
            if (srcReg[size_t(i)] != 0) {
                stack[j].index = -1;
            }
        }
    }

    int32_t iter = 0;

    while (!stack.empty()) {
        size_t failed = 0;
        dirtyEntries.clear();

        for (size_t j = 0; j < stack.size(); j++) {
            const int32_t x = stack[j].x;
            const int32_t y = stack[j].y;
            const int32_t i = stack[j].index;

            if (i < 0) {
                failed++;
                continue;
            }

            int32_t r = srcReg[size_t(i)];
            int32_t d2 = 0xffff;
            const uint8_t area = chf.areas[size_t(i)];
            const CompactHeightfieldSpan& span = chf.spans[size_t(i)];

            for (int32_t dir = 0; dir < 4; dir++) {
                if (getCon(span, dir) == NOT_CONNECTED) continue;

                const int32_t ai = neighbourIndex(chf, x, y, span, dir);

                if (chf.areas[size_t(ai)] != area) continue;

                if (srcReg[size_t(ai)] > 0 && (srcReg[size_t(ai)] & BORDER_REG) == 0) {
                    if (srcDist[size_t(ai)] + 2 < d2) {
                        r = srcReg[size_t(ai)];
                        d2 = srcDist[size_t(ai)] + 2;
                    }
                }
            }

            if (r) {
                stack[j].index = -1; // mark as used
                dirtyEntries.push_back({i, r, d2});
            } else {
                failed++;
            }
        }

        // copy entries that differ to keep them in sync
        for (size_t i = 0; i < dirtyEntries.size(); i++) {
            const DirtyEntry& entry = dirtyEntries[i];
            srcReg[size_t(entry.index)] = entry.region;
            srcDist[size_t(entry.index)] = entry.distance2;
        }

        if (failed == stack.size()) {
            break;
        }

        if (level > 0) {
            iter++;
            if (iter >= maxIter) {
                break;
            }
        }
    }
}

/**
 * Region data structure for merging and filtering
 */
struct Region {
    int32_t spanCount = 0;
    int32_t id = 0;
    int32_t areaType = 0;
    bool remap = false;
    bool visited = false;
    bool overlap = false;
    bool connectsToBorder = false;
    int32_t ymin = 0xffff;
    int32_t ymax = 0;
    std::vector<int32_t> connections;
    std::vector<int32_t> floors;
};

/* helper functions for region merging and filtering */

void addUniqueFloorRegion(Region& reg, int32_t n) {
    for (size_t i = 0; i < reg.floors.size(); i++) {
        if (reg.floors[i] == n) return;
    }
    reg.floors.push_back(n);
}

bool isRegionConnectedToBorder(const Region& reg) {
    for (size_t i = 0; i < reg.connections.size(); i++) {
        if (reg.connections[i] == 0) return true;
    }
    return false;
}

bool canMergeWithRegion(const Region& rega, const Region& regb) {
    if (rega.areaType != regb.areaType) return false;
    int32_t n = 0;
    for (size_t i = 0; i < rega.connections.size(); i++) {
        if (rega.connections[i] == regb.id) n++;
    }
    if (n > 1) return false;
    for (size_t i = 0; i < rega.floors.size(); i++) {
        if (rega.floors[i] == regb.id) return false;
    }
    return true;
}

void removeAdjacentNeighbors(Region& reg) {
    std::vector<int32_t>& connections = reg.connections;
    // remove adjacent duplicates
    for (size_t i = 0; i < connections.size() && connections.size() > 1;) {
        const size_t ni = (i + 1) % connections.size();
        if (connections[i] == connections[ni]) {
            // remove duplicate
            for (size_t j = i; j < connections.size() - 1; j++) {
                connections[j] = connections[j + 1];
            }
            connections.pop_back();
        } else {
            i++;
        }
    }
}

bool mergeRegions(Region& rega, Region& regb) {
    const int32_t aid = rega.id;
    const int32_t bid = regb.id;

    // duplicate current neighbourhood (bcon is copied too, so it stays valid when rega and regb are the same region)
    const std::vector<int32_t> acon = rega.connections;
    const std::vector<int32_t> bcon = regb.connections;

    // find insertion point on A
    int32_t insa = -1;
    for (size_t i = 0; i < acon.size(); i++) {
        if (acon[i] == bid) {
            insa = int32_t(i);
            break;
        }
    }
    if (insa == -1) return false;

    // find insertion point on B
    int32_t insb = -1;
    for (size_t i = 0; i < bcon.size(); i++) {
        if (bcon[i] == aid) {
            insb = int32_t(i);
            break;
        }
    }
    if (insb == -1) return false;

    // merge neighbors
    rega.connections.clear();
    for (size_t i = 0; i + 1 < acon.size(); i++) {
        rega.connections.push_back(acon[(size_t(insa) + 1 + i) % acon.size()]);
    }
    for (size_t i = 0; i + 1 < bcon.size(); i++) {
        rega.connections.push_back(bcon[(size_t(insb) + 1 + i) % bcon.size()]);
    }

    removeAdjacentNeighbors(rega);

    for (size_t j = 0; j < regb.floors.size(); j++) {
        addUniqueFloorRegion(rega, regb.floors[j]);
    }
    rega.spanCount += regb.spanCount;
    regb.spanCount = 0;
    regb.connections.clear();

    return true;
}

void replaceNeighbor(Region& reg, int32_t oldId, int32_t newId) {
    bool neiChanged = false;
    for (size_t i = 0; i < reg.connections.size(); i++) {
        if (reg.connections[i] == oldId) {
            reg.connections[i] = newId;
            neiChanged = true;
        }
    }
    for (size_t i = 0; i < reg.floors.size(); i++) {
        if (reg.floors[i] == oldId) {
            reg.floors[i] = newId;
        }
    }
    if (neiChanged) {
        removeAdjacentNeighbors(reg);
    }
}

bool isSolidEdge(const CompactHeightfield& chf, const std::vector<int32_t>& srcReg, int32_t x, int32_t y, int32_t i,
                 int32_t dir) {
    const CompactHeightfieldSpan& span = chf.spans[size_t(i)];
    int32_t r = 0;
    if (getCon(span, dir) != NOT_CONNECTED) {
        const int32_t ai = neighbourIndex(chf, x, y, span, dir);
        r = srcReg[size_t(ai)];
    }
    if (r == srcReg[size_t(i)]) return false;
    return true;
}

void walkContour(BuildContext& ctx, int32_t x, int32_t y, int32_t i, int32_t dir, const CompactHeightfield& chf,
                 const std::vector<int32_t>& srcReg, std::vector<int32_t>& cont) {
    const int32_t startDir = dir;
    const int32_t starti = i;

    const CompactHeightfieldSpan& ss = chf.spans[size_t(i)];
    int32_t curReg = 0;
    if (getCon(ss, dir) != NOT_CONNECTED) {
        const int32_t ai = neighbourIndex(chf, x, y, ss, dir);
        curReg = srcReg[size_t(ai)];
    }
    cont.push_back(curReg);

    int32_t iter = 0;
    int32_t currentX = x;
    int32_t currentY = y;
    int32_t currentI = i;
    int32_t currentDir = dir;

    while (++iter < 40000) {
        const CompactHeightfieldSpan& s = chf.spans[size_t(currentI)];

        if (isSolidEdge(chf, srcReg, currentX, currentY, currentI, currentDir)) {
            // choose the edge corner
            int32_t r = 0;
            if (getCon(s, currentDir) != NOT_CONNECTED) {
                const int32_t ai = neighbourIndex(chf, currentX, currentY, s, currentDir);
                r = srcReg[size_t(ai)];
            }
            if (r != curReg) {
                curReg = r;
                cont.push_back(curReg);
            }

            currentDir = (currentDir + 1) & 0x3; // rotate CW
        } else {
            int32_t ni = -1;
            const int32_t nx = currentX + DIR_OFFSETS[currentDir][0];
            const int32_t ny = currentY + DIR_OFFSETS[currentDir][1];
            if (getCon(s, currentDir) != NOT_CONNECTED) {
                const CompactHeightfieldCell& nc = chf.cells[size_t(nx + ny * chf.width)];
                ni = nc.index + getCon(s, currentDir);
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
            currentDir = (currentDir + 3) & 0x3; // rotate CCW
        }

        if (starti == currentI && startDir == currentDir) {
            break;
        }
    }

    // remove adjacent duplicates
    if (cont.size() > 1) {
        for (size_t j = 0; j < cont.size();) {
            const size_t nj = (j + 1) % cont.size();
            if (cont[j] == cont[nj]) {
                for (size_t k = j; k < cont.size() - 1; k++) {
                    cont[k] = cont[k + 1];
                }
                cont.pop_back();
            } else {
                j++;
            }
        }
    }
}

/**
 * Merge and filter regions based on size criteria
 */
bool mergeAndFilterRegions(BuildContext& ctx, double minRegionArea, double mergeRegionSize, CompactHeightfield& chf,
                           std::vector<int32_t>& srcReg) {
    const int32_t w = chf.width;
    const int32_t h = chf.height;
    const int32_t nreg = chf.maxRegions + 1;

    // construct regions
    std::vector<Region> regions(static_cast<size_t>(nreg));
    for (int32_t i = 0; i < nreg; i++) {
        regions[size_t(i)].id = i;
    }

    // find edge of a region and find connections around the contour
    for (int32_t y = 0; y < h; y++) {
        for (int32_t x = 0; x < w; x++) {
            const CompactHeightfieldCell& cell = chf.cells[size_t(x + y * w)];
            for (int32_t i = cell.index; i < cell.index + cell.count; i++) {
                const int32_t r = srcReg[size_t(i)];
                if (r == 0 || r >= nreg) continue;

                Region& reg = regions[size_t(r)];
                reg.spanCount++;

                // update floors
                for (int32_t j = cell.index; j < cell.index + cell.count; j++) {
                    if (i == j) continue;
                    const int32_t floorId = srcReg[size_t(j)];
                    if (floorId == 0 || floorId >= nreg) continue;
                    if (floorId == r) {
                        reg.overlap = true;
                    }
                    addUniqueFloorRegion(reg, floorId);
                }

                // have found contour
                if (!reg.connections.empty()) continue;

                reg.areaType = chf.areas[size_t(i)];

                // check if this cell is next to a border
                int32_t ndir = -1;
                for (int32_t dir = 0; dir < 4; dir++) {
                    if (isSolidEdge(chf, srcReg, x, y, i, dir)) {
                        ndir = dir;
                        break;
                    }
                }

                if (ndir != -1) {
                    // the cell is at border - walk around the contour to find all neighbors
                    walkContour(ctx, x, y, i, ndir, chf, srcReg, reg.connections);
                }
            }
        }
    }

    // remove too small regions
    std::vector<int32_t> stack;
    std::vector<int32_t> trace;

    for (int32_t i = 0; i < nreg; i++) {
        Region& reg = regions[size_t(i)];
        if (reg.id == 0 || reg.id & BORDER_REG) continue;
        if (reg.spanCount == 0) continue;
        if (reg.visited) continue;

        // count the total size of all connected regions
        bool connectsToBorder = false;
        int32_t spanCount = 0;
        stack.clear();
        trace.clear();

        reg.visited = true;
        stack.push_back(i);

        while (!stack.empty()) {
            const int32_t ri = stack.back();
            stack.pop_back();
            const Region& creg = regions[size_t(ri)];

            spanCount += creg.spanCount;
            trace.push_back(ri);

            for (size_t j = 0; j < creg.connections.size(); j++) {
                if (creg.connections[j] & BORDER_REG) {
                    connectsToBorder = true;
                    continue;
                }
                Region& neireg = regions[size_t(creg.connections[j])];
                if (neireg.visited) continue;
                if (neireg.id == 0 || neireg.id & BORDER_REG) continue;

                stack.push_back(neireg.id);
                neireg.visited = true;
            }
        }

        // if the accumulated region size is too small, remove it
        if (double(spanCount) < minRegionArea && !connectsToBorder) {
            for (size_t j = 0; j < trace.size(); j++) {
                regions[size_t(trace[j])].spanCount = 0;
                regions[size_t(trace[j])].id = 0;
            }
        }
    }

    // merge too small regions to neighbor regions
    int32_t mergeCount = 0;
    do {
        mergeCount = 0;
        for (int32_t i = 0; i < nreg; i++) {
            Region& reg = regions[size_t(i)];
            if (reg.id == 0 || reg.id & BORDER_REG) continue;
            if (reg.overlap) continue;
            if (reg.spanCount == 0) continue;

            // check to see if the region should be merged
            if (double(reg.spanCount) > mergeRegionSize && isRegionConnectedToBorder(reg)) {
                continue;
            }

            // find smallest neighbor region that connects to this one
            int32_t smallest = 0xfffffff;
            int32_t mergeId = reg.id;
            for (size_t j = 0; j < reg.connections.size(); j++) {
                if (reg.connections[j] & BORDER_REG) continue;
                const Region& mreg = regions[size_t(reg.connections[j])];
                if (mreg.id == 0 || mreg.id & BORDER_REG || mreg.overlap) continue;
                if (mreg.spanCount < smallest && canMergeWithRegion(reg, mreg) && canMergeWithRegion(mreg, reg)) {
                    smallest = mreg.spanCount;
                    mergeId = mreg.id;
                }
            }

            // found new id
            if (mergeId != reg.id) {
                const int32_t oldId = reg.id;
                Region& target = regions[size_t(mergeId)];

                // merge neighbors
                if (mergeRegions(target, reg)) {
                    // fixup regions pointing to current region
                    for (int32_t j = 0; j < nreg; j++) {
                        Region& other = regions[size_t(j)];
                        if (other.id == 0 || other.id & BORDER_REG) continue;
                        if (other.id == oldId) {
                            other.id = mergeId;
                        }
                        replaceNeighbor(other, oldId, mergeId);
                    }
                    mergeCount++;
                }
            }
        }
    } while (mergeCount > 0);

    // compress region IDs
    for (int32_t i = 0; i < nreg; i++) {
        Region& reg = regions[size_t(i)];
        reg.remap = false;
        if (reg.id == 0) continue;
        if (reg.id & BORDER_REG) continue;
        reg.remap = true;
    }

    int32_t regIdGen = 0;
    for (int32_t i = 0; i < nreg; i++) {
        if (!regions[size_t(i)].remap) continue;
        const int32_t oldId = regions[size_t(i)].id;
        const int32_t newId = ++regIdGen;
        for (int32_t j = i; j < nreg; j++) {
            if (regions[size_t(j)].id == oldId) {
                regions[size_t(j)].id = newId;
                regions[size_t(j)].remap = false;
            }
        }
    }
    chf.maxRegions = regIdGen;

    // remap regions
    for (int32_t i = 0; i < chf.spanCount; i++) {
        if ((srcReg[size_t(i)] & BORDER_REG) == 0) {
            srcReg[size_t(i)] = regions[size_t(srcReg[size_t(i)])].id;
        }
    }

    return true;
}

} // namespace

void buildDistanceField(CompactHeightfield& compactHeightfield) {
    // create temporary array for blurring
    std::vector<uint16_t> tempDistances(size_t(compactHeightfield.spanCount), 0);

    // calculate distance field directly into the heightfield's distances array
    const int32_t maxDist = calculateDistanceField(compactHeightfield, compactHeightfield.distances);
    compactHeightfield.maxDistance = maxDist;

    // apply box blur
    boxBlur(compactHeightfield, 1, compactHeightfield.distances, tempDistances);

    // copy the box blur result back to the heightfield
    compactHeightfield.distances.swap(tempDistances);
}

bool buildRegions(BuildContext& ctx, CompactHeightfield& compactHeightfield, int32_t borderSize, double minRegionArea,
                  double mergeRegionArea) {
    CompactHeightfield& chf = compactHeightfield;

    // region building constants
    const int32_t w = chf.width;
    const int32_t h = chf.height;

    // initialize region and distance buffers
    std::vector<int32_t> srcReg(size_t(chf.spanCount), 0);
    std::vector<int32_t> srcDist(size_t(chf.spanCount), 0);

    int32_t regionId = 1;
    int32_t level = (chf.maxDistance + 1) & ~1;

    // initialize level stacks
    LevelStack lvlStacks[NB_STACKS];
    LevelStack stack;
    std::vector<DirtyEntry> dirtyEntries;

    // paint border regions if border size is specified
    if (borderSize > 0) {
        const int32_t bw = std::min(w, borderSize);
        const int32_t bh = std::min(h, borderSize);

        // paint border rectangles
        paintRectRegion(0, bw, 0, h, regionId | BORDER_REG, chf, srcReg);
        regionId++;
        paintRectRegion(w - bw, w, 0, h, regionId | BORDER_REG, chf, srcReg);
        regionId++;
        paintRectRegion(0, w, 0, bh, regionId | BORDER_REG, chf, srcReg);
        regionId++;
        paintRectRegion(0, w, h - bh, h, regionId | BORDER_REG, chf, srcReg);
        regionId++;
    }

    chf.borderSize = borderSize;

    int32_t sId = -1;
    while (level > 0) {
        level = level >= 2 ? level - 2 : 0;
        sId = (sId + 1) & (NB_STACKS - 1);

        if (sId == 0) {
            sortCellsByLevel(level, chf, srcReg, NB_STACKS, lvlStacks, 1);
        } else {
            appendStacks(lvlStacks[sId - 1], lvlStacks[sId], srcReg);
        }

        // expand current regions until no empty connected cells found
        expandRegions(EXPAND_ITERS, level, chf, srcReg, srcDist, lvlStacks[sId], false, dirtyEntries);

        // mark new regions with IDs
        for (size_t j = 0; j < lvlStacks[sId].size(); j++) {
            const LevelStackEntry current = lvlStacks[sId][j];
            const int32_t x = current.x;
            const int32_t y = current.y;
            const int32_t i = current.index;

            if (i >= 0 && srcReg[size_t(i)] == 0) {
                if (floodRegion(x, y, i, level, regionId, chf, srcReg, srcDist, stack)) {
                    if (regionId == 0xffff) {
                        ctx.error("Region ID overflow");
                        return false;
                    }
                    regionId++;
                }
            }
        }
    }

    // expand current regions until no empty connected cells found
    expandRegions(EXPAND_ITERS * 8, 0, chf, srcReg, srcDist, stack, true, dirtyEntries);

    // merge regions and filter out small regions
    chf.maxRegions = regionId;

    if (!mergeAndFilterRegions(ctx, minRegionArea, mergeRegionArea, chf, srcReg)) {
        ctx.error("Failed to merge and filter regions");
        return false;
    }

    // write the result to compact heightfield spans
    for (int32_t i = 0; i < chf.spanCount; i++) {
        chf.spans[size_t(i)].region = srcReg[size_t(i)];
    }

    return true;
}

} // namespace navcat
