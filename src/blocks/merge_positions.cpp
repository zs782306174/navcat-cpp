#include <cstring>
#include <unordered_map>

#include "navcat/generators.h"

namespace navcat {

namespace {

struct PositionKey {
    uint64_t x, y, z;
    bool operator==(const PositionKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct PositionKeyHash {
    size_t operator()(const PositionKey& k) const {
        uint64_t h = k.x * 0x9E3779B97F4A7C15ull;
        h ^= k.y + 0xC2B2AE3D27D4EB4Full + (h << 6) + (h >> 2);
        h ^= k.z + 0x165667B19E3779F9ull + (h << 6) + (h >> 2);
        return size_t(h);
    }
};

/** bit pattern of a coordinate, normalised so that -0 and 0, and all NaNs, share a key */
uint64_t keyBits(double value) {
    if (value == 0) value = 0;                        // -0 becomes 0
    if (value != value) return 0x7ff8000000000000ull; // every NaN maps to one pattern
    uint64_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

} // namespace

void mergePositionsAndIndices(const MeshInput* meshes, int meshCount, std::vector<double>& outPositions,
                              std::vector<uint32_t>& outIndices) {
    outPositions.clear();
    outIndices.clear();

    std::unordered_map<PositionKey, uint32_t, PositionKeyHash> positionToIndex;
    uint32_t indexCounter = 0;

    for (int m = 0; m < meshCount; m++) {
        const MeshInput& mesh = meshes[m];
        for (int i = 0; i < mesh.indexCount; i++) {
            const size_t pt = size_t(mesh.indices[i]) * 3;

            const double x = mesh.positions[pt];
            const double y = mesh.positions[pt + 1];
            const double z = mesh.positions[pt + 2];

            const PositionKey key{keyBits(x), keyBits(y), keyBits(z)};
            auto [it, inserted] = positionToIndex.try_emplace(key, indexCounter);

            if (inserted) {
                outPositions.push_back(x);
                outPositions.push_back(y);
                outPositions.push_back(z);
                indexCounter++;
            }

            outIndices.push_back(it->second);
        }
    }
}

} // namespace navcat
