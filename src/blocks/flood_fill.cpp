#include <unordered_set>

#include "navcat/generators.h"

namespace navcat {

void floodFillNavMesh(const NavMesh& navMesh, const NodeRef* startNodeRefs, int startCount, FloodFillResult& out) {
    out.reachable.clear();
    out.unreachable.clear();

    std::unordered_set<NodeRef> visited;
    std::vector<NodeRef> queue(startNodeRefs, startNodeRefs + startCount);

    // bfs from all starting polygons to find all reachable polygons. `head`
    // is the read position of the queue; `out.reachable` keeps visit order
    for (size_t head = 0; head < queue.size(); head++) {
        const NodeRef currentNodeRef = queue[head];

        if (visited.count(currentNodeRef)) continue;

        visited.insert(currentNodeRef);
        out.reachable.push_back(currentNodeRef);

        // follow all links
        const NavMeshNode* node = getNodeByRef(navMesh, currentNodeRef);
        if (!node) continue;
        for (const int32_t linkIndex : node->links) {
            const NavMeshLink& link = navMesh.links[size_t(linkIndex)];
            if (visited.count(link.toNodeRef)) continue;
            queue.push_back(link.toNodeRef);
        }
    }

    // unreached polygons, tiles in id order like `for...in`
    for (const auto& tile : navMesh.tiles) {
        if (!tile) continue;
        for (int polyIndex = 0; polyIndex < int(tile->polys.size()); polyIndex++) {
            const NavMeshNode& node = getNodeByTileAndPoly(navMesh, *tile, polyIndex);
            if (!visited.count(node.ref)) out.unreachable.push_back(node.ref);
        }
    }
}

} // namespace navcat
