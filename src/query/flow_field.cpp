#include <algorithm>
#include <functional>

#include "navcat/query.h"

namespace navcat {

namespace {

/** node index of a reachable node of the field, -1 otherwise */
int64_t reachableIndex(const FlowField& field, NodeRef nodeRef) {
    if (nodeRef == INVALID_NODE_REF) return -1;
    const size_t index = getNodeRefIndex(nodeRef);
    if (index >= field.nodeRefs.size() || field.nodeRefs[index] != nodeRef || !(field.costs[index] < INF)) return -1;
    return int64_t(index);
}

} // namespace

bool bakeFlowField(FlowField& field, const NavMesh& navMesh, NodeRef targetRef, const Vec3& targetPosition,
                   const QueryFilter& filter) {
    field.targetRef = targetRef;
    field.targetPosition = targetPosition;
    field.filter = filter;
    field.navMesh = &navMesh;
    field.navMeshRevision = int64_t(navMesh.revision);

    const size_t nodeCount = navMesh.nodes.size();
    field.nodeRefs.assign(nodeCount, INVALID_NODE_REF);
    field.costs.assign(nodeCount, INF);
    field.nextRefs.assign(nodeCount, INVALID_NODE_REF);
    field.exits.assign(nodeCount, Vec3{0, 0, 0});
    field.settled.assign(nodeCount, 0);
    field.reachable.clear();
    field.open.clear();

    if (!isValidNodeRef(navMesh, targetRef) || getNodeRefType(targetRef) != NodeType::POLY ||
        !field.filter.passFilter(targetRef, navMesh) || !vec3::finite(field.targetPosition)) {
        return false;
    }

    const QueryFilter& costFilter = field.filter;
    std::vector<std::pair<double, int32_t>>& open = field.open;
    const auto heapOrder = std::greater<std::pair<double, int32_t>>();

    const size_t targetIndex = getNodeRefIndex(targetRef);
    field.nodeRefs[targetIndex] = targetRef;
    field.costs[targetIndex] = 0;
    field.exits[targetIndex] = field.targetPosition;
    open.emplace_back(0.0, int32_t(targetIndex));

    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), heapOrder);
        const size_t index = size_t(open.back().second);
        open.pop_back();
        // a node is pushed again whenever its cost drops; only its cheapest entry settles it
        if (field.settled[index] != 0) continue;
        field.settled[index] = 1;
        field.reachable.push_back(int32_t(index));

        const NodeRef nodeRef = field.nodeRefs[index];
        const NodeRef nextRef = field.nextRefs[index];
        const Vec3 exit = field.exits[index];
        const double cost = field.costs[index];

        // links are two-way, so the nodes that can step into this one are its linked nodes
        for (const int32_t linkIndex : navMesh.nodes[index].links) {
            const NodeRef neighbourRef = navMesh.links[size_t(linkIndex)].toNodeRef;
            if (getNodeRefType(neighbourRef) != NodeType::POLY || !costFilter.passFilter(neighbourRef, navMesh)) continue;
            const size_t neighbourIndex = getNodeRefIndex(neighbourRef);
            if (field.settled[neighbourIndex] != 0) continue;

            // the neighbour's route leaves it through the portal into this node, then crosses this node to its exit
            Vec3 portal;
            if (!getEdgeMidPoint(navMesh, neighbourRef, nodeRef, portal)) continue;
            const double neighbourCost = cost + costFilter.getCost(portal, exit, navMesh, neighbourRef, nodeRef, nextRef);
            if (!(neighbourCost < field.costs[neighbourIndex])) continue;

            field.nodeRefs[neighbourIndex] = neighbourRef;
            field.costs[neighbourIndex] = neighbourCost;
            field.nextRefs[neighbourIndex] = nodeRef;
            field.exits[neighbourIndex] = portal;
            open.emplace_back(neighbourCost, int32_t(neighbourIndex));
            std::push_heap(open.begin(), open.end(), heapOrder);
        }
    }

    return true;
}

bool isFlowFieldCurrent(const FlowField& field, const NavMesh& navMesh) {
    return field.navMesh == &navMesh && field.navMeshRevision == int64_t(navMesh.revision);
}

double getFlowFieldCost(const FlowField& field, NodeRef nodeRef) {
    const int64_t index = reachableIndex(field, nodeRef);
    return index < 0 ? INF : field.costs[size_t(index)];
}

double getFlowFieldCostFrom(const FlowField& field, NodeRef nodeRef, const Vec3& position) {
    const int64_t index = reachableIndex(field, nodeRef);
    return index < 0 ? INF : field.costs[size_t(index)] + vec3::distance(position, field.exits[size_t(index)]);
}

NodeRef getFlowFieldNext(const FlowField& field, NodeRef nodeRef) {
    const int64_t index = reachableIndex(field, nodeRef);
    return index < 0 ? INVALID_NODE_REF : field.nextRefs[size_t(index)];
}

bool followFlowField(const FlowField& field, const NavMesh& navMesh, NodeRef startRef, std::vector<NodeRef>& out) {
    out.clear();
    NodeRef nodeRef = startRef;

    // A start node outside the field (it fails the filter, like a polygon closed
    // under an agent) steps to the linked node with the cheapest route first; the
    // A* search does not filter its start node either.
    if (reachableIndex(field, startRef) < 0) {
        const NavMeshNode* startNode = isValidNodeRef(navMesh, startRef) ? getNodeByRef(navMesh, startRef) : nullptr;
        if (!startNode) return false;
        NodeRef bestRef = INVALID_NODE_REF;
        double bestCost = INF;
        for (const int32_t linkIndex : startNode->links) {
            const NodeRef neighbourRef = navMesh.links[size_t(linkIndex)].toNodeRef;
            const int64_t index = reachableIndex(field, neighbourRef);
            Vec3 portal;
            if (index < 0 || !getEdgeMidPoint(navMesh, startRef, neighbourRef, portal)) continue;
            const double cost =
                field.costs[size_t(index)] + field.filter.getCost(portal, field.exits[size_t(index)], navMesh, startRef,
                                                                  neighbourRef, field.nextRefs[size_t(index)]);
            if (cost < bestCost) {
                bestCost = cost;
                bestRef = neighbourRef;
            }
        }
        if (bestRef == INVALID_NODE_REF) return false;
        out.push_back(startRef);
        nodeRef = bestRef;
    }

    const size_t maxLength = out.size() + field.reachable.size();
    while (true) {
        const int64_t index = reachableIndex(field, nodeRef);
        // a route visits each reachable node at most once
        if (index < 0 || out.size() >= maxLength) {
            out.clear();
            return false;
        }
        out.push_back(nodeRef);
        if (nodeRef == field.targetRef) return true;
        nodeRef = field.nextRefs[size_t(index)];
    }
}

} // namespace navcat
