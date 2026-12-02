
#include "WeightedAStar.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

Route WeightedAStar::findPath(const Graph3D& graph, int start, int goal, const RoutingCost& routingCost)
{
    Route result;

    const int count = graph.vertexCount();

    if (start < 0 || start >= count ||
        goal < 0 || goal >= count) {

        return result;

    }

    if (graph.isBlocked(graph.fromIndex(start)) ||
        graph.isBlocked(graph.fromIndex(goal))) {

        return result;

    }

    const double INF = std::numeric_limits<double>::infinity();

    std::vector<double> gScore(count, INF);
    std::vector<int> previous(count, -1);

    using QueueItem = std::pair<double, int>;

    std::priority_queue<QueueItem,std::vector<QueueItem>,std::greater<QueueItem>> queue;

    const Point3D goalPoint = graph.fromIndex(goal);

    gScore[start] = 0.0;

    queue.push({routingCost.heuristic(graph.fromIndex(start), goalPoint), start});

    while (!queue.empty()) {

        auto [currentF, current] = queue.top();
        queue.pop();

        const Point3D from =  graph.fromIndex(current);

        const double expectedF = gScore[current] + routingCost.heuristic(from, goalPoint);

        if (currentF > expectedF) {

            continue;

        }

        ++result.expandedNodes;

        if (current == goal) {

            break;

        }

        for (const Edge& edge : graph.getNeighbors(current)) {

            const int neighbor = edge.to;

            const Point3D to = graph.fromIndex(neighbor);

            const double cost = routingCost.edgeCost(from, to);

            if (!std::isfinite(cost)) {
                continue;
            }

            const double tentativeG = gScore[current] + cost;

            if (tentativeG < gScore[neighbor]) {

                gScore[neighbor] = tentativeG;
                previous[neighbor] = current;

                const double fScore = tentativeG + routingCost.heuristic(to, goalPoint);

                queue.push({fScore, neighbor});
            }
        }
    }

    if (gScore[goal] == INF) {

        return result;

    }

    result.found = true;
    result.cost = gScore[goal];

    for (int current = goal;
        current != -1;
        current = previous[current]) {

        result.vertices.push_back(current);

    }

    std::reverse(

        result.vertices.begin(),
        result.vertices.end()

    );

    return result;
}
