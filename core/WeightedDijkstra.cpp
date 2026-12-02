
#include "WeightedDijkstra.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

Route WeightedDijkstra::findPath(
    const Graph3D& graph,
    int start,
    int goal,
    const RoutingCost& routingCost
)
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

    const double INF =
        std::numeric_limits<double>::infinity();

    std::vector<double> distance(count, INF);
    std::vector<int> previous(count, -1);

    using QueueItem = std::pair<double, int>;

    std::priority_queue<
        QueueItem,
        std::vector<QueueItem>,
        std::greater<QueueItem>
    > queue;

    distance[start] = 0.0;

    queue.push({ 0.0, start });

    while (!queue.empty()) {

        auto [currentDistance, current] = queue.top();
        queue.pop();

        if (currentDistance > distance[current]) {
            continue;
        }

        ++result.expandedNodes;

        if (current == goal) {
            break;
        }

        const Point3D from =
            graph.fromIndex(current);

        for (const Edge& edge :
            graph.getNeighbors(current)) {

            const int neighbor = edge.to;

            const Point3D to =
                graph.fromIndex(neighbor);

            const double cost =
                routingCost.edgeCost(from, to);

            if (!std::isfinite(cost)) {
                continue;
            }

            const double newDistance =
                distance[current] + cost;

            if (newDistance < distance[neighbor]) {

                distance[neighbor] = newDistance;
                previous[neighbor] = current;

                queue.push({
                    newDistance,
                    neighbor
                    });
            }
        }
    }

    if (distance[goal] == INF) {
        return result;
    }

    result.found = true;
    result.cost = distance[goal];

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
