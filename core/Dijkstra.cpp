#include "Dijkstra.h"
#include "Graph3D.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

Route Dijkstra::findPath(const Graph3D& graph, int start, int goal) {

	Route result;

	const int count = graph.vertexCount();

	//ѕроверка на то что точки старта и финиша наход€тс€ в пределах графа
	if (start < 0 || start >= count || goal < 0 || goal >= count) {

		return result;

	}

	

	//ѕроверка что точки старта и финиша не в запретной зоне
	if (graph.isBlocked(graph.fromIndex(start)) || graph.isBlocked(graph.fromIndex(goal))) {

		return result;

	}

	constexpr double INF = std::numeric_limits<double>::infinity();

	std::vector<double> distance(count, INF);
	std::vector<int> previous(count, -1);

	using QueueItem = std::pair<double, int>;

	std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;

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

		for (const Edge& edge : graph.getNeighbors(current)) {

			const int neighbor = edge.to;

			double newDistance = distance[current] + edge.cost;

			if (newDistance < distance[neighbor]) {

				distance[neighbor] = newDistance;
				previous[neighbor] = current;

				queue.push({ newDistance, neighbor });

			}
		}
	}

	if (distance[goal] == INF) {

		return result;

	}

	result.found = true;
	result.cost = distance[goal];

	for (int current = goal; current != -1; current = previous[current]) {

		result.vertices.push_back(current);

	}

	std::reverse(result.vertices.begin(), result.vertices.end());

	return result;
}