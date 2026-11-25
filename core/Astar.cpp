#include <vector>
#include <algorithm>
#include <limits>
#include <cmath>
#include <functional>
#include <queue>
#include <utility>

#include "Astar.h"

double AStar::heuristic(const Point3D& current, const Point3D& goal) {

	// Используем эвклидово расстояние

	const double dx = static_cast<double>(goal.x - current.x);
	const double dy = static_cast<double>(goal.y - current.y);
	const double dz = static_cast<double>(goal.z - current.z);

	return std::sqrt(dx * dx + dy * dy + dz * dz);

}

Route AStar::findPath(const Graph3D& graph, int start, int goal) {

	Route result;

	const int count = graph.vertexCount();

	if (start < 0 || start >= count || goal < 0 || goal >= count) {

		return result;
	}

	if (graph.isBlocked(graph.fromIndex(start)) || graph.isBlocked(graph.fromIndex(start))) {

		return result;

	}

	constexpr double INF = std::numeric_limits<double>::infinity();

	std::vector<double> gScore(count, INF);
	std::vector<int> previous(count, -1);

	using QueueItem = std::pair<double, int>;

	std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;

	const Point3D goalPoint = graph.fromIndex(goal);
	
	gScore[start] = 0.0;

	queue.push({ heuristic(graph.fromIndex(start), goalPoint), start });

	while (!queue.empty()) {

		auto [currentF, current] = queue.top();
		queue.pop();

		const double expectedF = gScore[current] + heuristic(graph.fromIndex(current), goalPoint);

		if (currentF > expectedF) {

			continue;

		}

		++result.expandedNodes;

		if (current == goal) {

			break;

		}

		for (const Edge& edge : graph.getNeighbors(current)) {

			const int neighbor = edge.to;

			const double tentativeG = gScore[current] + edge.cost;

			if (tentativeG < gScore[neighbor]) {

				gScore[neighbor] = tentativeG;
				previous[neighbor] = current;

				const double fScore = tentativeG + heuristic(graph.fromIndex(neighbor), goalPoint);

				queue.push({ fScore, neighbor });

			}

		}

	}

	if (gScore[goal] == INF) {

		return result;

	}

	result.found = true;
	result.cost = gScore[goal];

	for (int current = goal; current != -1; current = previous[current]) {

		result.vertices.push_back(current);

	}
	
	std::reverse(result.vertices.begin(), result.vertices.end());

	return result;

}