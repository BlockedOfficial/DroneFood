#include "RouteEvaluator.h"

RouteMetrics RouteEvaluator::evaluate(const Graph3D& graph, const Route& route, const FlightModel& flightModel) {

	RouteMetrics metrics;

	if (!route.found || route.vertices.empty()) {

		return metrics;

	}

	for (std::size_t i = 1; i < route.vertices.size(); ++i) {

		const int fromIndex = route.vertices[i - 1];
		const int toIndex = route.vertices[i];

		const Point3D from = graph.fromIndex(fromIndex);
		const Point3D to = graph.fromIndex(toIndex);

		bool validEdge = false;

		for (const Edge& edge : graph.getNeighbors(fromIndex)) {

			if (edge.to == toIndex) {

				validEdge = true;
				break;

			}

		}
		if (!validEdge) {

			return metrics;

		}

		FlightSegment segment = flightModel.calculateSegment(from, to);

		if (!segment.feasible) {

			return metrics;

		}

		metrics.distanceMeters += segment.distanceMeters;
		metrics.timeSeconds += segment.timeSeconds;
		metrics.energyWh += segment.energyWh;

	}

	metrics.feasible = true;
	metrics.batteryEnough = metrics.energyWh <= flightModel.availableEnergyWh();

	return metrics;



}