#ifndef WEIGHTEDDIJKSTRA_H
#define WEIGHTEDDIJKSTRA_H

#include "Graph3D.h"
#include "Route.h"
#include "RoutingCost.h"


class WeightedDijkstra {

public:
	static Route findPath(const Graph3D& graph, int start, int goal, const RoutingCost& routingCost);

};

#endif //WEIGHTEDDIJKSTRA_H