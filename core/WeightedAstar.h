#ifndef WEIGHTEDASTAR_H
#define WEIGHTEDASTAR_H

#include "Graph3D.h"
#include "Route.h"
#include "RoutingCost.h"

class WeightedAStar {

public:
	static Route findPath(const Graph3D& graph, int star, int goal, const RoutingCost& routingCost);

};

#endif //WEIGHTEDASTAR_H