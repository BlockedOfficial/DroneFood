#ifndef ROUTEEVALUATOR_H
#define ROUTEEVALUATOR_H

#include "Graph3D.h"
#include "Route.h"
#include "RouteMetrics.h"
#include "FlightModel.h"

class RouteEvaluator {

public:

	static RouteMetrics evaluate(const Graph3D& graph, const Route& route, const FlightModel& flightModel);

};

#endif //ROUTEEVALUATOR_H

