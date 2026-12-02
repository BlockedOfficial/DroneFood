#ifndef ROUTINGCOST_H
#define ROUTINGCOST_H

#include "Point3D.h"
#include "FlightModel.h"
#include "OptimizationCriterion.h"

class RoutingCost {

public:

	RoutingCost(const FlightModel& flightModel, OptimizationCriterion criterion);

	double edgeCost(const Point3D& to, const Point3D& from) const;

	double heuristic(const Point3D& current, const Point3D& goal) const;

private:

	const FlightModel& m_flightModel;
	OptimizationCriterion m_criterion;
};

#endif //ROUTINGCOST_H