#ifndef MISSIONPLANNER_H
#define MISSIONPLANNER_H

#include "Customer.h"
#include "Order.h"
#include "Restaurant.h"
#include "Drone.h"
#include "DeliveryMission.h"

#include "../core/Graph3D.h"
#include "../core/Environment.h"
#include "../core/RoutingCost.h"

class MissionPlanner {

public:

	static DeliveryMission plan(

		const Graph3D& graph,
		const Environment& environment,
		const Drone& drone,
		const Customer& customer,
		const Restaurant& restaurant,
		const Order& order,
		OptimizationCriterion criterion

	);

	
};


#endif // !MISSIONPLANNER_H
