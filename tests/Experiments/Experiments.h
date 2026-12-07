#ifndef EXPERIMENTS_H
#define EXPERIMENTS_H

#include <cmath>
#include <iostream>

#include "../../core/Graph3D.h"
#include "../../core/Astar.h"
#include "../../core/DroneParameters.h"
#include "../../core/Environment.h"
#include "../../core/FlightModel.h"
#include "../../core/RouteEvaluator.h"
#include "../../core/OptimizationCriterion.h"
#include "../../core/RoutingCost.h"
#include "../../core/WeightedDijkstra.h"
#include "../../core/WeightedAstar.h"
#include "../../domain/Drone.h"
#include "../../domain/Restaurant.h"
#include "../../domain/Order.h"
#include "../../domain/DeliveryMission.h"
#include "../../domain/MissionPlanner.h"

#include <chrono>

class Experiments {

public:


	void runRoutingExperiment();
	void runRoutingExperiment2();
	void runMissionExperement();


};

#endif // !EXPERIMENTS_H


