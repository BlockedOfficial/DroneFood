#ifndef MISSIONLEG_H
#define MISSIONLEG_H

#include "../core/Point3D.h"
#include "../core/Route.h"
#include "../core/RouteMetrics.h"

enum class MissionLegType {

	toRestaurant,
	toCustomer,
	toBase

};

struct MissionLeg{

	MissionLegType type = MissionLegType::toRestaurant;
	
	Point3D from;
	Point3D to;
	
	double payloadKG = 0.0;

	Route route;
	RouteMetrics metrics;

};


#endif // !MISSIONLEG_H
