#ifndef ROUTEMETRICS_H
#define ROUTEMETRICS_H

struct RouteMetrics {

	double distanceMeters = 0.0;
	double timeSeconds = 0.0;
	double energyWh = 0.0;

	bool feasible = false;
	bool batteryEnough = false;

};

#endif //ROUTEMETRICS_H

