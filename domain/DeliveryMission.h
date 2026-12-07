#ifndef DELIVERYMISSION_H
#define DELIVERYMISSION_H

#include <string>
#include <vector>

#include "MissionLeg.h"

struct DeliveryMission {

	int idDrone = -1;
	int idOrder = -1;

	std::vector<MissionLeg> legs;

	double totalDistanceMeters = 0.0;
	double totalTimeSeconds = 0.0;
	double totalEnergyWh = 0.0;
	double remainingBatteryWh = 0.0;
	bool feasible = false;
	std::string failureReason;

};

#endif // !DELIVERYMISSION_H
