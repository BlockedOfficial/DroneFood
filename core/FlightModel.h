#ifndef FLIGHTMODEL_H
#define FLIGHTMODEL_H

#include "Point3D.h"
#include "DroneParameters.h"
#include "Environment.h"
#include "FlightSegment.h"

class FlightModel {

public:

	FlightModel(const DroneParameters& drone, const Environment& environment, double payloadKG = 0.0);
	FlightSegment calculateSegment(const Point3D& from, const Point3D& to) const;
	double availableEnergyWh() const;
	double cellSizeMeters() const;
	double maxGroundSpeed() const;
	double minPower() const;

private:

	DroneParameters m_drone;
	Environment m_environment;
	double m_payloadKG;


};


#endif //FLIGHTMODEL_H

