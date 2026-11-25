#ifndef FLIGHTSEGMENT_H
#define FLIGHTSEGMENT_H

// Сегмент полета

struct FlightSegment {

	double distanceMeters = 0.0;		// дистанция
	double timeSeconds = 0.0;			// время	
	double energyWh = 0.0;				// энергия
	double groundSpeed = 0.0;			// скорость относительно поверхности
	bool feasible = false;				// возможно ли при выполнить переход при заданной скорости относительно воздуха и ветре

	//При сильном ветре дрон счиатется дееспособным

};

#endif //FLIGHTSEGMENT_H

