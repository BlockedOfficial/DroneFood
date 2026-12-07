#ifndef DRONEPARAMETERS_H
#define DRONEPARAMETERS_H

struct DroneParameters {

	double airspeed = 10.0;					//скорость относительно воздуха
	double cruisePower = 200.0;				//базовая мощность
	double climbExtraPower = 100.0;			//доп мощность при подъеме
	double batteryCapacityWh = 200.0;		//емкость аккум


	double batteryReserve = 0.2;			//доля энергии, которую нельзя тратить на маршрут

				//  Eдоступная = batteryCapacityWh(1-0,2) = 200 * 0,8 = 160 Вт*ч

	double maxPayloadKG = 3.0;
	double payloadPowerPerKG = 50.0;

};

#endif //DRONEPARAMETERS_H

