#ifndef DRONESTATUS_H
#define DRONESTATUS_H

enum class DroneStatus {

	Idle,
	FlyingToRestaurant,
	WaitingForPickup,
	FlyingToCustomer,
	Delivering,
	ReturningToBase,
	Charging,
	Unavailable,
	Reserved

};

#endif // !DRONESTATUS_H
