#ifndef ENVIRONMENT_H
#define ENVIRONMENT_H

#include "Vector3D.h"

// Структура окружающей среды
struct Environment{

	Vector3D wind{ 2.0,0.0,0.0 }; //ветер вдоль х 2 м/с

	double cellSizeMeters = 10.0; // замер р-ра ячеек

};

#endif //ENVIRONMENT_H

