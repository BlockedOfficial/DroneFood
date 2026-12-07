#ifndef RESTAURANT_H
#define RESTAURANT_H

#include <string>

#include "../core/Point3D.h"

struct Restaurant {

	int id = -1;					//индификатор реста
	std::string name;				//назание реста
	Point3D location;				//местоположение реста

};

#endif // RESTAURANT_H
