#ifndef CUSTOMER_H
#define CUSTOMER_H

#include <string>

#include "../core/Point3D.h"

struct Customer {

	int id = -1;
	std::string name;
	Point3D location;

};

#endif // !CUSTOMER_H
