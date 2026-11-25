#ifndef VECTOR3D_H
#define VECTOR3D_H

#include <cmath>


//“рехмерный вектор дл€ ветра и скорости

struct Vector3D {

	double x = 0.0;
	double y = 0.0;
	double z = 0.0;

	// ƒлина вектора

	double lenght() const {

		return std::sqrt(x * x + y * y + z * z);

	}

	// —кал€рное произведение (пригод€итс€ дл€ определени€
	//							насколько ветер направлен вдоль маршрута)

	double dot(const Vector3D& other) const {

		return x * other.x + y * other.y + z * other.z;

	}

};

#endif //VECTOR3D_H

