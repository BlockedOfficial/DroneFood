#ifndef DRONE_H
#define DRONE_H

#include "DroneStatus.h"

#include "../core/Point3D.h"
#include "../core/DroneParameters.h"

#include <string>

struct Drone {

    int id = -1;									//����������� �����
    double batteryWh = 200.0;						//��� ������� �����

    std::string name;								//������������ �����

    Point3D position;								//������� �������
    Point3D basePosition;							//���������� ����

    DroneParameters parameters;						//���������� ���-�� �����
    DroneStatus status = DroneStatus::Idle;			//������� �������� �����


    //�����
    double batteryPercent() const {

        if (parameters.batteryCapacityWh <= 0.0) {

            return 0.0;

        }
        return batteryWh / parameters.batteryCapacityWh * 100;

    }

    //��������� �������
    double availableEnergyWh() const {

        const double reserveWh = parameters.batteryCapacityWh * parameters.batteryReserve;

        if (batteryWh <= reserveWh) {
            return 0.0;
        }

        return batteryWh - reserveWh;

    }

    bool isAvailable() const {

        return status == DroneStatus::Idle && availableEnergyWh() > 0.0;

    }
};

#endif // !DRONE_H
