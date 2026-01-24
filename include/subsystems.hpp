#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;


inline pros::Motor Intake1(16); // lower intake
inline pros::Motor Intake2(-10); // upper intake

inline pros::Distance DistanceSensor(1);

// Sensores
inline pros::Optical ColorSortSensor(9);
inline pros::Imu IMU(15);

// Salidas digitales
inline pros::ADIDigitalOut CenterGoal('H');
inline pros::ADIDigitalOut MatchLoad('D');
inline pros::ADIDigitalOut Descore('C');
// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');