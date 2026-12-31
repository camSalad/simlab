#ifndef STRUCTURES_H
#define STRUCTURES_H

#include <string>
#include <vector>

struct Coord3D {
  double x;
  double y;
  double z;
};

struct AircraftState {
  double speed;
  double heading_rad;
  double climb_rate;
  Coord3D position;
};

struct Guidance {
  double target_speed;
  double target_heading_rad;
  double target_climb_rate;
  double speed_directive;
  double heading_directive;
  double climb_rate_directive;
};

struct Mission {
  std::string name;
  std::string aircraft_name;
  AircraftState initial_state;
  std::vector<Coord3D> waypoints;
};

#endif
