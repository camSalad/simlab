#ifndef SIMULATOR_H
#define SIMULATOR_H

#include "Structures.h"

class Simulator {
private:
  // Types

  enum SIM_STATE { RUN, STOP, IDLE };

  // Instance Variables
  int _runState;
  AircraftState _airCraftState;
  Mission *_mission;

public:
  // Constants
  // for comparing equality on double calculations
  // may need tuning later
  const double EPSILON = 0.0001;
  const double TIME_STEP = 0.02;

  // Constructor
  Simulator();

  Simulator(Mission *);

  // Methods

  bool Simulate();

  AircraftState Dynamics(AircraftState curr_state, Guidance guidance);

  // Given the scenario and the target waypoints
  // build a guidance object that directs the model
  // on what to do.
  Guidance Guide(Coord3D target);

  void Report(AircraftState state);
};

#endif
