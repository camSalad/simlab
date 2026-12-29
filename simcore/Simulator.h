#ifndef SIMULATOR_H
#define SIMULATOR_H

class Simulator {
private:
  // Types

  // may want to move these to private
  struct AircraftState {
    double speed;
    double heading_rad;
    double climb_rate;
  };

  struct Guidance {
    double target_speed;
    double target_heading_rad;
    double target_climb_rate;
    double speed_directive;
    double heading_directive;
    double climb_rate_directive;
  };

  enum SIM_STATE { RUN, STOP, IDLE };

  // instance variables
  int _runState;
  AircraftState _airCraftState;

public:
  // Constants
  // for comparing equality on double calculations
  // may need tuning later
  const double EPSILON = 0.0001;
  const double TIME_STEP = 0.02;

  // Constructor
  Simulator();

  // Simulator(Scenario);

  // Methods

  bool Simulate();

  AircraftState Dynamics(AircraftState curr_state, Guidance guidance);

  // Given the scenario and the target waypoints
  // build a guidance object that directs the model
  // on what to do.
  Guidance Guide();

  void Report(AircraftState state);
};

#endif
