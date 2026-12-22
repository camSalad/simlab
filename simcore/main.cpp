#include <iostream>
#include <math.h>
#include <string>
#include <unistd.h>
#include <vector>

using namespace std;

typedef struct {
  double x;
  double y;
  double z;
} Coord3d;

// can be things like planes
// or target destinations
// not convinced that the destination/ target
// should be a entit
// TODO: could be just a struct
class Entity {
  long _id;
  string _type;
  Coord3d _start;
  double _speed_mps;
  vector<Coord3d> waypoints;
};

// TODO: could potentially just be a struct
class Scenario {
  string _name;            // name of the scenario
  double _duration_s;      // duration of the scenario
  vector<Entity> entities; //
};

// point mass aircraft simulation using simple kinematic
class Simulator {
private:
  // Class Structs

  struct AircraftState {
    double speed;
    double heading_rad;
    double climb_rate;
  };

  struct Guidance {
    double target_speed;
    double target_heading_rad;
    double target_climb_rate;
  };

  enum SIM_STATE { RUN, STOP, IDLE };

  // for comparing equality oon double calculations
  // may need tuning later
  const double EPSILON = 0.0001;
  const double TIME_STEP = 0.02;

  // instance variables
  int _runState;
  AircraftState _airCraftState;

  /*-----------------------------------------------------------------------------*/
public:
  // Constructors
  Simulator() {
    _runState = RUN;
    _airCraftState = {.speed = 0, .heading_rad = 0, .climb_rate = 0};
  }

  // Methods

  /// Call to starte the simulation
  /// will eventaully take in a scenario object
  /// that will represent the initial state of the
  /// sim before starting
  bool Simulate() {

    // Main simulation loop with a
    // fixed time step of 20 ms
    while (_runState == RUN) {

      Guidance guidance = Guide();

      AircraftState new_state = Dynamics(_airCraftState, guidance);

      _airCraftState = new_state;

      Report(_airCraftState);

      // time step = 20 ms
      usleep(20000);
    }

    return true;
  }

  // Given the scenario and the target waypoints
  // build a guidance object that directs the model
  // on what to do.
  Guidance Guide() {
    Guidance resultant_guidance;

    // at some point guidance will have to calculate the heading between the
    // current point and the target point and give guidance based on that.

    // as a test hard code the guidance
    resultant_guidance = {
        .target_speed = 200, .target_heading_rad = 90, .target_climb_rate = 20};

    return resultant_guidance;
  }

  AircraftState Dynamics(AircraftState curr_state, Guidance guidance) {

    AircraftState new_state;

    /*=====================Calculate Dynamics For Speed=======================*/

    double max_acceleration = 5.6;
    double acceleration_gain_rate = 1.2;

    // check that we are not already at the speed that we want
    if (abs(curr_state.speed - guidance.target_speed) < EPSILON) {
      new_state.speed = curr_state.speed;
    }

    // if we arent at the target speed set by guidance: keep increasing speed
    else if (curr_state.speed < guidance.target_speed) {

      // assuming we are only gaining speed
      double error_speed = abs(guidance.target_speed - curr_state.speed);

      // clamp this to max_acceleration
      double acceleration_rate =
          error_speed * acceleration_gain_rate > max_acceleration
              ? max_acceleration
              : error_speed * acceleration_gain_rate;

      new_state.speed = curr_state.speed + acceleration_rate * TIME_STEP;
    }

    /*===================Dynamics For Climb Rate=================*/
    double max_vertical_acceleration = 5;
    double vertical_gain_rate = 1.2;

    // check that we are not already at the speed that we want
    if (abs(curr_state.climb_rate - guidance.target_climb_rate) < EPSILON) {
      new_state.climb_rate = curr_state.climb_rate;
    }

    // if we arent at the target climb rate set by guidance: keep increasing
    // climb_rate
    if (curr_state.climb_rate < guidance.target_climb_rate) {

      double error_climb_rate =
          abs(guidance.target_climb_rate - curr_state.climb_rate);

      // clamp this to max_acceleration
      double vertical_acceleration =
          error_climb_rate * vertical_gain_rate > max_vertical_acceleration
              ? max_vertical_acceleration
              : error_climb_rate * vertical_gain_rate;

      new_state.climb_rate =
          curr_state.climb_rate + vertical_acceleration * TIME_STEP;
    }

    /*===================Dynamics For Turn Rate===================*/

    // measured in degrees per second
    double max_rotation_rate = 5;

    double rotation_gain_rate = 1.2;

    if (abs(curr_state.heading_rad - guidance.target_heading_rad) < EPSILON) {
      new_state.heading_rad = curr_state.heading_rad;
    }

    // if we arent at the target heading set by guidance keep turning
    if (curr_state.climb_rate < guidance.target_climb_rate) {

      double error_rotation_rate =
          abs(guidance.target_heading_rad - curr_state.heading_rad);

      // clamp this to max_acceleration
      double rotation_rate =
          error_rotation_rate * rotation_gain_rate > max_rotation_rate
              ? max_rotation_rate
              : error_rotation_rate * rotation_gain_rate;

      new_state.heading_rad =
          curr_state.heading_rad + rotation_rate * TIME_STEP;
    }

    return new_state;
  }

  void Report(AircraftState state) {
    cout << "State Report: " << endl;

    cout << "Speed(m/s): " << state.speed << endl;
    cout << "Heading(rad): " << state.heading_rad << endl;
    cout << "Climb_Rate(m/s): " << state.climb_rate << endl << endl;
  }
};

int main(int argc, char *argv[]) {
  Simulator sim;
  sim.Simulate();
  // want to load in a scenario file
  // parse it into a 'Scenario' object

  // then call something like simulate(scenario)

  return 0;
}
