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
  enum SIM_STATE { RUN, STOP, IDLE };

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

  int _runState;
  AircraftState _airCraftState;

  /*-----------------------------------------------------------------------------*/
public:
  Simulator() {
    _runState = RUN;
    _airCraftState = {.speed = 200, .heading_rad = 0, .climb_rate = 0};
  }

  bool Simulate() {

    // fixed time step of 20 ms
    while (_runState == RUN) {
      Guidance guidance = Guide();

      AircraftState new_state = Dynamics(_airCraftState, guidance);

      _airCraftState = new_state;

      Report(_airCraftState);

      if (_airCraftState.speed == guidance.target_speed) {
        _runState = STOP;
      }

      // time step = 20 ms
      usleep(20000);
    }

    return true;
  }

  Guidance Guide() {
    Guidance resultant_guidance;

    // at some point guidance will have to calculate the heading between the
    // current point and the target point and give guidance based on that.

    // as a test hard code the guidance
    resultant_guidance = {
        .target_speed = 250, .target_heading_rad = 0, .target_climb_rate = 0};

    return resultant_guidance;
  }

  AircraftState Dynamics(AircraftState curr_state, Guidance guidance) {
    // set the limits at which things can change
    double max_climb_rate = 5;
    double max_turn_rate = 5;
    double max_acceleration = 3;
    double gain_rate = 1.2;

    AircraftState new_state;

    // if we arent at the target speed set by guidance: keep increasing speed
    if (curr_state.speed < guidance.target_speed) {

      // assuming we are only gaining speed
      double error_speed = guidance.target_speed - curr_state.speed;
      if (error_speed < 0) {
        return curr_state;
      }

      // clamp this to max_acceleration
      double acceleration_rate = error_speed * gain_rate > max_acceleration
                                     ? max_acceleration
                                     : error_speed * gain_rate;

      new_state.speed = curr_state.speed + acceleration_rate;
    }

    // set the other properties
    new_state.climb_rate = curr_state.climb_rate;
    new_state.heading_rad = curr_state.heading_rad;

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
