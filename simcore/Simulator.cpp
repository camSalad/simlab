
#include <cmath>
#include <iostream>
#include <unistd.h>

#include "Simulator.h"

using namespace std;

/*-----------------------------------------------------------------------------*/
// Constructors
Simulator::Simulator() {
  _runState = STOP;
  _airCraftState = {.speed = 0, .heading_rad = 0, .climb_rate = 0};
}

Simulator::Simulator(Mission *mission) {
  AircraftState test = {.speed = 0, .heading_rad = 0, .climb_rate = 0};
  _runState = STOP;
  _mission = mission;
  _airCraftState = _mission->initial_state; // some trouble here
}

// Methods

/// Call to start the simulation
/// will eventuajlly take in a scenario object
/// that will represent the initial state of the
/// sim before starting
bool Simulator::Simulate() {
  _runState = RUN;

  Coord3D currentWaypoint = {.x = 20000, .y = 20000, .z = 30000};

  // Main simulation loop with a
  // fixed time step of 20 ms
  while (_runState == RUN) {

    Guidance guidance = Guide(currentWaypoint);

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
Guidance Simulator::Guide(Coord3D target) { 
  Guidance resultant_guidance = {.target_speed = 200, .target_heading_rad = 0, .target_climb_rate = 0};

  // for adjusting heading to target point
  //
  // first calc difference between x and y of position and target
  // this will determine the quadrant the target lies in relative to the
  // aircraft
  //
  // to determine quadrants:
  //
  // targetx > posx && targety > posy -> quad 1
  //
  // targetx > posx && targety < posy -> quad 2
  //
  // targetx < posx && targety < posy -> quad 3
  //
  // targetx < posx && targety > posy -> quad 4

  uint quadrant = 0;

  // Northeast
  if (target.x >= _airCraftState.position.x && target.y >= _airCraftState.position.y)
  {
    resultant_guidance.target_heading_rad = 1.0 / tan(_airCraftState.position.x - target.x / _airCraftState.position.y - target.y);
  }
  //Southeast
  else if (target.x > _airCraftState.position.x && target.y < _airCraftState.position.y)
  {
    quadrant = 1;
    resultant_guidance.target_heading_rad = (1.0 / tan(_airCraftState.position.x - target.x / _airCraftState.position.y - target.y)) + (90 * quadrant);
  }
  // Southwest
  else if ((target.x <= _airCraftState.position.x && target.y <= _airCraftState.position.y))
  {
    quadrant = 2;
    resultant_guidance.target_heading_rad = (1.0 / tan(_airCraftState.position.y -target.y / _airCraftState.position.x - target.x)) + (90 * quadrant);
  }
  // Northwest
  else if( target.x < _airCraftState.position.x &&  target.y > _airCraftState.position.y)
  {
    quadrant = 3;
    resultant_guidance.target_heading_rad = (1.0 / tan(_airCraftState.position.y -target.y / _airCraftState.position.x - target.x)) + (90 * quadrant);
  }


  // for points in q1/q3 the formula for heading = inverse tangent (posx -
  // targetx / posy - targety)
  //
  // for points in q2/q4 the formula for heading = inverse tangent (poxy -
  // targety / posx - targetx)


  // as a test hard code the guidance

  return resultant_guidance;
}

AircraftState Simulator::Dynamics(AircraftState curr_state, Guidance guidance) {

  AircraftState new_state;

  /*=====================Calculate Dynamics For Speed=======================*/

  double max_acceleration = 5.6;
  double acceleration_gain_rate = 1.2;

  // check that we are not already at the speed that we want
  // added if-else if block so that we try and calculate a change in speed
  //  if we are already at our desired speed. This covers and edge case
  //  when first starting the simulation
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
  } else if (curr_state.speed > guidance.target_speed) {

    double error_speed = abs(guidance.target_speed - curr_state.speed);

    // clamp this to max_acceleration
    double acceleration_rate =
        error_speed * acceleration_gain_rate > max_acceleration
            ? max_acceleration
            : error_speed * acceleration_gain_rate;

    new_state.speed = curr_state.speed - acceleration_rate * TIME_STEP;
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
  } else if (curr_state.climb_rate > guidance.target_climb_rate) {
    double error_climb_rate =
        abs(guidance.target_climb_rate - curr_state.climb_rate);

    // clamp this to max_acceleration
    double vertical_acceleration =
        error_climb_rate * vertical_gain_rate > max_vertical_acceleration
            ? max_vertical_acceleration
            : error_climb_rate * vertical_gain_rate;

    new_state.climb_rate =
        curr_state.climb_rate - vertical_acceleration * TIME_STEP;
  }

  /*===================Dynamics For Turn Rate===================*/

  double normalized_current_heading = curr_state.heading_rad;
  double normalized_target_heading = guidance.target_heading_rad;

  // check if need to normalized the angles so that they are within
  // 180 degrees of each other
  if (abs(guidance.target_heading_rad - curr_state.heading_rad) > 180) {
    normalized_current_heading = curr_state.heading_rad + 180 > 360
                                     ? curr_state.heading_rad - 180
                                     : curr_state.heading_rad + 180;

    normalized_target_heading = guidance.target_heading_rad + 180 > 360
                                    ? guidance.target_heading_rad - 180
                                    : guidance.target_heading_rad + 180;
  }

  // measured in degrees per second
  double max_rotation_rate = 5;
  double rotation_gain_rate = 1.2;

  // right hand turn
  if (normalized_target_heading > normalized_current_heading) {

    double error_rotation_rate =
        normalized_target_heading - normalized_current_heading;

    // clamp this to max_rotation_rate
    double rotation_rate =
        error_rotation_rate * rotation_gain_rate > max_rotation_rate
            ? max_rotation_rate
            : error_rotation_rate * rotation_gain_rate;

    new_state.heading_rad = curr_state.heading_rad + rotation_rate * TIME_STEP;

    // on right hand turns if we are going over 360 degrees subtract by 360
    // to stay in the range of 0-360
    if (new_state.heading_rad > 360) {
      new_state.heading_rad -= 360;
    }
  }

  // left hand turn
  if (normalized_target_heading < normalized_current_heading) {
    double error_rotation_rate =
        abs(normalized_target_heading - normalized_current_heading);

    // clamp this to max_rotation_rate
    double rotation_rate =
        error_rotation_rate * rotation_gain_rate > max_rotation_rate
            ? max_rotation_rate
            : error_rotation_rate * rotation_gain_rate;

    // on left hand turns add (+)360 if the heading goes negative
    new_state.heading_rad = curr_state.heading_rad - rotation_rate * TIME_STEP;

    if (new_state.heading_rad < 0) {
      new_state.heading_rad += 360;
    }
  }

  return new_state;
}

void Simulator::Report(AircraftState state) {
  cout << "State Report: " << endl;

  cout << "Speed(m/s): " << state.speed << endl;
  cout << "Heading(rad): " << state.heading_rad << endl;
  cout << "Climb_Rate(m/s): " << state.climb_rate << endl << endl;
}
