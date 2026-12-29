#include <string>
#include <unistd.h>
#include <vector>

#include "Simulator.h"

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

int main(int argc, char *argv[]) {

  // load file from command line

  Simulator sim;
  sim.Simulate();
  // want to load in a scenario file
  // parse it into a 'Scenario' object

  // then call something like simulate(scenario)

  return 0;
}
