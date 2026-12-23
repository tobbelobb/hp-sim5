#include "/home/torbjorn/repos/hp-sim5/RRF/ReprapFirmware/src/Movement/Kinematics/SwivelPulley.h"
double swivel_length(const double *entry, const double *axis, double r, const double *p, double *exit) { return hp_swivel_length(entry, axis, r, p, exit); }
double swivel_turn(const double *entry, const double *axis, double r, const double *p, const double *exit, double *n) { return hp_swivel_turn(entry, axis, r, p, exit, n); }
