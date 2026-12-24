#include "/home/torbjorn/repos/hp-sim5/flex-compensation-dev/hangprinter-flex-compensation/spool_history.h"
#include <stdlib.h>
void *mk(double omr_init) { hp_spool_axis_state *s = calloc(1, sizeof *s); hp_spool_axis_init(s, omr_init, 1); return s; }
double commit_rest(void *s, double t, double omr) { return hp_spool_commit_rest(s, t, omr); }
double commit_enc(void *s, double t, double omr) { return hp_spool_commit_enc(s, t, omr); }
double rest(void *s) { return ((hp_spool_axis_state*)s)->rest_mm; }
double enc(void *s) { return ((hp_spool_axis_state*)s)->enc_mm; }
int count(void *s) { return ((hp_spool_axis_state*)s)->count; }
