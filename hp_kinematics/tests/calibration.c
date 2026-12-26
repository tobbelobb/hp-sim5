#include "calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void check_force(void)
{
    hp_edge_search a, b;
    const hp_edge_config cfg = {1, 16, 2, .5, .5, 1.5, 5};
    assert(hp_edge_start(&a, cfg) == HP_EDGE_TRIAL && a.request_n == 1);
    assert(hp_edge_start(&b, cfg) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&a, 100, 1, 0) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&a, 200, 1, 0) == HP_EDGE_TRIAL);
    assert(a.has_slope && a.peak_deg_per_n == 100);
    assert(hp_edge_update(&a, 200.3, 1, 0) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&b, 10, 1, 1.5) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&a, 200.1, 1, 0) == HP_EDGE_FOUND);
    assert(a.edge.force_n == 2 && a.edge.travel_deg == 200);
    assert(a.trials == 4 && a.max_travel_deg == 200.3);
    assert(hp_edge_update(&a, NAN, 0, 3) == HP_EDGE_FOUND && a.trials == 4);
    assert(hp_edge_update(&b, 20, 1, -1.51) == HP_EDGE_SLIP);
    assert(b.edge.force_n == 1 && b.trials == 2);

    hp_edge_config short_search = cfg;
    short_search.cap_n = 1.4;
    assert(hp_edge_start(&a, short_search) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&a, 0, 0, 0) == HP_EDGE_TRIAL && a.request_n == 1.4);
    assert(hp_edge_update(&a, 10, 1, 0) == HP_EDGE_LIMIT);
    assert(a.edge.force_n == 0);
    short_search.cap_n = 0;
    assert(hp_edge_start(&a, short_search) == HP_EDGE_INVALID);
    assert(hp_edge_start(&a, cfg) == HP_EDGE_TRIAL);
    assert(hp_edge_update(&a, NAN, 1, 0) == HP_EDGE_BAD_READING);
    assert(hp_edge_start(&a, cfg) == HP_EDGE_TRIAL);
    assert(hp_edge_cancel(&a) == HP_EDGE_CANCELLED);
    assert(hp_edge_update(&a, 1, 1, 0) == HP_EDGE_CANCELLED && a.trials == 0);
}

static hp_probe_reading reading(double drive, double sensor)
{
    const hp_probe_reading r = {drive, sensor, .01, .01};
    return r;
}

static void check_probe(void)
{
    hp_spool_probe p;
    hp_probe_config cfg = {100, 120, 50, .5, .01, 0};
    const hp_probe_reading base = reading(200, 300);
    assert(hp_probe_start(&p, cfg, NULL) == HP_PROBE_BASE && p.target_mm == 100);
    assert(hp_probe_update(&p, base) == HP_PROBE_AWAY && p.target_mm == 120);
    assert(hp_probe_update(&p, reading(240, 280)) == HP_PROBE_RETURN && p.target_mm == 100);
    assert(hp_probe_update(&p, base) == HP_PROBE_TOWARD && p.target_mm == 50);
    assert(hp_probe_update(&p, reading(100, 310)) == HP_PROBE_RESTORE && p.target_mm == 100);
    assert(hp_probe_update(&p, base) == HP_PROBE_ACCEPT);
    assert(!hp_probe_pending(&p) && p.outward_deg == -20 && p.inward_deg == 10);
    assert(hp_probe_update(&p, reading(1, 1)) == HP_PROBE_ACCEPT);

    assert(hp_probe_start(&p, cfg, &base) == HP_PROBE_AWAY);
    assert(hp_probe_update(&p, reading(240, 280)) == HP_PROBE_RETURN);
    assert(hp_probe_update(&p, reading(201, 300)) == HP_PROBE_DRIVE_LOST);
    assert(hp_probe_start(&p, cfg, &base) == HP_PROBE_AWAY);
    assert(hp_probe_update(&p, reading(240, 280)) == HP_PROBE_RETURN);
    assert(hp_probe_update(&p, reading(200, 301)) == HP_PROBE_HYSTERESIS);
    assert(hp_probe_start(&p, cfg, &base) == HP_PROBE_AWAY);
    assert(hp_probe_update(&p, reading(240, 300.01)) == HP_PROBE_RETURN);
    assert(hp_probe_update(&p, base) == HP_PROBE_UNRESOLVED);
    assert(hp_probe_start(&p, cfg, &base) == HP_PROBE_AWAY);
    assert(hp_probe_cancel(&p) == HP_PROBE_CANCELLED);
    assert(hp_probe_update(&p, base) == HP_PROBE_CANCELLED);
    cfg.toward_mm = 130;
    assert(hp_probe_start(&p, cfg, NULL) == HP_PROBE_INVALID);
    assert(!hp_probe_pending(&p));
}

int main(void)
{
    check_force();
    check_probe();
    printf("force search %zu bytes, spool probe %zu bytes\n",
           sizeof(hp_edge_search), sizeof(hp_spool_probe));
    return 0;
}
