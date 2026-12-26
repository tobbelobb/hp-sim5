// Host-only interface shared with CFFI. No exported firmware ABI is required.
typedef struct hp_host_homing hp_host_homing;
typedef struct {
    int status, error, ticks, touched;
    float force_n[8], pos_mm[3], tension_n[8], fit_rms_mm, spread;
} hp_host_report;

hp_host_homing *hp_host_homing_new(void);
void hp_host_homing_free(hp_host_homing *instance);
int hp_host_homing_start(hp_host_homing *instance, size_t count, const float *lines,
                         float weight_n, float min_n, float max_n, float reach_mm);
int hp_host_homing_tick(hp_host_homing *instance, size_t count, const float *turns,
                        uint32_t elapsed, hp_host_report *report);
float hp_host_turns_from_origin(float a, float b, float mm);

int hp_host_replay(size_t rows, size_t axes, size_t samples,
                   const double *lengths_mm, const double *rho, const double *rho_init,
                   const size_t *ends, const size_t *order, int unknown_start,
                   double *encoder_mm, double *material_mm, double *unknown_mm,
                   size_t *error_row, size_t *error_axis);
