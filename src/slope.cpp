#include "slope.h"  

void rls_init(RollingLS *r)
{
    r->head = 0;
    r->count = 0;
    r->sum_y = 0.0;
    r->sum_y2 = 0.0;  //y^2
    r->sum_xy = 0.0;
}

// push new sample
void rls_push(RollingLS *r, double y_new)
{
         if (r->count < N) {
         // Not full yet - simple append
         int idx = r->count;
         r->buf[idx] = y_new;
         r->sum_y += y_new;
         r->sum_xy += idx * y_new;
         r->count++;
     } else {
         // Full - replace oldest         
        double y_old = r->buf[r->head];
        double old_sum_y = r->sum_y;

        r->sum_xy = r->sum_xy
                - (old_sum_y - y_old)
                + (N - 1) * y_new;

        r->sum_y = old_sum_y - y_old + y_new;

        r->buf[r->head] = y_new;
        r->head = (r->head + 1) % N;

     }
}

// get least squares slope
bool rls_slope(RollingLS *r, double *slope_out)
{
         if (r->count < N) return false;

     // Pre-computed constants for N
     static const float sum_x = (N - 1.0f) * N / 2.0f;
     static const float sum_x2 = (N - 1.0f) * N * (2.0f * N - 1.0f) / 6.0f;

     float denom = N * sum_x2 - sum_x * sum_x;
     if (fabsf(denom) < 1e-12f) return false;

     // Slope = (N*sum_xy - sum_x*sum_y) / (N*sum_x2 - sum_x*sum_x)
     *slope_out = (N * r->sum_xy - sum_x * r->sum_y) / denom;
     return true;

}

float rls_mean(RollingLS *r)
{
     if (r->count == 0) return 0.0f;
     return r->sum_y / r->count;
}


bool rls_variance(RollingLS *r, double *var_out)
{
    if (r->count < N) return false;

    double mean = r->sum_y / N;
    *var_out = (r->sum_y2 / N) - (mean * mean);

    return true;
}
