#ifndef SLOPE_H
#define SLOPE_H

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define N 10

typedef struct {
    double buf[N];
    int head;
    int count;
    double sum_y;
    double sum_y2;
    double sum_xy;
} RollingLS; 

void rls_init(RollingLS *r);
void rls_push(RollingLS *r, double y_new);
bool rls_slope(RollingLS *r, double *slope_out);
float rls_mean(RollingLS *r);
bool rls_variance(RollingLS *r, double *var_out);

#endif