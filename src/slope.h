#ifndef SLOPE_H
#define SLOPE_H

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define N 10

typedef struct {
    float buf[N];
    int head;
    int count;
    float sum_y;
    float sum_iy;
} RollingLS; 

void rls_init(RollingLS *r);
void rls_push(RollingLS *r, float y);
bool rls_slope(RollingLS *r, float *slope_out);
bool ave_slope(RollingLS *r, float *ave);

#endif