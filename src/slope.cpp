#include "slope.h"  

void rls_init(RollingLS *r)
{
    r->head = 0;
    r->count = 0;
    r->sum_y = 0.0;
    r->sum_iy = 0.0;
}

// push new sample
void rls_push(RollingLS *r, float y_new)
{
    if (r->count < N) {
        // not full yet → simple build-up
        r->buf[r->head] = y_new;

        r->sum_iy += r->count * y_new;
        r->sum_y  += y_new;

        r->count++;
    } else {
        // full → rolling update
        float y_old = r->buf[r->head];
        float sum_y_old = r->sum_y;

        r->buf[r->head] = y_new;

        r->sum_y = r->sum_y - y_old + y_new;
        r->sum_iy = r->sum_iy - (sum_y_old - y_old) + (N - 1) * y_new;
    }

    r->head = (r->head + 1) % N;
}

// get least squares slope
bool rls_slope(RollingLS *r, float *slope_out)
{
    if (r->count < N) return false;

    static const float sum_i  = (N - 1) * N / 2.0;
    static const float sum_i2 = (N - 1) * N * (2 * N - 1) / 6.0;

    float denom = N * sum_i2 - sum_i * sum_i;
    if (fabs(denom) < 1e-12) return false;

    *slope_out = (N * r->sum_iy - sum_i * r->sum_y) / denom;
    return true;
}

//get the average
bool ave_slope(RollingLS *r, float *ave)
{
    if (r->count < N) return false;
	
	//head has been incremented on push, so head is currently at the oldest item
	float sum = 0;
	int current = r->head;
	for(int i=0; i < r->count-1; i++) { 
		int next = (current + 1) % N;
		float delta = r->buf[current] - r->buf[next];
		sum += delta;
		//printf("%.5f,\t%.5f,\t%d\n", delta, sum, r->count );
		current = next;
	}
	*ave = sum / r->count;
    return true;
}
