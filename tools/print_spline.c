#include <stdio.h>
#include "zero_track_spline.h"

int main(void) {
    const float (*spline)[2] = zero_track_get_spline(0);
    printf("Track 0 spline points:\n");
    for (int i = 0; i < 20; ++i) {
        printf("[%2d] x=%.2f, z=%.2f\n", i, spline[i][0], spline[i][1]);
    }
    return 0;
}
