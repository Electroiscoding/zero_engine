#include <stdio.h>
#include "zero_vehicle_physics.h"
#include "zero_vehicle_config.h"

int main(void) {
    ZeroVehiclePhysicsConfig cfg = zero_vehicle_config_hypercar();
    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(&cfg, vec3(125.0f, 0.35f, 0.0f), quat_identity());
    printf("Car pos: [%.2f, %.2f, %.2f]\n", car.position.x, car.position.y, car.position.z);
    for (int w = 0; w < 4; ++w) {
        ZeroWheel *wh = &car.wheels[w];
        printf("Wheel %d: hardpoint=[%.3f, %.3f, %.3f], rest_len=%.3f, cur_len=%.3f, radius=%.3f, is_front=%d\n",
               w, wh->hardpoint.x, wh->hardpoint.y, wh->hardpoint.z,
               wh->suspension_rest_length, wh->current_length, wh->radius, wh->is_front);
    }
    return 0;
}
