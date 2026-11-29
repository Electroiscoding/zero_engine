#include <stdio.h>
#include "zero_ai_racers.h"
#include "zero_track_mesh.h"

int main(void) {
    ZeroRaceGame game = zero_race_game_create();
    printf("Initial player car pos: [%.2f, %.2f, %.2f]\n",
           game.cars[0].position.x, game.cars[0].position.y, game.cars[0].position.z);

    // Let's simulate 20 seconds with player holding W (throttle = 1.0)
    float dt = 1.0f / 60.0f;
    for (int tick = 0; tick < 1200; ++tick) {
        float time_sec = tick * dt;
        game.cars[0].throttle_input = 1.0f;
        game.cars[0].transmission.current_gear = ZERO_GEAR_1;
        zero_race_game_step(&game, dt);

        if (tick % 60 == 0) {
            printf("t=%.1fs | pos=[%.2f, %.2f, %.2f], vel=[%.2f, %.2f, %.2f], spd=%.1f km/h, rot=[%.2f, %.2f, %.2f, %.2f], rank=%d\n",
                   time_sec,
                   game.cars[0].position.x, game.cars[0].position.y, game.cars[0].position.z,
                   game.cars[0].velocity.x, game.cars[0].velocity.y, game.cars[0].velocity.z,
                   game.cars[0].speed_kmh,
                   game.cars[0].orientation.x, game.cars[0].orientation.y, game.cars[0].orientation.z, game.cars[0].orientation.w,
                   game.cars[0].race_position);
        }
    }
    return 0;
}
