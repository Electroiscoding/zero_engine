#ifndef ZERO_VEHICLE_PHYSICS_H
#define ZERO_VEHICLE_PHYSICS_H

#include "zero_core.h"
#include "zero_math.h"
#include "zero_vehicle.h"
#include "zero_vehicle_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Physical Constants & Vehicle Configuration
#define ZERO_VEHICLE_MASS             1150.0f     // kg
#define ZERO_SUSP_REST_LENGTH         0.22f       // meters
#define ZERO_SUSP_SPRING_K            44000.0f    // N/m
#define ZERO_SUSP_DAMPER_C            3600.0f     // Ns/m
#define ZERO_TIRE_RADIUS              0.37f       // meters
#define ZERO_ARB_STIFFNESS_FRONT      8500.0f     // N/m
#define ZERO_ARB_STIFFNESS_REAR       5200.0f     // N/m

#define ZERO_TIRE_LONG_STIFFNESS      75000.0f    // C_kappa (N/unit slip)
#define ZERO_TIRE_LAT_STIFF_FRONT     50000.0f    // C_alpha front (N/rad)
#define ZERO_TIRE_LAT_STIFF_REAR      46000.0f    // C_alpha rear (N/rad)
#define ZERO_TIRE_MU_STATIC           1.35f       // Tarmac peak friction coefficient
#define ZERO_TIRE_MU_KINETIC          0.35f       // Sliding kinetic friction under handbrake
#define ZERO_WHEEL_INERTIA            1.25f       // kg*m^2
#define ZERO_TIRE_SLIP_EPSILON        0.25f       // Regularization speed (m/s)

#define ZERO_ENGINE_IDLE_RPM          1000.0f
#define ZERO_ENGINE_PEAK_RPM          4500.0f
#define ZERO_ENGINE_PEAK_TORQUE       480.0f      // Nm
#define ZERO_ENGINE_REDLINE_RPM       7500.0f
#define ZERO_TRANS_SHIFT_TIME         0.18f       // seconds
#define ZERO_TRANS_LOCKOUT_TIME       0.50f       // seconds
#define ZERO_TRANS_TORQUE_CUT         0.40f       // Torque cut factor during shifting

// Physical Guardrail & Barrier Collision Dynamics
#define ZERO_BARRIER_GLANCING_MAX_VN    3.50f     // Max normal impact speed (m/s) considered glancing scrape
#define ZERO_BARRIER_RESTITUTION_GLANCE 0.20f     // Normal restitution coefficient for glancing scrapes
#define ZERO_BARRIER_RESTITUTION_DIRECT 0.45f     // Normal restitution coefficient for blunt crashes
#define ZERO_BARRIER_MAX_REBOUND_GLANCE 1.25f     // Max normal separation speed after scrape (m/s)
#define ZERO_BARRIER_FRICTION_GLANCE    0.025f    // Tangential speed loss ratio during glancing scrape
#define ZERO_BARRIER_FRICTION_DIRECT    0.180f    // Tangential speed loss ratio during blunt impact
#define ZERO_BARRIER_ALIGN_TORQUE       1.50f     // Deflection torque aligning chassis with guardrail tangent
#define ZERO_BARRIER_BLUNT_TORQUE       3.50f     // Deflection torque spinning chassis away on blunt crash

typedef enum ZeroGear {
    ZERO_GEAR_REVERSE = -1,
    ZERO_GEAR_NEUTRAL =  0,
    ZERO_GEAR_1       =  1,
    ZERO_GEAR_2       =  2,
    ZERO_GEAR_3       =  3,
    ZERO_GEAR_4       =  4,
    ZERO_GEAR_5       =  5,
    ZERO_GEAR_6       =  6
} ZeroGear;

typedef struct ZeroTransmission {
    ZeroGear current_gear;
    ZeroGear target_gear;
    float gear_ratios[7];        // [0]=R(-3.40), [1]=1st(3.60), [2]=2nd(2.19), [3]=3rd(1.52), [4]=4th(1.18), [5]=5th(0.95), [6]=6th(0.78)
    float final_drive_ratio;     // 3.73
    float shift_timer;           // Countdown during gear shift (0.18s)
    float shift_lockout_timer;   // Prevents rapid shift oscillation (0.50s)
    float torque_cut_factor;     // 0.40 during shift, 1.00 when engaged
    bool is_shifting;
    bool reverse_requested;
} ZeroTransmission;

typedef struct ZeroVehicleEnhanced {
    // 6-DOF Chassis Rigid Body State
    Vec3 position;
    Vec3 velocity;
    Vec3 angular_velocity;
    Quat orientation;
    Mat4 transform;

    float mass;                  // 1150 kg
    Vec3 inertia;                // (1400, 950, 750) kg*m^2
    Vec3 inv_inertia;

    // Suspension & Wheels
    ZeroWheel wheels[4];
    float anti_roll_stiffness_front; // 8500 N/m
    float anti_roll_stiffness_rear;  // 5200 N/m
    float suspension_heave;          // Vertical chassis displacement from suspension compression (m)
    float chassis_pitch;             // Dynamic body pitch angle from weight transfer (rad)
    float chassis_roll;              // Dynamic body roll angle from lateral ARB / centrifugal force (rad)
    float visual_steer_angle;        // Front wheel visual steer angle incorporating counter-steering (rad)
    float bottom_out_timer;          // Seconds since bump-stop bottom-out
    bool is_bottomed_out;            // Flag set when suspension bottoms out on hard landing

    // Powertrain & Transmission
    ZeroTransmission transmission;
    float engine_rpm;            // 1000 to 7500 RPM
    float engine_torque;         // Nm
    float drive_wheel_torque;    // Nm delivered to drive axle

    // Driver Controls
    float throttle_input;        // [0.0, 1.0]
    float brake_input;           // [0.0, 1.0]
    float steer_input;           // [-1.0, 1.0]
    bool handbrake;              // Rear wheel lockup

    // Telemetry & Progress
    float speed_kmh;
    float drift_angle;
    bool is_drifting;
    int lap_count;
    float current_lap_time;
    float best_lap_time;
    float track_progress_s;      // Arc length progress along spline circuit
    int race_position;           // 1st to 4th ranking
    uint32_t quadrant_mask;      // Checkpoint quadrant validation gate

    // Arcade Adrenaline: Ramanujan Overdrive, Nitro Shockwave & Airborne Stunts
    float nitro_meter;           // [0.0, 1.0] boost reservoir
    bool is_boosting;            // Overdrive active flag
    bool is_shockwave;           // Nitro Shockwave tier-2 boost flag
    float draft_factor;          // [0.0, 1.0] slipstream wake suction factor
    float drift_score;           // Cumulative arcade drift score
    float airtime;               // Seconds airborne in current jump
    float spin_angle;            // Cumulative yaw rotation during 360 flat spin
    bool is_flat_spinning;       // Aerial flat spin stunt active
    float stunt_reward_timer;    // HUD stunt banner timer
    bool is_barrel_rolling;      // Aerial barrel roll stunt active
    float roll_angle;            // Cumulative roll rotation during barrel roll
    float barrel_roll_reward_timer; // HUD barrel roll banner timer

    // Aerodynamics Subsystem
    float aero_drag_coeff;       // CD * frontal area (nominal 0.704 m^2)
    float aero_front_downforce;  // Front splitter downforce coefficient (1.15 m^2)
    float aero_rear_downforce;   // Active rear wing downforce coefficient (1.65 m^2)
    float aero_diffuser_factor;  // Ground-effect underbody suction (0.85 m^2)
    float aero_airbrake_active;  // Dynamic spoiler airbrake deployment (0.0 to 1.0)
    float barrier_hit_speed;     // Speed (m/s) when car struck boundary, reset by game loop
    Vec3 barrier_hit_pos;        // World position of boundary impact point
    Vec3 barrier_hit_normal;     // Inward surface normal of boundary impact

    // Data-Driven Component Config
    ZeroVehicleTuningProfile config;
} ZeroVehicleEnhanced;

// Vehicle Lifecycle & Simulation API
ZeroVehicleEnhanced zero_vehicle_enhanced_create(Vec3 spawn_pos, Quat spawn_rot);
ZeroVehicleEnhanced zero_vehicle_enhanced_create_with_config(Vec3 spawn_pos, Quat spawn_rot, const ZeroVehicleTuningProfile *config);
void zero_vehicle_enhanced_reset(ZeroVehicleEnhanced *car, Vec3 spawn_pos, Quat spawn_rot);
void zero_vehicle_enhanced_update(ZeroVehicleEnhanced *car, float dt, ZeroGroundHeightFn ground_fn);

// Powertrain & Transmission API
float zero_transmission_get_gear_ratio(const ZeroTransmission *trans, ZeroGear gear);
float zero_vehicle_compute_engine_torque(float rpm);
void zero_vehicle_update_transmission(ZeroVehicleEnhanced *car, float dt);

// Tire Friction Model & Drift Telemetry API
void zero_vehicle_apply_brush_tire_friction(
    ZeroVehicleEnhanced *car,
    ZeroWheel *w,
    float normal_force,
    float sub_dt,
    Vec3 *out_tire_force
);
void zero_vehicle_update_drift_telemetry(ZeroVehicleEnhanced *car, float dt);

// Multi-Element Aerodynamics API
void zero_vehicle_apply_aerodynamics(
    ZeroVehicleEnhanced *car,
    float sub_dt,
    Vec3 *inout_total_force,
    Vec3 *inout_total_torque
);

// Spline Barrier Boundary Collision Resolution API
void zero_vehicle_resolve_barrier_collision(ZeroVehicleEnhanced *car, ZeroGroundHeightFn ground_fn);

#ifdef __cplusplus
}
#endif

#endif // ZERO_VEHICLE_PHYSICS_H
