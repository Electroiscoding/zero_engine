#ifndef ZERO_VEHICLE_CONFIG_H
#define ZERO_VEHICLE_CONFIG_H

#include "zero_core.h"
#include "zero_math.h"

#ifdef __cplusplus
extern "C" {
#endif

// -----------------------------------------------------------------------------
// Component-Based Data Architectures (ScriptableObject / Config Pattern in C11)
// -----------------------------------------------------------------------------

typedef struct ZeroDrivetrainConfig {
    float idle_rpm;
    float peak_torque_rpm;
    float peak_torque_nm;
    float redline_rpm;
    float gear_ratios[7];        // [0]=Rev, [1]=1st, [2]=2nd, [3]=3rd, [4]=4th, [5]=5th, [6]=6th
    float final_drive_ratio;
    float shift_duration_s;
    float shift_lockout_s;
    float torque_cut_factor;
    float clutch_engagement_rpm;
    float lsd_preload_nm;
    float lsd_power_bias;
    float lsd_coast_bias;
} ZeroDrivetrainConfig;

typedef struct ZeroSuspensionConfig {
    float rest_length;           // meters
    float spring_stiffness_front;// N/m
    float spring_stiffness_rear; // N/m
    float damper_bump;           // Ns/m (compression)
    float damper_rebound;        // Ns/m (rebound)
    float anti_roll_front;       // N/m
    float anti_roll_rear;        // N/m
    float bump_stop_travel_ratio;// 0.75 (engages in last 25% of stroke)
    float bump_stop_stiffness;   // N/m^3 progressive cubic rate
} ZeroSuspensionConfig;

typedef struct ZeroTireConfig {
    float radius;                // meters
    float width;                 // meters
    float long_stiffness_c_kappa;// N/unit slip
    float lat_stiffness_front;   // N/rad
    float lat_stiffness_rear;    // N/rad
    float mu_static;             // tarmac peak adhesion
    float mu_kinetic;            // sliding friction (handbrake/extreme slip)
    float relaxation_length_long;// meters (tire carcass longitudinal flex)
    float relaxation_length_lat; // meters (tire sidewall lateral flex)
    float load_sensitivity_rate; // mu drop per 1000N vertical load
} ZeroTireConfig;

typedef struct ZeroAeroConfig {
    float drag_coefficient;      // Cd * Frontal Area
    float front_downforce_coeff; // Front splitter downforce area
    float rear_downforce_coeff;  // Active wing downforce area
    float diffuser_suction_coeff;// Ground effect underbody suction
    float airbrake_drag_bonus;   // Drag multiplier on high-G braking
} ZeroAeroConfig;

typedef struct ZeroNitroConfig {
    float capacity_seconds;
    float standard_burn_rate;    // Yellow nitro consumption
    float shockwave_burn_rate;   // Magenta shockwave consumption
    float standard_speed_mult;   // 1.15x
    float shockwave_speed_mult;  // 1.35x
    float drift_recharge_rate;   // Tank fill per second during active drift
    float draft_recharge_rate;   // Tank fill per second in slipstream
    float fov_dilation_deg;      // Dynamic camera FOV kick
} ZeroNitroConfig;

typedef struct ZeroHandlingAssistConfig {
    float counter_steer_gain;    // Self-aligning torque strength
    float drift_stabilizer_gain; // Yaw damping when slip angle > 15 deg
    float maximum_drift_angle;   // Degrees before severe speed penalty
    float pitch_squat_gain;      // Chassis pitch on longitudinal acceleration
    float roll_lean_gain;        // Chassis roll on lateral acceleration
} ZeroHandlingAssistConfig;

typedef struct ZeroVehicleTuningProfile {
    char profile_name[32];
    float curb_weight_kg;
    Vec3 inertia_tensor;         // (Pitch, Yaw, Roll) kg*m^2
    ZeroDrivetrainConfig drivetrain;
    ZeroSuspensionConfig suspension;
    ZeroTireConfig tire;
    ZeroAeroConfig aero;
    ZeroNitroConfig nitro;
    ZeroHandlingAssistConfig assist;
} ZeroVehicleTuningProfile;

// Factory constructor for standard AAA Apex Sports Coupe preset
static inline ZeroVehicleTuningProfile zero_vehicle_config_get_apex_coupe(void) {
    ZeroVehicleTuningProfile p = {
        .profile_name = "Apex GT-R Spec-A",
        .curb_weight_kg = 1150.0f,
        .inertia_tensor = { 2400.0f, 2600.0f, 650.0f },
        .drivetrain = {
            .idle_rpm = 1000.0f,
            .peak_torque_rpm = 4500.0f,
            .peak_torque_nm = 520.0f,
            .redline_rpm = 7500.0f,
            .gear_ratios = { -3.55f, 3.82f, 2.36f, 1.68f, 1.31f, 1.05f, 0.84f },
            .final_drive_ratio = 3.73f,
            .shift_duration_s = 0.16f,
            .shift_lockout_s = 0.40f,
            .torque_cut_factor = 0.40f,
            .clutch_engagement_rpm = 2200.0f,
            .lsd_preload_nm = 120.0f,
            .lsd_power_bias = 0.55f,
            .lsd_coast_bias = 0.25f
        },
        .suspension = {
            .rest_length = 0.22f,
            .spring_stiffness_front = 46000.0f,
            .spring_stiffness_rear = 42000.0f,
            .damper_bump = 3600.0f,
            .damper_rebound = 6600.0f,
            .anti_roll_front = 8500.0f,
            .anti_roll_rear = 5200.0f,
            .bump_stop_travel_ratio = 0.75f,
            .bump_stop_stiffness = 45000.0f
        },
        .tire = {
            .radius = 0.37f,
            .width = 0.28f,
            .long_stiffness_c_kappa = 75000.0f,
            .lat_stiffness_front = 52000.0f,
            .lat_stiffness_rear = 48000.0f,
            .mu_static = 1.35f,
            .mu_kinetic = 0.40f,
            .relaxation_length_long = 0.25f,
            .relaxation_length_lat = 0.35f,
            .load_sensitivity_rate = 0.024f
        },
        .aero = {
            .drag_coefficient = 0.704f,
            .front_downforce_coeff = 1.15f,
            .rear_downforce_coeff = 1.65f,
            .diffuser_suction_coeff = 0.85f,
            .airbrake_drag_bonus = 0.45f
        },
        .nitro = {
            .capacity_seconds = 4.2f,
            .standard_burn_rate = 0.24f,
            .shockwave_burn_rate = 0.38f,
            .standard_speed_mult = 1.15f,
            .shockwave_speed_mult = 1.35f,
            .drift_recharge_rate = 0.16f,
            .draft_recharge_rate = 0.20f,
            .fov_dilation_deg = 16.0f
        },
        .assist = {
            .counter_steer_gain = 0.42f,
            .drift_stabilizer_gain = 4200.0f,
            .maximum_drift_angle = 55.0f,
            .pitch_squat_gain = 0.015f,
            .roll_lean_gain = 0.025f
        }
    };
    return p;
}

#ifdef __cplusplus
}
#endif

#endif // ZERO_VEHICLE_CONFIG_H
