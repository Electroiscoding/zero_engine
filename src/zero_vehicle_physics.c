#include "zero_vehicle_physics.h"
#include "zero_track_spline.h"
#include <math.h>
#include <string.h>

static inline Vec3 rotate_vector_by_quat(Quat q, Vec3 v) {
    Vec3 q_vec = vec3(q.x, q.y, q.z);
    Vec3 uv = vec3_cross(q_vec, v);
    Vec3 uuv = vec3_cross(q_vec, uv);
    return vec3_add(v, vec3_scale(vec3_add(vec3_scale(uv, q.w), uuv), 2.0f));
}

static inline Vec3 apply_world_inv_inertia(Quat orientation, Vec3 inv_inertia, Vec3 v) {
    Quat q_conj = quat_conjugate(orientation);
    Vec3 local_v = rotate_vector_by_quat(q_conj, v);
    Vec3 local_res = vec3(local_v.x * inv_inertia.x,
                          local_v.y * inv_inertia.y,
                          local_v.z * inv_inertia.z);
    return rotate_vector_by_quat(orientation, local_res);
}

float zero_transmission_get_gear_ratio(const ZeroTransmission *trans, ZeroGear gear) {
    if (!trans) return 0.0f;
    if (gear == ZERO_GEAR_REVERSE) return trans->gear_ratios[0];
    if (gear == ZERO_GEAR_NEUTRAL) return 0.0f;
    if ((int)gear >= 1 && (int)gear <= 6) return trans->gear_ratios[(int)gear];
    return 0.0f;
}

float zero_vehicle_compute_engine_torque(float rpm) {
    if (rpm < 0.0f) rpm = 0.0f;
    if (rpm >= ZERO_ENGINE_REDLINE_RPM) return 0.0f;

    static const float rpm_pts[7]  = {1000.0f, 2000.0f, 3000.0f, 4000.0f, 5000.0f, 6500.0f, 7500.0f};
    static const float torq_pts[7] = { 240.0f,  380.0f,  455.0f,  520.0f,  510.0f,  445.0f,    0.0f};

    if (rpm <= rpm_pts[0]) return torq_pts[0];
    if (rpm >= rpm_pts[6]) return 0.0f;

    int i = 0;
    while (i < 5 && rpm > rpm_pts[i + 1]) ++i;

    float t = (rpm - rpm_pts[i]) / (rpm_pts[i + 1] - rpm_pts[i]);
    float m0 = (i > 0)
        ? 0.5f * (torq_pts[i + 1] - torq_pts[i - 1])
        : (torq_pts[i + 1] - torq_pts[i]);
    float m1 = (i < 5)
        ? 0.5f * (torq_pts[i + 2] - torq_pts[i])
        : (torq_pts[i + 1] - torq_pts[i]);
    float t2 = t * t, t3 = t2 * t;
    float torque = (2.0f * t3 - 3.0f * t2 + 1.0f) * torq_pts[i]
                 + (t3 - 2.0f * t2 + t) * m0
                 + (-2.0f * t3 + 3.0f * t2) * torq_pts[i + 1]
                 + (t3 - t2) * m1;
    return fmaxf(0.0f, torque);
}

void zero_vehicle_update_transmission(ZeroVehicleEnhanced *car, float dt) {
    if (!car || dt <= 0.0f) return;
    ZeroTransmission *trans = &car->transmission;

    if (trans->shift_lockout_timer > 0.0f) {
        trans->shift_lockout_timer -= dt;
        if (trans->shift_lockout_timer < 0.0f) trans->shift_lockout_timer = 0.0f;
    }

    if (trans->is_shifting) {
        trans->shift_timer -= dt;
        trans->torque_cut_factor = ZERO_TRANS_TORQUE_CUT;
        if (trans->shift_timer <= 0.0f) {
            trans->shift_timer = 0.0f;
            trans->current_gear = trans->target_gear;
            trans->is_shifting = false;
            trans->torque_cut_factor = 1.00f;
        }
    } else {
        trans->torque_cut_factor = 1.00f;
    }

    bool is_stopped = (car->speed_kmh < 2.0f);
    bool brake_held = (car->brake_input > 0.30f);
    bool throttle_idle = (car->throttle_input < 0.05f);

    if (is_stopped && brake_held && throttle_idle && !trans->is_shifting && trans->shift_lockout_timer <= 0.0f) {
        if (trans->current_gear >= ZERO_GEAR_1) {
            trans->reverse_requested = true;
            trans->target_gear = ZERO_GEAR_REVERSE;
            trans->is_shifting = true;
            trans->shift_timer = ZERO_TRANS_SHIFT_TIME;
            trans->shift_lockout_timer = ZERO_TRANS_LOCKOUT_TIME;
            trans->torque_cut_factor = ZERO_TRANS_TORQUE_CUT;
        } else if (trans->current_gear == ZERO_GEAR_REVERSE) {
            trans->reverse_requested = false;
            trans->target_gear = ZERO_GEAR_1;
            trans->is_shifting = true;
            trans->shift_timer = ZERO_TRANS_SHIFT_TIME;
            trans->shift_lockout_timer = ZERO_TRANS_LOCKOUT_TIME;
            trans->torque_cut_factor = ZERO_TRANS_TORQUE_CUT;
        }
    }

    if (!trans->is_shifting && trans->shift_lockout_timer <= 0.0f && trans->current_gear >= ZERO_GEAR_1) {
        if (car->throttle_input > 0.85f && car->engine_rpm < 4200.0f && trans->current_gear > ZERO_GEAR_1) {
            trans->target_gear = (ZeroGear)(trans->current_gear - 1);
            trans->is_shifting = true;
            trans->shift_timer = ZERO_TRANS_SHIFT_TIME;
            trans->shift_lockout_timer = ZERO_TRANS_LOCKOUT_TIME;
            trans->torque_cut_factor = 0.20f;
        } else if (car->engine_rpm > 6400.0f && trans->current_gear < ZERO_GEAR_6) {
            trans->target_gear = (ZeroGear)(trans->current_gear + 1);
            trans->is_shifting = true;
            trans->shift_timer = ZERO_TRANS_SHIFT_TIME;
            trans->shift_lockout_timer = ZERO_TRANS_LOCKOUT_TIME;
            trans->torque_cut_factor = 0.20f;
        } else if (car->engine_rpm < 2600.0f && trans->current_gear > ZERO_GEAR_1) {
            trans->target_gear = (ZeroGear)(trans->current_gear - 1);
            trans->is_shifting = true;
            trans->shift_timer = ZERO_TRANS_SHIFT_TIME;
            trans->shift_lockout_timer = ZERO_TRANS_LOCKOUT_TIME;
            trans->torque_cut_factor = 0.20f;
        }
    }

    Mat4 rot_mat = quat_to_mat4(car->orientation);
    Vec3 fwd = vec3(rot_mat.m[8], rot_mat.m[9], rot_mat.m[10]);
    float v_long = vec3_dot(car->velocity, fwd);
    float gear_ratio = zero_transmission_get_gear_ratio(trans, trans->is_shifting ? trans->target_gear : trans->current_gear);
    float wheel_rpm = (fabsf(v_long) / ZERO_TIRE_RADIUS) * (60.0f / (2.0f * ZERO_PI));
    float trans_rpm = wheel_rpm * fabsf(gear_ratio) * trans->final_drive_ratio;
    float stall_rpm = ZERO_ENGINE_IDLE_RPM + car->throttle_input * 1600.0f;
    float target_rpm = fminf(ZERO_ENGINE_REDLINE_RPM, fmaxf(stall_rpm, trans_rpm));

    // Staccato Rev-Limiter Bounce at Redline (prevents flat RPM clamping)
    if (trans_rpm >= (ZERO_ENGINE_REDLINE_RPM - 40.0f)) {
        float bounce = sinf(car->speed_kmh * 25.0f + dt * 200.0f) * 160.0f;
        target_rpm = ZERO_ENGINE_REDLINE_RPM - 100.0f + bounce;
    }

    // Faster RPM response on shift rev drops
    float rpm_smooth = trans->is_shifting ? fminf(1.0f, dt * 28.0f) : fminf(1.0f, dt * 18.0f);
    car->engine_rpm += (target_rpm - car->engine_rpm) * rpm_smooth;
    if (car->engine_rpm < ZERO_ENGINE_IDLE_RPM) car->engine_rpm = ZERO_ENGINE_IDLE_RPM;
    if (car->engine_rpm > ZERO_ENGINE_REDLINE_RPM) car->engine_rpm = ZERO_ENGINE_REDLINE_RPM;

    float base_torque = zero_vehicle_compute_engine_torque(car->engine_rpm) * car->throttle_input;
    if (car->engine_rpm >= (ZERO_ENGINE_REDLINE_RPM - 60.0f)) {
        base_torque *= 0.10f; // Fuel cut on rev limiter
    }
    car->engine_torque = base_torque;
    car->drive_wheel_torque = car->engine_torque * gear_ratio * trans->final_drive_ratio * trans->torque_cut_factor;

    // Ramanujan Overdrive (Nitro Rocket Boost): instant electric torque surge
    if (car->is_boosting && car->nitro_meter > 0.0f) {
        float surge = car->is_shockwave ? 1250.0f : 750.0f;
        car->drive_wheel_torque += surge;
    }
}

void zero_vehicle_apply_brush_tire_friction(
    ZeroVehicleEnhanced *car,
    ZeroWheel *w,
    float normal_force,
    float sub_dt,
    Vec3 *out_tire_force
) {
    if (!car || !w || !out_tire_force) return;

    if (!w->is_grounded || normal_force <= 0.0f) {
        *out_tire_force = vec3(0.0f, 0.0f, 0.0f);
        return;
    }

    Quat steer_q = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), w->steer_angle);
    Quat wheel_q = quat_mul(car->orientation, steer_q);
    Mat4 wheel_rot = quat_to_mat4(wheel_q);
    Vec3 wheel_fwd = vec3(wheel_rot.m[8], wheel_rot.m[9], wheel_rot.m[10]);
    Vec3 wheel_right = vec3(wheel_rot.m[0], wheel_rot.m[1], wheel_rot.m[2]);

    Vec3 r_w = rotate_vector_by_quat(car->orientation, w->hardpoint);
    Vec3 v_cp = vec3_add(car->velocity, vec3_cross(car->angular_velocity, r_w));
    float v_long = vec3_dot(v_cp, wheel_fwd);
    float v_lat = vec3_dot(v_cp, wheel_right);

    float drive_torque = 0.0f;
    if (w->is_drive) {
        float omega_diff = car->wheels[2].angular_velocity - car->wheels[3].angular_velocity;
        float lsd_preload = car->config.drivetrain.lsd_preload_nm > 0.0f ? car->config.drivetrain.lsd_preload_nm : 120.0f;
        float lsd_power = car->config.drivetrain.lsd_power_bias > 0.0f ? car->config.drivetrain.lsd_power_bias : 0.55f;
        float lsd_coast = car->config.drivetrain.lsd_coast_bias > 0.0f ? car->config.drivetrain.lsd_coast_bias : 0.30f;
        bool accel = (car->drive_wheel_torque > 0.0f);
        float lock_bias = accel ? lsd_power : lsd_coast;

        float torque_xfer = fminf(
            fabsf(omega_diff) * lock_bias * ZERO_WHEEL_INERTIA * 2.0f,
            lsd_preload + fabsf(car->drive_wheel_torque) * lock_bias * 0.5f
        );
        float sign_xfer = (w == &car->wheels[2]) ? ((omega_diff > 0.0f) ? -1.0f : 1.0f)
                                                  : ((omega_diff > 0.0f) ? 1.0f : -1.0f);
        drive_torque = car->drive_wheel_torque * 0.5f + sign_xfer * torque_xfer * 0.5f;
        if (car->drive_wheel_torque > 0.0f && drive_torque < 0.0f) drive_torque = 0.0f;
    }

    float brake_torque = 0.0f;
    if (car->transmission.current_gear == ZERO_GEAR_REVERSE && car->throttle_input > 0.05f) {
        brake_torque = 0.0f; // Allow reverse engine torque to back up freely
    } else {
        brake_torque = car->brake_input * (w->is_front ? 3200.0f : 2000.0f);
    }
    bool rear_handbrake = (car->handbrake && !w->is_front);
    if (rear_handbrake) {
        brake_torque += 8000.0f;
        w->angular_velocity = 0.0f;
    }

    float kappa = 0.0f;
    float v_roll = w->angular_velocity * w->radius;
    float denom = fabsf(v_long);
    float roll_abs = fabsf(v_roll);
    if (roll_abs > denom) denom = roll_abs;
    if (denom < ZERO_TIRE_SLIP_EPSILON) denom = ZERO_TIRE_SLIP_EPSILON;

    kappa = (v_roll - v_long) / denom;
    if (kappa > 1.0f) kappa = 1.0f;
    if (kappa < -1.0f) kappa = -1.0f;

    if (rear_handbrake) {
        kappa = (fabsf(v_long) > 0.1f) ? ((v_long > 0.0f) ? -1.0f : 1.0f) : -1.0f;
    }

    float lat_denom = fabsf(v_long) + ZERO_TIRE_SLIP_EPSILON;
    float tan_alpha = -v_lat / lat_denom;
    if (tan_alpha > 11.43f) tan_alpha = 11.43f;
    if (tan_alpha < -11.43f) tan_alpha = -11.43f;

    float rl = w->is_front ? 0.25f : 0.35f;
    float relaxation_speed = fmaxf(fabsf(v_long), 0.5f);
    float dkappa = (kappa - w->kappa_filtered) / (rl / relaxation_speed);
    w->kappa_filtered += dkappa * sub_dt;
    if (w->kappa_filtered > 1.0f) w->kappa_filtered = 1.0f;
    if (w->kappa_filtered < -1.0f) w->kappa_filtered = -1.0f;

    float dalpha = (tan_alpha - w->alpha_filtered) / (rl / relaxation_speed);
    w->alpha_filtered += dalpha * sub_dt;
    if (w->alpha_filtered > 11.43f) w->alpha_filtered = 11.43f;
    if (w->alpha_filtered < -11.43f) w->alpha_filtered = -11.43f;

    if (rear_handbrake) {
        w->kappa_filtered = (fabsf(v_long) > 0.1f) ? ((v_long > 0.0f) ? -1.0f : 1.0f) : -1.0f;
        w->alpha_filtered = tan_alpha;
    }

    float c_kappa = car->config.tire.long_stiffness_c_kappa > 0.0f ? car->config.tire.long_stiffness_c_kappa : ZERO_TIRE_LONG_STIFFNESS;
    float c_alpha = w->is_front ?
        (car->config.tire.lat_stiffness_front > 0.0f ? car->config.tire.lat_stiffness_front : ZERO_TIRE_LAT_STIFF_FRONT) :
        (car->config.tire.lat_stiffness_rear > 0.0f ? car->config.tire.lat_stiffness_rear : ZERO_TIRE_LAT_STIFF_REAR);
    float mu_base = rear_handbrake ?
        (car->config.tire.mu_kinetic > 0.0f ? car->config.tire.mu_kinetic : ZERO_TIRE_MU_KINETIC) :
        (car->config.tire.mu_static > 0.0f ? car->config.tire.mu_static : ZERO_TIRE_MU_STATIC);

    float load_rate = car->config.tire.load_sensitivity_rate > 0.0f ? car->config.tire.load_sensitivity_rate : 0.024f;
    float load_factor = 1.0f - load_rate * (normal_force / 1000.0f);
    if (load_factor < 0.65f) load_factor = 0.65f;
    if (load_factor > 1.15f) load_factor = 1.15f;
    float mu = mu_base * load_factor;

    float nominal_fz = 2600.0f;
    float dfz = (normal_force - nominal_fz) / nominal_fz;
    float mu_x = mu * (1.0f - 0.021f * dfz);
    if (mu_x < 0.25f) mu_x = 0.25f;
    if (mu_x > 1.60f) mu_x = 1.60f;
    float mu_y = mu_x * 0.95f;

    float Dx = mu_x * normal_force;
    float Cx = 1.65f;
    float Kx = c_kappa * (normal_force / nominal_fz);
    float Bx = (Dx * Cx > 1e-4f) ? (Kx / (Cx * Dx)) : 10.0f;
    float Ex = 0.30f;
    float bx_k = Bx * w->kappa_filtered;
    float fx_pacejka = Dx * sinf(Cx * atanf(bx_k - Ex * (bx_k - atanf(bx_k))));

    float Dy = mu_y * normal_force;
    float Cy = 1.30f;
    float Ky = c_alpha * (normal_force / nominal_fz);
    float By = (Dy * Cy > 1e-4f) ? (Ky / (Cy * Dy)) : 10.0f;
    float Ey = -1.20f;
    float by_a = By * w->alpha_filtered;
    float fy_pacejka = Dy * sinf(Cy * atanf(by_a - Ey * (by_a - atanf(by_a))));

    float fx_norm = (Dx > 1e-4f) ? (fx_pacejka / Dx) : 0.0f;
    float fy_norm = (Dy > 1e-4f) ? (fy_pacejka / Dy) : 0.0f;
    float combined = sqrtf(fx_norm * fx_norm + fy_norm * fy_norm);
    float fx = fx_pacejka;
    float fy = fy_pacejka;
    if (combined > 1.0f) {
        fx = fx_pacejka / combined;
        fy = fy_pacejka / combined;
    }

    float speed = vec3_length(car->velocity);
    float speed_blend = (speed < 0.5f) ? (speed / 0.5f) : 1.0f;
    fx *= speed_blend;
    fy *= speed_blend;

    if (!rear_handbrake) {
        float sign_omega = (w->angular_velocity > 0.01f) ? 1.0f : ((w->angular_velocity < -0.01f) ? -1.0f : 0.0f);
        float net_torque = drive_torque - sign_omega * brake_torque - fx * w->radius;
        float ang_accel = net_torque / ZERO_WHEEL_INERTIA;
        w->angular_velocity += ang_accel * sub_dt;

        if (car->brake_input > 0.05f) {
            if (v_long > 0.1f && w->angular_velocity < 0.0f) w->angular_velocity = 0.0f;
            if (v_long < -0.1f && w->angular_velocity > 0.0f) w->angular_velocity = 0.0f;
        }
    }

    w->rotation_angle += w->angular_velocity * sub_dt;
    *out_tire_force = vec3_add(vec3_scale(wheel_fwd, fx), vec3_scale(wheel_right, fy));
}

void zero_vehicle_apply_aerodynamics(
    ZeroVehicleEnhanced *car,
    float sub_dt,
    Vec3 *inout_total_force,
    Vec3 *inout_total_torque
) {
    if (!car || sub_dt <= 0.0f || !inout_total_force || !inout_total_torque) return;

    Mat4 rot_mat = quat_to_mat4(car->orientation);
    Vec3 up = vec3(rot_mat.m[4], rot_mat.m[5], rot_mat.m[6]);

    float speed = vec3_length(car->velocity);
    float rho = 1.225f;
    float dynamic_pressure = 0.5f * rho * speed * speed;

    float target_airbrake = (car->brake_input > 0.30f && speed > 11.0f) ? 1.0f : 0.0f;
    car->aero_airbrake_active += (target_airbrake - car->aero_airbrake_active) * sub_dt * 6.0f;
    if (car->aero_airbrake_active < 0.0f) car->aero_airbrake_active = 0.0f;
    if (car->aero_airbrake_active > 1.0f) car->aero_airbrake_active = 1.0f;

    float effective_drag_coeff = car->aero_drag_coeff * (1.0f + 0.85f * car->aero_airbrake_active);
    if (car->draft_factor > 0.0f) {
        float df = fminf(1.0f, fmaxf(0.0f, car->draft_factor));
        effective_drag_coeff *= (1.0f - 0.45f * df);
    }
    if (speed > 1e-4f) {
        Vec3 drag = vec3_scale(car->velocity, -0.5f * rho * effective_drag_coeff * speed);
        *inout_total_force = vec3_add(*inout_total_force, drag);
    }

    float f_downforce_front = dynamic_pressure * car->aero_front_downforce;
    Vec3 front_aero_pos = rotate_vector_by_quat(car->orientation, vec3(0.0f, 0.0f, 1.35f));
    Vec3 front_aero_force = vec3_scale(up, -f_downforce_front);
    *inout_total_force = vec3_add(*inout_total_force, front_aero_force);
    *inout_total_torque = vec3_add(*inout_total_torque, vec3_cross(front_aero_pos, front_aero_force));

    float wing_coeff = car->aero_rear_downforce * (1.0f + 0.65f * car->aero_airbrake_active);
    float f_downforce_rear = dynamic_pressure * wing_coeff;
    Vec3 rear_aero_pos = rotate_vector_by_quat(car->orientation, vec3(0.0f, 0.45f, -1.30f));
    Vec3 rear_aero_force = vec3_scale(up, -f_downforce_rear);
    *inout_total_force = vec3_add(*inout_total_force, rear_aero_force);
    *inout_total_torque = vec3_add(*inout_total_torque, vec3_cross(rear_aero_pos, rear_aero_force));

    float avg_susp_length = 0.25f * (car->wheels[0].current_length + car->wheels[1].current_length +
                                     car->wheels[2].current_length + car->wheels[3].current_length);
    float h_eff = (avg_susp_length > 0.08f) ? avg_susp_length : 0.08f;
    float diffuser_mult = 0.35f / h_eff;
    if (diffuser_mult > 3.0f) diffuser_mult = 3.0f;
    float f_diffuser = dynamic_pressure * car->aero_diffuser_factor * diffuser_mult;
    Vec3 diffuser_pos = rotate_vector_by_quat(car->orientation, vec3(0.0f, -0.15f, -0.40f));
    Vec3 diffuser_force = vec3_scale(up, -f_diffuser);
    *inout_total_force = vec3_add(*inout_total_force, diffuser_force);
    *inout_total_torque = vec3_add(*inout_total_torque, vec3_cross(diffuser_pos, diffuser_force));

    float damp_factor = 280.0f + speed * 15.0f;
    Vec3 aero_damping = vec3_scale(car->angular_velocity, -damp_factor);
    *inout_total_torque = vec3_add(*inout_total_torque, aero_damping);
}

void zero_vehicle_resolve_barrier_collision(ZeroVehicleEnhanced *car, ZeroGroundHeightFn ground_fn) {
    if (!car) return;

    int best_idx = 0;
    float best_t = 0.0f;
    float best_dist_sq = 1e30f;
    const float (*spline)[2] = zero_track_get_active_spline();

    for (int i = 0; i < ZERO_TRACK_SPLINE_COUNT; ++i) {
        int next_i = (i + 1) % ZERO_TRACK_SPLINE_COUNT;
        float ax = spline[i][0];
        float az = spline[i][1];
        float bx = spline[next_i][0];
        float bz = spline[next_i][1];

        float abx = bx - ax;
        float abz = bz - az;
        float seg_len_sq = abx * abx + abz * abz;
        if (seg_len_sq < 1e-8f) continue;

        float apx = car->position.x - ax;
        float apz = car->position.z - az;
        float t = (apx * abx + apz * abz) / seg_len_sq;
        if (t < 0.0f) t = 0.0f;
        else if (t > 1.0f) t = 1.0f;

        float qx = ax + t * abx;
        float qz = az + t * abz;
        float dx = car->position.x - qx;
        float dz = car->position.z - qz;
        float dsq = dx * dx + dz * dz;

        if (dsq < best_dist_sq) {
            best_dist_sq = dsq;
            best_idx = i;
            best_t = t;
        }
    }

    int next_idx = (best_idx + 1) % ZERO_TRACK_SPLINE_COUNT;
    float ax = spline[best_idx][0];
    float az = spline[best_idx][1];
    float bx = spline[next_idx][0];
    float bz = spline[next_idx][1];

    float abx = bx - ax;
    float abz = bz - az;
    float seg_len = sqrtf(abx * abx + abz * abz);
    if (seg_len < 1e-4f) return;

    float tx = abx / seg_len;
    float tz = abz / seg_len;
    float nx = -tz;
    float nz = tx;

    float proj_x = ax + best_t * abx;
    float proj_z = az + best_t * abz;

    float to_car_x = car->position.x - proj_x;
    float to_car_z = car->position.z - proj_z;
    float lat_offset = to_car_x * nx + to_car_z * nz;

    Mat4 ch_rot = quat_to_mat4(car->orientation);
    Vec3 fwd = vec3(ch_rot.m[8], ch_rot.m[9], ch_rot.m[10]);
    Vec3 rgt = vec3(ch_rot.m[0], ch_rot.m[1], ch_rot.m[2]);
    float fwd_proj = fabsf(fwd.x * nx + fwd.z * nz);
    float rgt_proj = fabsf(rgt.x * nx + rgt.z * nz);
    float car_half_extent = 2.25f * fwd_proj + 0.95f * rgt_proj;
    if (car_half_extent < 1.0f) car_half_extent = 1.0f;
    if (car_half_extent > 2.45f) car_half_extent = 2.45f;

    const float corridor_limit = ZERO_TRACK_BARRIER_DIST - car_half_extent;
    if (fabsf(lat_offset) > corridor_limit) {
        float sign = (lat_offset >= 0.0f) ? 1.0f : -1.0f;
        float target_lat = sign * (corridor_limit - 0.15f);

        car->position.x = proj_x + nx * target_lat;
        car->position.z = proj_z + nz * target_lat;

        float wall_nx = -sign * nx;
        float wall_nz = -sign * nz;

        // 3D Orthonormal Basis: Normal (wall_nx, 0, wall_nz), Tangent (tx, 0, tz), Up (0, 1, 0)
        float v_normal = car->velocity.x * wall_nx + car->velocity.z * wall_nz;
        float v_tangent = car->velocity.x * tx + car->velocity.z * tz;
        float v_vertical = car->velocity.y;

        float hit_spd = vec3_length(car->velocity);
        float reg_spd = fmaxf(hit_spd, 2.5f);
        if (reg_spd > car->barrier_hit_speed) {
            car->barrier_hit_speed = reg_spd;
            car->barrier_hit_pos = vec3(proj_x + nx * (sign * (corridor_limit + car_half_extent * 0.90f)),
                                        car->position.y + 0.45f,
                                        proj_z + nz * (sign * (corridor_limit + car_half_extent * 0.90f)));
            car->barrier_hit_normal = vec3(wall_nx, 0.0f, wall_nz);
        }

        // Only resolve collision when vehicle has velocity directed into barrier surface (v_normal < 0)
        if (v_normal < 0.0f) {
            float inward_normal_spd = -v_normal;
            float new_v_normal = 0.0f;
            float new_v_tangent = v_tangent;

            if (inward_normal_spd <= ZERO_BARRIER_GLANCING_MAX_VN) {
                // Low normal momentum: glancing scrape preserves tangential speed while reflecting gently
                new_v_normal = fminf(inward_normal_spd * ZERO_BARRIER_RESTITUTION_GLANCE, ZERO_BARRIER_MAX_REBOUND_GLANCE);
                new_v_tangent = v_tangent * (1.0f - ZERO_BARRIER_FRICTION_GLANCE);

                // Align chassis yaw rate with guardrail tangent to prevent abrupt spinout
                float yaw_align_moment = (wall_nx * fwd.z - wall_nz * fwd.x) * ZERO_BARRIER_ALIGN_TORQUE;
                car->angular_velocity.y = yaw_align_moment;
            } else {
                // High normal momentum: blunt impact absorbs energy with higher deflection and friction
                new_v_normal = inward_normal_spd * ZERO_BARRIER_RESTITUTION_DIRECT;
                new_v_tangent = v_tangent * (1.0f - ZERO_BARRIER_FRICTION_DIRECT);

                float yaw_deflect_moment = (wall_nx * fwd.z - wall_nz * fwd.x) * ZERO_BARRIER_BLUNT_TORQUE;
                car->angular_velocity.y = yaw_deflect_moment;
            }

            // Reconstruct 3D velocity vector preserving vertical dynamics
            car->velocity.x = wall_nx * new_v_normal + tx * new_v_tangent;
            car->velocity.y = v_vertical;
            car->velocity.z = wall_nz * new_v_normal + tz * new_v_tangent;

            car->angular_velocity.x *= 0.65f;
            car->angular_velocity.z *= 0.65f;
        }
    }

    float ground_y = 0.0f;
    if (ground_fn) ground_y = ground_fn(car->position.x, car->position.z, NULL);
    ch_rot = quat_to_mat4(car->orientation);
    Vec3 u_up = vec3(ch_rot.m[4], ch_rot.m[5], ch_rot.m[6]);
    float min_h = (u_up.y < 0.65f) ? (ground_y + 0.38f) : (ground_y + 0.18f);
    if (car->position.y < min_h) {
        car->position.y = min_h;
        if (car->velocity.y < 0.0f) car->velocity.y = 0.0f;
    }
    float max_ceiling = (car->airtime > 0.0f || car->position.y > ground_y + 1.2f) ? (ground_y + 18.0f) : (ground_y + 5.5f);
    float max_vy = (car->airtime > 0.0f || car->position.y > ground_y + 1.2f) ? 22.0f : 12.0f;
    if (car->position.y > max_ceiling) {
        car->position.y = max_ceiling;
        if (car->velocity.y > 0.0f) car->velocity.y = 0.0f;
    }
    if (car->velocity.y > max_vy) car->velocity.y = max_vy;
    if (car->velocity.y < -35.0f) car->velocity.y = -35.0f;
}

void zero_vehicle_update_drift_telemetry(ZeroVehicleEnhanced *car, float dt) {
    if (!car || dt <= 0.0f) return;

    Mat4 ch_rot = quat_to_mat4(car->orientation);
    Vec3 ch_fwd = vec3(ch_rot.m[8], ch_rot.m[9], ch_rot.m[10]);
    Vec3 ch_right = vec3(ch_rot.m[0], ch_rot.m[1], ch_rot.m[2]);

    float speed_ms = vec3_length(car->velocity);
    car->speed_kmh = speed_ms * 3.6f;

    if (speed_ms > 2.0f) {
        float v_fwd = vec3_dot(car->velocity, ch_fwd);
        float v_lat = vec3_dot(car->velocity, ch_right);

        float beta = atan2f(v_lat, v_fwd) * (180.0f / ZERO_PI);
        car->drift_angle = fabsf(beta);

        bool high_angle = (car->drift_angle >= 8.0f);
        bool hb_slide = (car->handbrake && car->speed_kmh > 12.0f);
        car->is_drifting = (car->speed_kmh > 15.0f && (high_angle || hb_slide));
        if (car->is_drifting) {
            car->drift_score += (car->speed_kmh * (car->drift_angle / 15.0f)) * dt;
        }
    } else {
        car->drift_angle = 0.0f;
        car->is_drifting = false;
    }
}

ZeroVehicleEnhanced zero_vehicle_enhanced_create_with_config(Vec3 spawn_pos, Quat spawn_rot, const ZeroVehicleTuningProfile *config) {
    ZeroVehicleEnhanced car;
    memset(&car, 0, sizeof(car));

    ZeroVehicleTuningProfile default_cfg;
    if (!config) {
        default_cfg = zero_vehicle_config_get_apex_coupe();
        config = &default_cfg;
    }
    car.config = *config;

    car.position = spawn_pos;
    float q_mag = quat_dot(spawn_rot, spawn_rot);
    car.orientation = (q_mag > 1e-4f) ? quat_normalize(spawn_rot) : quat_identity();
    Mat4 init_r = quat_to_mat4(car.orientation);
    Mat4 init_t = mat4_translate(car.position);
    car.transform = mat4_mul(init_t, init_r);

    car.mass = config->curb_weight_kg > 0.0f ? config->curb_weight_kg : ZERO_VEHICLE_MASS;
    car.inertia = (config->inertia_tensor.x > 0.0f) ? config->inertia_tensor : vec3(2400.0f, 2600.0f, 650.0f);
    car.inv_inertia = vec3(1.0f / car.inertia.x, 1.0f / car.inertia.y, 1.0f / car.inertia.z);

    float half_width_f = 0.82f;
    float half_width_r = 0.84f;
    float front_z = 1.35f;
    float rear_z = -1.30f;

    // Wheel 0: FL
    car.wheels[0].hardpoint = vec3(-half_width_f, 0.18f, front_z);
    car.wheels[0].is_front = true;
    car.wheels[0].is_drive = false;

    // Wheel 1: FR
    car.wheels[1].hardpoint = vec3(half_width_f, 0.18f, front_z);
    car.wheels[1].is_front = true;
    car.wheels[1].is_drive = false;

    // Wheel 2: RL
    car.wheels[2].hardpoint = vec3(-half_width_r, 0.18f, rear_z);
    car.wheels[2].is_front = false;
    car.wheels[2].is_drive = true;

    // Wheel 3: RR
    car.wheels[3].hardpoint = vec3(half_width_r, 0.18f, rear_z);
    car.wheels[3].is_front = false;
    car.wheels[3].is_drive = true;

    float r_length = config->suspension.rest_length > 0.0f ? config->suspension.rest_length : ZERO_SUSP_REST_LENGTH;
    float t_radius = config->tire.radius > 0.0f ? config->tire.radius : ZERO_TIRE_RADIUS;

    for (int i = 0; i < 4; ++i) {
        car.wheels[i].rest_length = r_length;
        car.wheels[i].spring_stiffness = (i < 2) ? config->suspension.spring_stiffness_front : config->suspension.spring_stiffness_rear;
        if (car.wheels[i].spring_stiffness <= 0.0f) car.wheels[i].spring_stiffness = ZERO_SUSP_SPRING_K;
        car.wheels[i].damping_rate = config->suspension.damper_bump > 0.0f ? config->suspension.damper_bump : ZERO_SUSP_DAMPER_C;
        car.wheels[i].radius = t_radius;
        car.wheels[i].current_length = r_length;
        car.wheels[i].compression = 0.0f;
        car.wheels[i].suspension_velocity = 0.0f;
        car.wheels[i].is_grounded = false;
        car.wheels[i].contact_point = vec3(0.0f, 0.0f, 0.0f);
        car.wheels[i].contact_normal = vec3(0.0f, 1.0f, 0.0f);
        car.wheels[i].steer_angle = 0.0f;
        car.wheels[i].rotation_angle = 0.0f;
        car.wheels[i].angular_velocity = 0.0f;
        car.wheels[i].kappa_filtered = 0.0f;
        car.wheels[i].alpha_filtered = 0.0f;
    }

    car.anti_roll_stiffness_front = config->suspension.anti_roll_front > 0.0f ? config->suspension.anti_roll_front : ZERO_ARB_STIFFNESS_FRONT;
    car.anti_roll_stiffness_rear = config->suspension.anti_roll_rear > 0.0f ? config->suspension.anti_roll_rear : ZERO_ARB_STIFFNESS_REAR;

    car.transmission.current_gear = ZERO_GEAR_1;
    car.transmission.target_gear = ZERO_GEAR_1;
    for (int g = 0; g < 7; ++g) {
        car.transmission.gear_ratios[g] = config->drivetrain.gear_ratios[g];
    }
    car.transmission.final_drive_ratio = config->drivetrain.final_drive_ratio > 0.0f ? config->drivetrain.final_drive_ratio : 3.73f;
    car.transmission.shift_timer = 0.0f;
    car.transmission.shift_lockout_timer = 0.0f;
    car.transmission.torque_cut_factor = 1.0f;
    car.transmission.is_shifting = false;
    car.transmission.reverse_requested = false;

    car.engine_rpm = config->drivetrain.idle_rpm > 0.0f ? config->drivetrain.idle_rpm : ZERO_ENGINE_IDLE_RPM;
    car.engine_torque = 0.0f;
    car.drive_wheel_torque = 0.0f;

    car.aero_drag_coeff = config->aero.drag_coefficient > 0.0f ? config->aero.drag_coefficient : (0.32f * 2.2f);
    car.aero_front_downforce = config->aero.front_downforce_coeff > 0.0f ? config->aero.front_downforce_coeff : 1.15f;
    car.aero_rear_downforce = config->aero.rear_downforce_coeff > 0.0f ? config->aero.rear_downforce_coeff : 1.65f;
    car.aero_diffuser_factor = config->aero.diffuser_suction_coeff > 0.0f ? config->aero.diffuser_suction_coeff : 0.85f;
    car.aero_airbrake_active = 0.0f;

    car.nitro_meter = 1.0f;
    car.is_boosting = false;
    car.is_shockwave = false;
    car.draft_factor = 0.0f;
    car.drift_score = 0.0f;
    car.airtime = 0.0f;
    car.spin_angle = 0.0f;
    car.is_flat_spinning = false;
    car.stunt_reward_timer = 0.0f;
    car.is_barrel_rolling = false;
    car.roll_angle = 0.0f;
    car.barrel_roll_reward_timer = 0.0f;

    car.race_position = 1;

    return car;
}

ZeroVehicleEnhanced zero_vehicle_enhanced_create(Vec3 spawn_pos, Quat spawn_rot) {
    ZeroVehicleTuningProfile default_cfg = zero_vehicle_config_get_apex_coupe();
    return zero_vehicle_enhanced_create_with_config(spawn_pos, spawn_rot, &default_cfg);
}

void zero_vehicle_enhanced_reset(ZeroVehicleEnhanced *car, Vec3 spawn_pos, Quat spawn_rot) {
    if (!car) return;

    car->position = spawn_pos;
    float q_mag = quat_dot(spawn_rot, spawn_rot);
    car->orientation = (q_mag > 1e-4f) ? quat_normalize(spawn_rot) : quat_identity();
    car->velocity = vec3(0.0f, 0.0f, 0.0f);
    car->angular_velocity = vec3(0.0f, 0.0f, 0.0f);
    Mat4 res_r = quat_to_mat4(car->orientation);
    Mat4 res_t = mat4_translate(car->position);
    car->transform = mat4_mul(res_t, res_r);

    car->throttle_input = 0.0f;
    car->brake_input = 0.0f;
    car->steer_input = 0.0f;
    car->handbrake = false;

    car->speed_kmh = 0.0f;
    car->drift_angle = 0.0f;
    car->is_drifting = false;

    car->nitro_meter = 1.0f;
    car->is_boosting = false;
    car->is_shockwave = false;
    car->draft_factor = 0.0f;
    car->drift_score = 0.0f;
    car->airtime = 0.0f;
    car->spin_angle = 0.0f;
    car->is_flat_spinning = false;
    car->stunt_reward_timer = 0.0f;
    car->is_barrel_rolling = false;
    car->roll_angle = 0.0f;
    car->barrel_roll_reward_timer = 0.0f;

    car->transmission.current_gear = ZERO_GEAR_1;
    car->transmission.target_gear = ZERO_GEAR_1;
    car->transmission.shift_timer = 0.0f;
    car->transmission.shift_lockout_timer = 0.0f;
    car->transmission.torque_cut_factor = 1.0f;
    car->transmission.is_shifting = false;
    car->transmission.reverse_requested = false;

    car->engine_rpm = ZERO_ENGINE_IDLE_RPM;
    car->engine_torque = 0.0f;
    car->drive_wheel_torque = 0.0f;
    car->aero_airbrake_active = 0.0f;

    for (int i = 0; i < 4; ++i) {
        car->wheels[i].current_length = ZERO_SUSP_REST_LENGTH;
        car->wheels[i].compression = 0.0f;
        car->wheels[i].suspension_velocity = 0.0f;
        car->wheels[i].is_grounded = false;
        car->wheels[i].steer_angle = 0.0f;
        car->wheels[i].angular_velocity = 0.0f;
        car->wheels[i].rotation_angle = 0.0f;
        car->wheels[i].kappa_filtered = 0.0f;
        car->wheels[i].alpha_filtered = 0.0f;
    }
}

void zero_vehicle_enhanced_update(ZeroVehicleEnhanced *car, float dt, ZeroGroundHeightFn ground_fn) {
    if (!car || dt <= 0.0f) return;

    // Overdrive Nitro & Shockwave consumption & recharge
    if (car->is_boosting && car->nitro_meter > 0.0f) {
        float burn_rate = car->is_shockwave ? 0.38f : 0.24f;
        car->nitro_meter -= burn_rate * dt;
        if (car->nitro_meter <= 0.0f) {
            car->nitro_meter = 0.0f;
            car->is_boosting = false;
            car->is_shockwave = false;
        }
    } else {
        car->is_shockwave = false;
        float recharge = 0.03f;
        if (car->is_drifting && car->speed_kmh > 35.0f) {
            recharge += 0.14f;
        }
        if (car->draft_factor > 0.1f) {
            recharge += 0.18f * car->draft_factor;
        }
        car->nitro_meter = fminf(1.0f, car->nitro_meter + recharge * dt);
    }

    zero_vehicle_update_transmission(car, dt);

    const int sub_steps = 4;
    const float sub_dt = dt / (float)sub_steps;

    for (int step = 0; step < sub_steps; ++step) {
        Mat4 rot_mat = quat_to_mat4(car->orientation);
        Vec3 u_up    = vec3(rot_mat.m[4], rot_mat.m[5], rot_mat.m[6]);
        Vec3 u_fwd   = vec3(rot_mat.m[8], rot_mat.m[9], rot_mat.m[10]);

        float speed_kmh_approx = vec3_length(car->velocity) * 3.6f;
        float speed_factor = speed_kmh_approx / 120.0f;
        if (speed_factor > 1.0f) speed_factor = 1.0f;
        float lock_deg = 24.0f - speed_factor * 12.0f;
        float current_steer = car->steer_input * ZERO_DEG2RAD(lock_deg);

        car->wheels[0].steer_angle = current_steer;
        car->wheels[1].steer_angle = current_steer;
        car->wheels[2].steer_angle = 0.0f;
        car->wheels[3].steer_angle = 0.0f;

        float f_susp_base[4] = {0.0f, 0.0f, 0.0f, 0.0f};

        for (int i = 0; i < 4; ++i) {
            ZeroWheel *w = &car->wheels[i];
            Vec3 r_w = rotate_vector_by_quat(car->orientation, w->hardpoint);
            Vec3 hp_world = vec3_add(car->position, r_w);

            Vec3 ground_norm = vec3(0.0f, 1.0f, 0.0f);
            float ground_y = 0.0f;
            if (ground_fn) {
                ground_y = ground_fn(hp_world.x, hp_world.z, &ground_norm);
            }

            float ray_len = w->rest_length + w->radius;
            float denom_proj = vec3_dot(u_up, ground_norm);
            if (denom_proj < 0.10f) denom_proj = 0.10f;
            float contact_dist = (hp_world.y - ground_y) / denom_proj;

            if (contact_dist < ray_len) {
                w->is_grounded = true;
                float curr_len = contact_dist - w->radius;
                if (curr_len < 0.08f) curr_len = 0.08f;
                if (curr_len > w->rest_length) curr_len = w->rest_length;
                w->current_length = curr_len;

                float compression = w->rest_length - curr_len;
                w->compression = compression;

                Vec3 hp_vel = vec3_add(car->velocity, vec3_cross(car->angular_velocity, r_w));
                float susp_vel = vec3_dot(hp_vel, u_up);
                w->suspension_velocity = susp_vel;

                w->contact_point = vec3_sub(hp_world, vec3_scale(u_up, contact_dist));
                w->contact_normal = ground_norm;

                float r_x = w->hardpoint.x;
                float r_z = w->hardpoint.z;
                float inv_m = 1.0f / car->mass;
                float w_i = inv_m + (r_z * r_z * car->inv_inertia.x) + (r_x * r_x * car->inv_inertia.z);

                float bump_c = car->config.suspension.damper_bump > 0.0f ? car->config.suspension.damper_bump : w->damping_rate;
                float rebound_c = car->config.suspension.damper_rebound > 0.0f ? car->config.suspension.damper_rebound : (w->damping_rate * 1.8f);
                float effective_c = (susp_vel > 0.0f) ? rebound_c : bump_c;

                float spring_f = w->spring_stiffness * compression;
                float bump_stop_travel = w->rest_length * 0.25f;
                if (compression > (w->rest_length - bump_stop_travel)) {
                    float excess = compression - (w->rest_length - bump_stop_travel);
                    float bump_k3 = car->config.suspension.bump_stop_stiffness > 0.0f ? car->config.suspension.bump_stop_stiffness : 45000.0f;
                    spring_f += bump_k3 * (excess * excess * excess);
                }

                float k_term = w->spring_stiffness * sub_dt * sub_dt;
                float c_term = effective_c * sub_dt;
                float xpbd_denom = 1.0f + w_i * (k_term + c_term);

                float raw_force = spring_f - (effective_c * susp_vel);
                float normal_f = raw_force / xpbd_denom;
                if (normal_f < 0.0f) normal_f = 0.0f;

                f_susp_base[i] = normal_f;
            } else {
                w->is_grounded = false;
                w->current_length = w->rest_length;
                w->compression = 0.0f;
                w->suspension_velocity = 0.0f;
                w->contact_point = vec3_sub(hp_world, vec3_scale(u_up, ray_len));
                w->contact_normal = ground_norm;
                f_susp_base[i] = 0.0f;
            }
        }

        float df_front = car->anti_roll_stiffness_front * (car->wheels[0].compression - car->wheels[1].compression);
        float df_rear  = car->anti_roll_stiffness_rear  * (car->wheels[2].compression - car->wheels[3].compression);

        float f_susp[4];
        f_susp[0] = fmaxf(0.0f, f_susp_base[0] + df_front);
        f_susp[1] = fmaxf(0.0f, f_susp_base[1] - df_front);
        f_susp[2] = fmaxf(0.0f, f_susp_base[2] + df_rear);
        f_susp[3] = fmaxf(0.0f, f_susp_base[3] - df_rear);

        Vec3 total_force = vec3(0.0f, -9.81f * car->mass, 0.0f);
        Vec3 total_torque = vec3(0.0f, 0.0f, 0.0f);

        float speed = vec3_length(car->velocity);
        float q = 0.5f * 1.225f * speed * speed;
        float df_per_wheel_front = q * car->aero_front_downforce * 0.25f;
        float df_per_wheel_rear  = q * car->aero_rear_downforce  * 0.25f;

        for (int i = 0; i < 4; ++i) {
            if (!car->wheels[i].is_grounded) continue;
            Vec3 r_w = rotate_vector_by_quat(car->orientation, car->wheels[i].hardpoint);
            Vec3 f_tire = vec3(0.0f, 0.0f, 0.0f);
            float effective_fz = f_susp[i] + (car->wheels[i].is_front ? df_per_wheel_front : df_per_wheel_rear);
            zero_vehicle_apply_brush_tire_friction(car, &car->wheels[i], effective_fz, sub_dt, &f_tire);
            Vec3 f_wheel = vec3_add(vec3_scale(u_up, f_susp[i]), f_tire);
            total_force = vec3_add(total_force, f_wheel);
            total_torque = vec3_add(total_torque, vec3_cross(r_w, f_wheel));
        }

        zero_vehicle_apply_aerodynamics(car, sub_dt, &total_force, &total_torque);

        Vec3 u_right = vec3(rot_mat.m[0], rot_mat.m[1], rot_mat.m[2]);
        float lon_accel = vec3_dot(total_force, u_fwd) / car->mass;
        float pitch_gain = car->config.assist.pitch_squat_gain > 0.0f ? car->config.assist.pitch_squat_gain : 0.015f;
        float max_pitch_tq = car->mass * 0.8f;
        float p_tq = -lon_accel * pitch_gain * car->mass;
        if (p_tq > max_pitch_tq) p_tq = max_pitch_tq;
        if (p_tq < -max_pitch_tq) p_tq = -max_pitch_tq;
        Vec3 pitch_torque = vec3_scale(u_right, p_tq);
        total_torque = vec3_add(total_torque, pitch_torque);

        float lat_accel = vec3_dot(total_force, u_right) / car->mass;
        float roll_gain = car->config.assist.roll_lean_gain > 0.0f ? car->config.assist.roll_lean_gain : 0.025f;
        float max_roll_tq = car->mass * 1.2f;
        float r_tq = lat_accel * roll_gain * car->mass;
        if (r_tq > max_roll_tq) r_tq = max_roll_tq;
        if (r_tq < -max_roll_tq) r_tq = -max_roll_tq;
        Vec3 roll_torque = vec3_scale(u_fwd, r_tq);
        total_torque = vec3_add(total_torque, roll_torque);

        bool grounded = car->wheels[0].is_grounded || car->wheels[1].is_grounded ||
                        car->wheels[2].is_grounded || car->wheels[3].is_grounded;

        // Layer 5: Physical Torque-Vectoring Assist & Steering Moment
        if (grounded) {
            Vec3 fwd_flat = vec3(u_fwd.x, 0.0f, u_fwd.z);
            float fwd_flat_len = vec3_length(fwd_flat);
            if (fwd_flat_len > 1e-4f) {
                fwd_flat = vec3_scale(fwd_flat, 1.0f / fwd_flat_len);
            } else {
                fwd_flat = vec3(0.0f, 0.0f, 1.0f);
            }
            Vec3 right_flat = vec3(-fwd_flat.z, 0.0f, fwd_flat.x);

            float v_fwd = vec3_dot(car->velocity, fwd_flat);
            float v_lat = vec3_dot(car->velocity, right_flat);

            // Modulate lateral slip retention physically: high grip when driving, controlled slide under handbrake
            float slip_retain = car->handbrake ? 0.94f : 0.72f;
            float target_v_lat = v_lat * powf(slip_retain, sub_dt * 30.0f);
            car->velocity.x += right_flat.x * (target_v_lat - v_lat);
            car->velocity.z += right_flat.z * (target_v_lat - v_lat);

            // Assist yaw rate toward Ackermann steering arc
            const float wheelbase = 2.65f;
            float target_yaw_rate = (v_fwd / wheelbase) * tanf(current_steer) * 0.45f;
            float yaw_diff = target_yaw_rate - car->angular_velocity.y;
            float assist_gain = (car->handbrake || car->is_drifting) ? 1400.0f : 3200.0f;
            Vec3 steer_torque = vec3_scale(u_up, yaw_diff * assist_gain);
            total_torque = vec3_add(total_torque, steer_torque);
        }

        Vec3 accel = vec3_scale(total_force, 1.0f / car->mass);
        car->velocity = vec3_add(car->velocity, vec3_scale(accel, sub_dt));

        Vec3 ang_accel = apply_world_inv_inertia(car->orientation, car->inv_inertia, total_torque);
        car->angular_velocity = vec3_add(car->angular_velocity, vec3_scale(ang_accel, sub_dt));

        Vec3 righting_axis = vec3_cross(u_up, vec3(0.0f, 1.0f, 0.0f));
        float righting_len = vec3_length(righting_axis);
        if (righting_len > 1e-4f) {
            Vec3 righting_torque = vec3_scale(righting_axis, car->mass * 18.0f);
            Vec3 righting_ang_accel = apply_world_inv_inertia(car->orientation, car->inv_inertia, righting_torque);
            car->angular_velocity = vec3_add(car->angular_velocity, vec3_scale(righting_ang_accel, sub_dt));
        }

        car->angular_velocity.x = fmaxf(-4.0f, fminf(4.0f, car->angular_velocity.x * 0.96f));
        car->angular_velocity.z = fmaxf(-4.0f, fminf(4.0f, car->angular_velocity.z * 0.96f));

        // Physical upright stabilization (only when grounded and severely inverted/rolled, preventing rollovers without destroying airborne stunts/banking)
        if (grounded && u_up.y < 0.25f) {
            float cur_yaw = atan2f(u_fwd.x, u_fwd.z);
            Quat target_upright = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), cur_yaw);
            car->orientation = quat_slerp(car->orientation, target_upright, fminf(1.0f, sub_dt * 5.0f));
            rot_mat = quat_to_mat4(car->orientation);
            u_up    = vec3(rot_mat.m[4], rot_mat.m[5], rot_mat.m[6]);
            u_fwd   = vec3(rot_mat.m[8], rot_mat.m[9], rot_mat.m[10]);
        }

        // True rigid-body translation integration
        car->position = vec3_add(car->position, vec3_scale(car->velocity, sub_dt));

        // True rigid-body quaternion rotation integration
        Quat spin = {
            car->angular_velocity.x * 0.5f,
            car->angular_velocity.y * 0.5f,
            car->angular_velocity.z * 0.5f,
            0.0f
        };
        Quat dq = quat_mul(spin, car->orientation);
        car->orientation.x += dq.x * sub_dt;
        car->orientation.y += dq.y * sub_dt;
        car->orientation.z += dq.z * sub_dt;
        car->orientation.w += dq.w * sub_dt;
        car->orientation = quat_normalize(car->orientation);

        zero_vehicle_resolve_barrier_collision(car, ground_fn);
    }

    Mat4 rot_mat = quat_to_mat4(car->orientation);
    Mat4 trans_mat = mat4_translate(car->position);
    car->transform = mat4_mul(trans_mat, rot_mat);

    zero_vehicle_update_drift_telemetry(car, dt);

    // Airborne Stunt & Airtime Detection
    bool any_grounded = car->wheels[0].is_grounded || car->wheels[1].is_grounded ||
                        car->wheels[2].is_grounded || car->wheels[3].is_grounded;
    float current_ground_y = 0.0f;
    if (ground_fn) current_ground_y = ground_fn(car->position.x, car->position.z, NULL);
    if (!any_grounded && car->position.y > (current_ground_y + 0.45f)) {
        car->airtime += dt;
        if (fabsf(car->steer_input) > 0.50f && car->handbrake) {
            car->is_flat_spinning = true;
        } else if (car->is_boosting && fabsf(car->steer_input) > 0.35f && !car->is_flat_spinning) {
            car->is_barrel_rolling = true;
        }
        if (car->is_flat_spinning) {
            float spin_deg = (car->steer_input > 0.0f ? 720.0f : -720.0f) * dt;
            car->spin_angle += fabsf(spin_deg);
            float rad = spin_deg * (3.14159265f / 180.0f);
            Quat spin_step = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), rad);
            car->orientation = quat_normalize(quat_mul(spin_step, car->orientation));
            if (car->spin_angle >= 360.0f) {
                car->spin_angle -= 360.0f;
                car->drift_score += 1000.0f;
                car->nitro_meter = 1.0f;
                car->stunt_reward_timer = 2.0f;
            }
        } else if (car->is_barrel_rolling) {
            float roll_deg = (car->steer_input > 0.0f ? 540.0f : -540.0f) * dt;
            car->roll_angle += fabsf(roll_deg);
            float rad = roll_deg * (3.14159265f / 180.0f);
            Quat roll_step = quat_from_axis_angle(vec3(0.0f, 0.0f, 1.0f), rad);
            car->orientation = quat_normalize(quat_mul(car->orientation, roll_step));
            if (car->roll_angle >= 360.0f) {
                car->roll_angle -= 360.0f;
                car->drift_score += 1200.0f;
                car->nitro_meter = 1.0f;
                car->barrel_roll_reward_timer = 2.0f;
            }
        }
    } else {
        if (car->airtime > 0.45f) {
            car->drift_score += car->airtime * 300.0f;
            car->nitro_meter = fminf(1.0f, car->nitro_meter + car->airtime * 0.25f);
        }
        car->airtime = 0.0f;
        car->is_flat_spinning = false;
        car->spin_angle = 0.0f;
        car->is_barrel_rolling = false;
        car->roll_angle = 0.0f;
    }
    if (car->stunt_reward_timer > 0.0f) {
        car->stunt_reward_timer -= dt;
    }
    if (car->barrel_roll_reward_timer > 0.0f) {
        car->barrel_roll_reward_timer -= dt;
    }

    car->speed_kmh = vec3_length(car->velocity) * 3.6f;
    Mat4 final_r = quat_to_mat4(car->orientation);
    Mat4 final_t = mat4_translate(car->position);
    car->transform = mat4_mul(final_t, final_r);

    // Dynamic 4-Wheel Suspension Travel & Chassis Posture
    float avg_comp = 0.25f * (car->wheels[0].compression + car->wheels[1].compression +
                             car->wheels[2].compression + car->wheels[3].compression);
    car->suspension_heave = -avg_comp * 0.85f;

    // Weight transfer pitch: front vs rear compression delta (dive on braking, squat on acceleration)
    float f_comp = 0.5f * (car->wheels[0].compression + car->wheels[1].compression);
    float r_comp = 0.5f * (car->wheels[2].compression + car->wheels[3].compression);
    float susp_pitch = (r_comp - f_comp) / 2.65f;
    car->chassis_pitch = susp_pitch;

    // Chassis roll lean: left vs right compression delta (lean into/out of corners)
    float l_comp = 0.5f * (car->wheels[0].compression + car->wheels[2].compression);
    float rt_comp = 0.5f * (car->wheels[1].compression + car->wheels[3].compression);
    float susp_roll = (l_comp - rt_comp) / 1.66f;
    car->chassis_roll = susp_roll;

    // Front-wheel visual counter-steer into velocity vector during drifts
    Mat4 ch_rot = quat_to_mat4(car->orientation);
    Vec3 ch_fwd = vec3(ch_rot.m[8], ch_rot.m[9], ch_rot.m[10]);
    Vec3 ch_right = vec3(ch_rot.m[0], ch_rot.m[1], ch_rot.m[2]);
    float v_fwd_body = vec3_dot(car->velocity, ch_fwd);
    float v_lat_body = vec3_dot(car->velocity, ch_right);
    float body_slip = (fabsf(v_fwd_body) > 1.5f) ? atan2f(v_lat_body, fabsf(v_fwd_body)) : 0.0f;
    if (car->is_drifting || (fabsf(body_slip) > 0.08f && car->speed_kmh > 15.0f)) {
        float counter_ang = -body_slip * 0.70f;
        car->visual_steer_angle = fmaxf(-0.55f, fminf(0.55f, car->wheels[0].steer_angle + counter_ang));
    } else {
        car->visual_steer_angle = car->wheels[0].steer_angle;
    }

    // Landing bump-stop bottom-out detection
    bool bottomed = false;
    for (int w = 0; w < 4; ++w) {
        if (car->wheels[w].compression > (car->wheels[w].rest_length * 0.45f)) {
            bottomed = true;
            break;
        }
    }
    if (bottomed) {
        car->is_bottomed_out = true;
        car->bottom_out_timer = 0.18f;
    } else if (car->bottom_out_timer > 0.0f) {
        car->bottom_out_timer -= dt;
        if (car->bottom_out_timer <= 0.0f) car->is_bottomed_out = false;
    } else {
        car->is_bottomed_out = false;
    }
}
