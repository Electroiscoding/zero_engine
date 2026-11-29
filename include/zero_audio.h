#ifndef ZERO_AUDIO_H
#define ZERO_AUDIO_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <pthread.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZERO_AUDIO_SAMPLE_RATE 44100
#define ZERO_AUDIO_RING_BUFFER_SIZE 32768

#define ZERO_SFX_NONE 0
#define ZERO_SFX_MENU_BEEP 1
#define ZERO_SFX_COUNTDOWN_RED 2
#define ZERO_SFX_COUNTDOWN_GREEN 3
#define ZERO_SFX_TAKEDOWN 4
#define ZERO_SFX_NEAR_MISS 5
#define ZERO_SFX_HYPER_DRIFT 6
#define ZERO_SFX_SHOCKWAVE 7
#define ZERO_SFX_AIRTIME_STUNT 8
#define ZERO_SFX_TURBO_BOV 9
#define ZERO_SFX_RAMP_LAUNCH 10

typedef enum ZeroAudioBackend {
    ZERO_AUDIO_BACKEND_ALSA = 0,
    ZERO_AUDIO_BACKEND_PIPE,
    ZERO_AUDIO_BACKEND_SOFTWARE
} ZeroAudioBackend;

typedef struct ZeroAudioParams {
    float engine_rpm;
    float throttle;
    float tire_slip_ratio;
    float vehicle_speed_kmh;
    bool trigger_shift_pop;
    bool trigger_menu_beep;
    bool trigger_countdown_red;
    bool trigger_countdown_green;
    bool trigger_crash;
    float crash_intensity;
    bool is_boosting;
    bool is_shockwave;
    float draft_factor;
    bool trigger_takedown;
    bool trigger_near_miss;
    bool trigger_hyper_drift;
    bool trigger_shockwave;
    bool trigger_airtime_stunt;
    bool trigger_turbo_bov;
    bool trigger_ramp_launch;
} ZeroAudioParams;

typedef struct ZeroAudioEngine {
    ZeroAudioBackend backend;
    bool is_running;
    pthread_t thread;
    pthread_mutex_t lock;
    void *alsa_handle;
    void *alsa_lib;
    FILE *pipe_file;
    int16_t ring_buffer[ZERO_AUDIO_RING_BUFFER_SIZE];
    uint32_t ring_write_pos;
    uint32_t ring_read_pos;
    float engine_phase;
    float engine_phase_harm[5];
    float gear_whine_phase;
    float turbo_phase;
    float turbo_spool;
    float stick_slip_phase;
    float engine_lpf_state;
    uint32_t noise_seed;
    float tire_bpf_x1, tire_bpf_x2, tire_bpf_y1, tire_bpf_y2;
    float wind_lpf_state;
    float boost_phase;
    float sfx_phase;
    float sfx_timer;
    int sfx_type;
    float pop_timer;
    float pop_phase;
    float crash_timer;
    float crash_phase;
    float crash_gain;
    ZeroAudioParams params;
    float master_volume;
    bool is_muted;
    FILE *bgm_file;
    uint32_t bgm_data_start;
    uint32_t bgm_data_length;
    uint32_t bgm_bytes_read;
    int bgm_channels;
    float bgm_volume;
    bool bgm_playing;
    bool bgm_loop;
} ZeroAudioEngine;

bool zero_audio_init(ZeroAudioEngine *audio, bool force_software);
void zero_audio_shutdown(ZeroAudioEngine *audio);
void zero_audio_update_params(ZeroAudioEngine *audio, const ZeroAudioParams *params);
void zero_audio_synthesize_buffer(ZeroAudioEngine *audio, int16_t *out_samples, uint32_t sample_count);
bool zero_audio_play_bgm(ZeroAudioEngine *audio, const char *filepath, float volume, bool loop);
void zero_audio_stop_bgm(ZeroAudioEngine *audio);
void zero_audio_set_bgm_volume(ZeroAudioEngine *audio, float volume);

#ifdef __cplusplus
}
#endif

#endif /* ZERO_AUDIO_H */
