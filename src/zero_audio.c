#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "zero_audio.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <dlfcn.h>
#include <time.h>

#define ZERO_PI 3.14159265358979323846f
#define ZERO_TWO_PI 6.28318530717958647692f

/* Dynamic ALSA opaque types and constants (self-contained, no asoundlib.h) */
typedef void snd_pcm_t;
typedef long snd_pcm_sframes_t;
typedef unsigned long snd_pcm_uframes_t;

#define SND_PCM_STREAM_PLAYBACK 0
#define SND_PCM_ACCESS_RW_INTERLEAVED 3
#define SND_PCM_FORMAT_S16_LE 2

typedef int (*snd_pcm_open_t)(snd_pcm_t **pcm, const char *name, int stream, int mode);
typedef int (*snd_pcm_set_params_t)(snd_pcm_t *pcm, int format, int access, unsigned int channels, unsigned int rate, int soft_resample, unsigned int latency);
typedef snd_pcm_sframes_t (*snd_pcm_writei_t)(snd_pcm_t *pcm, const void *buffer, snd_pcm_uframes_t size);
typedef int (*snd_pcm_recover_t)(snd_pcm_t *pcm, int err, int silent);
typedef int (*snd_pcm_close_t)(snd_pcm_t *pcm);
typedef const char *(*snd_strerror_t)(int errnum);

static snd_pcm_open_t alsa_pcm_open = NULL;
static snd_pcm_set_params_t alsa_pcm_set_params = NULL;
static snd_pcm_writei_t alsa_pcm_writei = NULL;
static snd_pcm_recover_t alsa_pcm_recover = NULL;
static snd_pcm_close_t alsa_pcm_close = NULL;
static snd_strerror_t alsa_strerror = NULL;

/* Precomputed BPF filter coefficients for tire squeal (fc = 1350 Hz, Q = 6.0, fs = 44100 Hz) */
static float s_tire_b0 = 0.0f;
static float s_tire_a1 = 0.0f;
static float s_tire_a2 = 0.0f;
static bool s_tire_coeffs_ready = false;

static void zero_audio_init_tire_coeffs(void) {
    if (s_tire_coeffs_ready) return;
    float omega = ZERO_TWO_PI * 1350.0f / (float)ZERO_AUDIO_SAMPLE_RATE;
    float sin_w = sinf(omega);
    float cos_w = cosf(omega);
    float alpha = sin_w / (2.0f * 6.0f);
    float a0 = 1.0f + alpha;

    s_tire_b0 = (sin_w * 0.5f) / a0;
    s_tire_a1 = (-2.0f * cos_w) / a0;
    s_tire_a2 = (1.0f - alpha) / a0;
    s_tire_coeffs_ready = true;
}

static inline float zero_audio_xorshift32(uint32_t *state) {
    uint32_t x = *state;
    if (x == 0) x = 0x12345678;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return ((float)(int32_t)x) * (1.0f / 2147483648.0f);
}

static inline float zero_audio_smoothstep(float edge0, float edge1, float x) {
    if (x <= edge0) return 0.0f;
    if (x >= edge1) return 1.0f;
    float t = (x - edge0) / (edge1 - edge0);
    return t * t * (3.0f - 2.0f * t);
}

/* Background audio playback thread for ALSA and PIPE streaming */
static void *zero_audio_playback_thread(void *user_data) {
    ZeroAudioEngine *audio = (ZeroAudioEngine *)user_data;
    const uint32_t chunk_size = 1024;
    int16_t chunk[1024];

    while (audio->is_running) {
        zero_audio_synthesize_buffer(audio, chunk, chunk_size);

        if (audio->backend == ZERO_AUDIO_BACKEND_ALSA && audio->alsa_handle && alsa_pcm_writei) {
            snd_pcm_sframes_t frames = alsa_pcm_writei(audio->alsa_handle, chunk, chunk_size);
            if (frames < 0) {
                if (alsa_pcm_recover) {
                    alsa_pcm_recover(audio->alsa_handle, (int)frames, 1);
                }
            }
        } else if (audio->backend == ZERO_AUDIO_BACKEND_PIPE && audio->pipe_file) {
            size_t written = fwrite(chunk, sizeof(int16_t), chunk_size, audio->pipe_file);
            if (written < chunk_size) {
                break;
            }
            fflush(audio->pipe_file);
        } else {
            struct timespec ts;
            ts.tv_sec = 0;
            ts.tv_nsec = 20000000L; /* 20 ms */
            nanosleep(&ts, NULL);
        }
    }
    return NULL;
}

bool zero_audio_init(ZeroAudioEngine *audio, bool force_software) {
    if (!audio) return false;
    memset(audio, 0, sizeof(ZeroAudioEngine));

    if (pthread_mutex_init(&audio->lock, NULL) != 0) {
        return false;
    }

    zero_audio_init_tire_coeffs();

    audio->noise_seed = 0x12345678;
    audio->master_volume = 1.0f;
    audio->is_muted = false;
    audio->params.engine_rpm = 1000.0f;
    audio->params.throttle = 0.0f;
    audio->params.tire_slip_ratio = 0.0f;
    audio->params.vehicle_speed_kmh = 0.0f;
    audio->is_running = true;

    if (force_software) {
        audio->backend = ZERO_AUDIO_BACKEND_SOFTWARE;
        return true;
    }

    /* Primary: Dynamic ALSA */
    void *alsa_lib = dlopen("libasound.so.2", RTLD_LAZY);
    if (alsa_lib) {
        alsa_pcm_open = (snd_pcm_open_t)dlsym(alsa_lib, "snd_pcm_open");
        alsa_pcm_set_params = (snd_pcm_set_params_t)dlsym(alsa_lib, "snd_pcm_set_params");
        alsa_pcm_writei = (snd_pcm_writei_t)dlsym(alsa_lib, "snd_pcm_writei");
        alsa_pcm_recover = (snd_pcm_recover_t)dlsym(alsa_lib, "snd_pcm_recover");
        alsa_pcm_close = (snd_pcm_close_t)dlsym(alsa_lib, "snd_pcm_close");
        alsa_strerror = (snd_strerror_t)dlsym(alsa_lib, "snd_strerror");

        if (alsa_pcm_open && alsa_pcm_set_params && alsa_pcm_writei &&
            alsa_pcm_recover && alsa_pcm_close) {
            snd_pcm_t *pcm = NULL;
            int err = alsa_pcm_open(&pcm, "default", SND_PCM_STREAM_PLAYBACK, 0);
            if (err == 0 && pcm) {
                err = alsa_pcm_set_params(pcm, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                                         1, ZERO_AUDIO_SAMPLE_RATE, 1, 50000);
                if (err == 0) {
                    audio->backend = ZERO_AUDIO_BACKEND_ALSA;
                    audio->alsa_handle = (void *)pcm;
                    audio->alsa_lib = alsa_lib;
                    if (pthread_create(&audio->thread, NULL, zero_audio_playback_thread, audio) == 0) {
                        return true;
                    }
                    alsa_pcm_close(pcm);
                    audio->alsa_handle = NULL;
                } else {
                    alsa_pcm_close(pcm);
                }
            }
        }
        dlclose(alsa_lib);
        alsa_lib = NULL;
    }

    /* Secondary: Direct Audio Pipe fallback (aplay) */
    FILE *pipe = popen("aplay -q -r 44100 -f S16_LE -c 1 -t raw", "w");
    if (pipe) {
        audio->backend = ZERO_AUDIO_BACKEND_PIPE;
        audio->pipe_file = pipe;
        if (pthread_create(&audio->thread, NULL, zero_audio_playback_thread, audio) == 0) {
            return true;
        }
        pclose(pipe);
        audio->pipe_file = NULL;
    }

    /* Tertiary: Software Ring Buffer */
    audio->backend = ZERO_AUDIO_BACKEND_SOFTWARE;
    return true;
}

void zero_audio_shutdown(ZeroAudioEngine *audio) {
    if (!audio) return;

    if (audio->is_running) {
        audio->is_running = false;

        if (audio->backend == ZERO_AUDIO_BACKEND_ALSA || audio->backend == ZERO_AUDIO_BACKEND_PIPE) {
            if (audio->thread) {
                pthread_join(audio->thread, NULL);
                audio->thread = 0;
            }
        }

        if (audio->alsa_handle && alsa_pcm_close) {
            alsa_pcm_close(audio->alsa_handle);
            audio->alsa_handle = NULL;
        }

        if (audio->alsa_lib) {
            dlclose(audio->alsa_lib);
            audio->alsa_lib = NULL;
        }

        if (audio->pipe_file) {
            pclose(audio->pipe_file);
            audio->pipe_file = NULL;
        }

        if (audio->bgm_file) {
            fclose(audio->bgm_file);
            audio->bgm_file = NULL;
        }

        pthread_mutex_destroy(&audio->lock);
    }
}

void zero_audio_update_params(ZeroAudioEngine *audio, const ZeroAudioParams *params) {
    if (!audio || !audio->is_running || !params) return;

    pthread_mutex_lock(&audio->lock);
    audio->params.engine_rpm = params->engine_rpm;
    audio->params.throttle = params->throttle;
    audio->params.tire_slip_ratio = params->tire_slip_ratio;
    audio->params.vehicle_speed_kmh = params->vehicle_speed_kmh;
    audio->params.is_boosting = params->is_boosting;
    audio->params.draft_factor = params->draft_factor;

    if (params->trigger_shift_pop) {
        audio->params.trigger_shift_pop = true;
    }
    if (params->trigger_menu_beep) {
        audio->params.trigger_menu_beep = true;
    }
    if (params->trigger_countdown_red) {
        audio->params.trigger_countdown_red = true;
    }
    if (params->trigger_countdown_green) {
        audio->params.trigger_countdown_green = true;
    }
    if (params->trigger_crash) {
        audio->params.trigger_crash = true;
        audio->params.crash_intensity = params->crash_intensity;
    }
    if (params->trigger_takedown) {
        audio->params.trigger_takedown = true;
    }
    if (params->trigger_near_miss) {
        audio->params.trigger_near_miss = true;
    }
    if (params->trigger_hyper_drift) {
        audio->params.trigger_hyper_drift = true;
    }
    if (params->trigger_shockwave) {
        audio->params.trigger_shockwave = true;
    }
    if (params->trigger_airtime_stunt) {
        audio->params.trigger_airtime_stunt = true;
    }
    if (params->trigger_turbo_bov) {
        audio->params.trigger_turbo_bov = true;
    }
    if (params->trigger_ramp_launch) {
        audio->params.trigger_ramp_launch = true;
    }
    pthread_mutex_unlock(&audio->lock);
}

bool zero_audio_play_bgm(ZeroAudioEngine *audio, const char *filepath, float volume, bool loop) {
    if (!audio || !filepath) return false;

    FILE *f = fopen(filepath, "rb");
    if (!f) return false;

    char riff[4];
    uint32_t riff_size = 0;
    char wave[4];
    if (fread(riff, 1, 4, f) != 4 || memcmp(riff, "RIFF", 4) != 0 ||
        fread(&riff_size, 4, 1, f) != 1 ||
        fread(wave, 1, 4, f) != 4 || memcmp(wave, "WAVE", 4) != 0) {
        fclose(f);
        return false;
    }

    int channels = 2;
    uint32_t data_start = 0;
    uint32_t data_len = 0;

    while (!feof(f)) {
        char cid[4];
        uint32_t csz = 0;
        if (fread(cid, 1, 4, f) != 4 || fread(&csz, 4, 1, f) != 1) {
            break;
        }
        if (memcmp(cid, "fmt ", 4) == 0) {
            uint16_t fmt_tag = 0;
            uint16_t n_chan = 0;
            uint32_t s_rate = 0;
            if (fread(&fmt_tag, 2, 1, f) == 1 &&
                fread(&n_chan, 2, 1, f) == 1 &&
                fread(&s_rate, 4, 1, f) == 1) {
                channels = (int)n_chan;
            }
            if (csz > 8) {
                fseek(f, (long)(csz - 8), SEEK_CUR);
            }
        } else if (memcmp(cid, "data", 4) == 0) {
            data_start = (uint32_t)ftell(f);
            data_len = csz;
            break;
        } else {
            fseek(f, (long)csz, SEEK_CUR);
        }
    }

    if (data_start == 0 || data_len == 0) {
        fclose(f);
        return false;
    }

    pthread_mutex_lock(&audio->lock);
    if (audio->bgm_file) {
        fclose(audio->bgm_file);
        audio->bgm_file = NULL;
    }
    audio->bgm_file = f;
    audio->bgm_data_start = data_start;
    audio->bgm_data_length = data_len;
    audio->bgm_bytes_read = 0;
    audio->bgm_channels = (channels > 0) ? channels : 2;
    audio->bgm_volume = volume;
    audio->bgm_loop = loop;
    audio->bgm_playing = true;
    fseek(audio->bgm_file, (long)data_start, SEEK_SET);
    pthread_mutex_unlock(&audio->lock);

    return true;
}

void zero_audio_stop_bgm(ZeroAudioEngine *audio) {
    if (!audio) return;
    pthread_mutex_lock(&audio->lock);
    if (audio->bgm_file) {
        fclose(audio->bgm_file);
        audio->bgm_file = NULL;
    }
    audio->bgm_playing = false;
    audio->bgm_bytes_read = 0;
    pthread_mutex_unlock(&audio->lock);
}

void zero_audio_set_bgm_volume(ZeroAudioEngine *audio, float volume) {
    if (!audio) return;
    pthread_mutex_lock(&audio->lock);
    audio->bgm_volume = volume;
    pthread_mutex_unlock(&audio->lock);
}

void zero_audio_synthesize_buffer(ZeroAudioEngine *audio, int16_t *out_samples, uint32_t sample_count) {
    if (!audio || !audio->is_running || sample_count == 0) return;

    pthread_mutex_lock(&audio->lock);

    /* Latch one-shot audio triggers */
    if (audio->params.trigger_shift_pop) {
        audio->pop_timer = 0.12f;
        audio->pop_phase = 0.0f;
        audio->params.trigger_shift_pop = false;
    }
    if (audio->params.trigger_crash) {
        audio->crash_timer = 0.38f;
        audio->crash_phase = 0.0f;
        audio->crash_gain = (audio->params.crash_intensity > 0.05f) ? audio->params.crash_intensity : 1.0f;
        if (audio->crash_gain > 2.0f) audio->crash_gain = 2.0f;
        audio->params.trigger_crash = false;
    }
    if (audio->params.trigger_menu_beep) {
        audio->sfx_type = ZERO_SFX_MENU_BEEP;
        audio->sfx_timer = 0.08f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_menu_beep = false;
    }
    if (audio->params.trigger_countdown_red) {
        audio->sfx_type = ZERO_SFX_COUNTDOWN_RED;
        audio->sfx_timer = 0.25f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_countdown_red = false;
    }
    if (audio->params.trigger_countdown_green) {
        audio->sfx_type = ZERO_SFX_COUNTDOWN_GREEN;
        audio->sfx_timer = 0.65f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_countdown_green = false;
    }
    if (audio->params.trigger_takedown) {
        audio->sfx_type = ZERO_SFX_TAKEDOWN;
        audio->sfx_timer = 0.50f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_takedown = false;
    }
    if (audio->params.trigger_near_miss) {
        audio->sfx_type = ZERO_SFX_NEAR_MISS;
        audio->sfx_timer = 0.35f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_near_miss = false;
    }
    if (audio->params.trigger_hyper_drift) {
        audio->sfx_type = ZERO_SFX_HYPER_DRIFT;
        audio->sfx_timer = 0.40f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_hyper_drift = false;
    }
    if (audio->params.trigger_shockwave) {
        audio->sfx_type = ZERO_SFX_SHOCKWAVE;
        audio->sfx_timer = 0.55f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_shockwave = false;
    }
    if (audio->params.trigger_airtime_stunt) {
        audio->sfx_type = ZERO_SFX_AIRTIME_STUNT;
        audio->sfx_timer = 0.50f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_airtime_stunt = false;
    }
    if (audio->params.trigger_turbo_bov) {
        audio->sfx_type = ZERO_SFX_TURBO_BOV;
        audio->sfx_timer = 0.42f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_turbo_bov = false;
    }
    if (audio->params.trigger_ramp_launch) {
        audio->sfx_type = ZERO_SFX_RAMP_LAUNCH;
        audio->sfx_timer = 0.48f;
        audio->sfx_phase = 0.0f;
        audio->params.trigger_ramp_launch = false;
    }

    const float sample_rate = (float)ZERO_AUDIO_SAMPLE_RATE;
    const float dt = 1.0f / sample_rate;

    /* Snapshot continuous parameters */
    float rpm = audio->params.engine_rpm;
    if (rpm < 500.0f) rpm = 500.0f;
    if (rpm > 10000.0f) rpm = 10000.0f;

    float throttle = audio->params.throttle;
    if (throttle < 0.0f) throttle = 0.0f;
    if (throttle > 1.0f) throttle = 1.0f;

    float tire_slip = fabsf(audio->params.tire_slip_ratio);
    float speed_kmh = audio->params.vehicle_speed_kmh;
    if (speed_kmh < 0.0f) speed_kmh = 0.0f;

    float master_vol = audio->master_volume;
    bool is_muted = audio->is_muted;

    /* Engine model constants: f_fire = (RPM / 60) * 4 for V8 */
    float f_fire = (rpm / 60.0f) * 4.0f;
    float dphi_engine = f_fire * dt;

    /* Engine throttle-modulated resonant lowpass cutoff */
    float fc_engine = 320.0f + 3280.0f * throttle + 800.0f * (rpm / 7500.0f);
    if (audio->params.is_boosting) {
        fc_engine *= audio->params.is_shockwave ? 0.28f : 0.42f; /* Adrenaline low-pass filter muffling */
    }
    if (fc_engine < 100.0f) fc_engine = 100.0f;
    if (fc_engine > 18000.0f) fc_engine = 18000.0f;
    float wc_eng = ZERO_TWO_PI * fc_engine * dt;
    float alpha_eng = wc_eng / (1.0f + wc_eng);

    /* Wind model parameters: fc = 180 + v_kmh * 4.5 */
    float fc_wind = 180.0f + speed_kmh * 4.5f;
    if (fc_wind < 100.0f) fc_wind = 100.0f;
    if (fc_wind > 18000.0f) fc_wind = 18000.0f;
    float wc_wind = ZERO_TWO_PI * fc_wind * dt;
    float alpha_wind = wc_wind / (1.0f + wc_wind);

    float wind_norm = speed_kmh / 220.0f;
    float wind_power = wind_norm * wind_norm;
    if (wind_power > 1.0f) wind_power = 1.0f;
    float wind_gain = wind_power * 0.35f;

    /* Tire squeal modulation */
    float tire_slip_gain = zero_audio_smoothstep(0.12f, 0.55f, tire_slip);
    float speed_ms = speed_kmh * (1.0f / 3.6f);
    float speed_factor = (speed_ms >= 4.0f) ? 1.0f : (speed_ms / 4.0f);
    float tire_base_gain = tire_slip_gain * speed_factor;

    for (uint32_t i = 0; i < sample_count; ++i) {
        /* 1. Multi-harmonic V8 Engine Roar */
        audio->engine_phase += dphi_engine;
        if (audio->engine_phase >= 2.0f) {
            audio->engine_phase -= 2.0f;
        }

        float phi1 = fmodf(audio->engine_phase, 1.0f);
        float w_saw1 = 2.0f * phi1 - 1.0f;

        float phi2 = fmodf(audio->engine_phase * 2.0f, 1.0f);
        float w_pulse = (phi2 < 0.38f) ? 1.0f : -1.0f;

        float phi3 = fmodf(audio->engine_phase * 3.0f, 1.0f);
        float w_saw3 = 2.0f * phi3 - 1.0f;

        float phi_sub = audio->engine_phase * 0.5f;
        float w_sub = 2.0f * phi_sub - 1.0f;

        float s_eng_raw = 0.45f * w_saw1 + 0.25f * w_pulse + 0.18f * w_saw3 + 0.12f * w_sub;

        audio->engine_lpf_state += alpha_eng * (s_eng_raw - audio->engine_lpf_state);
        if (isnan(audio->engine_lpf_state) || isinf(audio->engine_lpf_state)) {
            audio->engine_lpf_state = 0.0f;
        }
        float s_engine = audio->engine_lpf_state;

        /* Gear mesh whine overtone */
        float whine_hz = f_fire * 3.5f;
        audio->gear_whine_phase += whine_hz * dt;
        if (audio->gear_whine_phase >= 1.0f) audio->gear_whine_phase -= 1.0f;
        float whine = sinf(ZERO_TWO_PI * audio->gear_whine_phase) * 0.05f * throttle;
        s_engine += whine;

        /* Twin-turbo spool whistle under sustained throttle */
        if (throttle > 0.6f) {
            audio->turbo_spool = fminf(1.0f, audio->turbo_spool + dt * 0.6f);
        } else {
            audio->turbo_spool = fmaxf(0.0f, audio->turbo_spool - dt * 0.8f);
        }
        float turbo_hz = 1200.0f + audio->turbo_spool * 2400.0f;
        audio->turbo_phase += turbo_hz * dt;
        if (audio->turbo_phase >= 1.0f) audio->turbo_phase -= 1.0f;
        float s_turbo = sinf(ZERO_TWO_PI * audio->turbo_phase) * audio->turbo_spool * 0.04f;
        s_engine += s_turbo;

        /* 2. Lateral Tire Slip Squeal */
        float x_tire = zero_audio_xorshift32(&audio->noise_seed);
        float y_tire = s_tire_b0 * (x_tire - audio->tire_bpf_x2)
                     - s_tire_a1 * audio->tire_bpf_y1
                     - s_tire_a2 * audio->tire_bpf_y2;

        audio->tire_bpf_x2 = audio->tire_bpf_x1;
        audio->tire_bpf_x1 = x_tire;
        audio->tire_bpf_y2 = audio->tire_bpf_y1;
        audio->tire_bpf_y1 = y_tire;

        if (isnan(y_tire) || isinf(y_tire)) {
            y_tire = 0.0f;
            audio->tire_bpf_y1 = 0.0f;
            audio->tire_bpf_y2 = 0.0f;
        }

        float tremolo_t = (float)(audio->ring_write_pos % ZERO_AUDIO_SAMPLE_RATE) * dt;
        float tremolo = 1.0f + 0.25f * sinf(ZERO_TWO_PI * 32.0f * tremolo_t);

        /* Stick-slip intermittent chirp oscillation */
        float stick_slip_freq = 85.0f + tire_slip * 220.0f;
        audio->stick_slip_phase += stick_slip_freq * dt;
        if (audio->stick_slip_phase >= 1.0f) audio->stick_slip_phase -= 1.0f;
        float stick_slip_am = 0.75f + 0.25f * sinf(ZERO_TWO_PI * audio->stick_slip_phase);

        float s_tire = y_tire * tire_base_gain * tremolo * stick_slip_am;

        /* 3. Aerodynamic Wind Noise & Slipstream Drafting */
        float x_wind = zero_audio_xorshift32(&audio->noise_seed);
        audio->wind_lpf_state += alpha_wind * (x_wind - audio->wind_lpf_state);
        if (isnan(audio->wind_lpf_state) || isinf(audio->wind_lpf_state)) {
            audio->wind_lpf_state = 0.0f;
        }
        float effective_wind_gain = wind_gain + audio->params.draft_factor * 0.40f;
        float s_wind = audio->wind_lpf_state * effective_wind_gain;

        /* 3b. Ramanujan Overdrive Rocket Jet Turbine Sound */
        float s_boost = 0.0f;
        if (audio->params.is_boosting) {
            float boost_mult = audio->params.is_shockwave ? 1.45f : 1.0f;
            audio->boost_phase += ZERO_TWO_PI * (audio->params.is_shockwave ? 2240.0f : 1680.0f) * dt;
            if (audio->boost_phase >= ZERO_TWO_PI) {
                audio->boost_phase -= ZERO_TWO_PI;
            }
            float b_whine = sinf(audio->boost_phase) * 0.22f + sinf(audio->boost_phase * 1.5f) * 0.12f;
            float b_roar = zero_audio_xorshift32(&audio->noise_seed) * 0.38f;
            s_boost = (b_whine + b_roar) * 0.65f * boost_mult;
        }

        /* 4. Gear Shift Pop / Backfire */
        float s_pop = 0.0f;
        if (audio->pop_timer > 0.0f) {
            float t_pop = 0.12f - audio->pop_timer;
            float env_pop = expf(-t_pop / 0.025f);
            audio->pop_phase += ZERO_TWO_PI * 85.0f * dt;
            if (audio->pop_phase >= ZERO_TWO_PI) {
                audio->pop_phase -= ZERO_TWO_PI;
            }
            float pop_noise = zero_audio_xorshift32(&audio->noise_seed);
            s_pop = env_pop * (sinf(audio->pop_phase) * 0.6f + pop_noise * 0.4f) * 0.8f;

            audio->pop_timer -= dt;
            if (audio->pop_timer <= 0.0f) {
                audio->pop_timer = 0.0f;
            }
        }

        /* 5. UI Countdown Chimes and Menu Beeps */
        float s_sfx = 0.0f;
        if (audio->sfx_timer > 0.0f) {
            if (audio->sfx_type == ZERO_SFX_MENU_BEEP) {
                float t_sfx = 0.08f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.035f);
                s_sfx = sinf(audio->sfx_phase) * env * 0.5f;
                audio->sfx_phase += ZERO_TWO_PI * 880.0f * dt;
            } else if (audio->sfx_type == ZERO_SFX_COUNTDOWN_RED) {
                float t_sfx = 0.25f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.08f) * (1.0f - (t_sfx / 0.25f));
                if (env < 0.0f) env = 0.0f;
                s_sfx = sinf(audio->sfx_phase) * env * 0.6f;
                audio->sfx_phase += ZERO_TWO_PI * 440.0f * dt;
            } else if (audio->sfx_type == ZERO_SFX_COUNTDOWN_GREEN) {
                float t_sfx = 0.65f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.18f) * (1.0f - (t_sfx / 0.65f));
                if (env < 0.0f) env = 0.0f;
                float p1 = audio->sfx_phase;
                float triad = sinf(p1) + 0.8f * sinf(p1 * 1.25f) + 0.7f * sinf(p1 * 1.5f);
                s_sfx = (triad * (1.0f / 2.5f)) * env * 0.7f;
                audio->sfx_phase += ZERO_TWO_PI * 880.0f * dt;
            } else if (audio->sfx_type == ZERO_SFX_TAKEDOWN) {
                /* Arcade Impact Slam + Brass Chime: 520Hz ascending to 1040Hz + sub boom */
                float t_sfx = 0.50f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.12f) * (1.0f - (t_sfx / 0.50f));
                if (env < 0.0f) env = 0.0f;
                float freq = 320.0f + 720.0f * (t_sfx / 0.50f);
                audio->sfx_phase += ZERO_TWO_PI * freq * dt;
                float p = audio->sfx_phase;
                float chord = sinf(p) + 0.7f * sinf(p * 1.5f) + 0.5f * sinf(p * 2.0f);
                float sub_boom = sinf(ZERO_TWO_PI * 65.0f * t_sfx) * expf(-t_sfx / 0.08f) * 0.8f;
                s_sfx = ((chord * 0.4f) + sub_boom) * env * 0.85f;
            } else if (audio->sfx_type == ZERO_SFX_NEAR_MISS) {
                /* Supersonic Doppler Razor Whoosh: 1400Hz gliding to 700Hz */
                float t_sfx = 0.35f - audio->sfx_timer;
                float env = sinf((t_sfx / 0.35f) * 3.14159265f);
                float freq = 1450.0f - 850.0f * (t_sfx / 0.35f);
                audio->sfx_phase += ZERO_TWO_PI * freq * dt;
                float nz = zero_audio_xorshift32(&audio->noise_seed);
                s_sfx = (sinf(audio->sfx_phase) * 0.55f + nz * 0.45f) * env * 0.65f;
            } else if (audio->sfx_type == ZERO_SFX_HYPER_DRIFT) {
                /* Hyper Drift High-Octane Synthesizer Chime (Ascending triad arpeggio: 660Hz -> 880Hz -> 1320Hz) */
                float t_sfx = 0.40f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.14f) * (1.0f - (t_sfx / 0.40f));
                if (env < 0.0f) env = 0.0f;
                float step = floorf(t_sfx * 12.0f);
                float f_arp = 660.0f * powf(1.5f, fmodf(step, 3.0f));
                audio->sfx_phase += ZERO_TWO_PI * f_arp * dt;
                float chime = sinf(audio->sfx_phase) + 0.4f * sinf(audio->sfx_phase * 2.0f);
                s_sfx = chime * env * 0.70f;
            } else if (audio->sfx_type == ZERO_SFX_SHOCKWAVE) {
                /* Nitro Shockwave Sub-Bass Detonation & Supersonic Pulse */
                float t_sfx = 0.55f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.16f) * (1.0f - (t_sfx / 0.55f));
                if (env < 0.0f) env = 0.0f;
                float f_sub = 140.0f - 105.0f * (t_sfx / 0.55f);
                audio->sfx_phase += ZERO_TWO_PI * f_sub * dt;
                float sub_boom = sinf(audio->sfx_phase);
                float nz = zero_audio_xorshift32(&audio->noise_seed);
                float pulse = sinf(audio->sfx_phase * 16.0f) * expf(-t_sfx / 0.04f);
                s_sfx = (sub_boom * 0.65f + nz * 0.25f + pulse * 0.40f) * env * 0.95f;
            } else if (audio->sfx_type == ZERO_SFX_AIRTIME_STUNT) {
                /* 360 Flat Spin / Airborne Stunt Triumph Fanfare (C5 -> E5 -> G5 -> C6) */
                float t_sfx = 0.50f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.18f) * (1.0f - (t_sfx / 0.50f));
                if (env < 0.0f) env = 0.0f;
                int step = (int)floorf(t_sfx * 16.0f);
                if (step > 3) step = 3;
                float notes[4] = { 523.25f, 659.25f, 783.99f, 1046.50f };
                audio->sfx_phase += ZERO_TWO_PI * notes[step] * dt;
                float chime = sinf(audio->sfx_phase) + 0.35f * sinf(audio->sfx_phase * 2.0f);
                s_sfx = chime * env * 0.75f;
            } else if (audio->sfx_type == ZERO_SFX_TURBO_BOV) {
                /* Twin-Scroll Turbo Pneumatic Flutter & Surge (Sutututu / Blow-off Valve) */
                float t_sfx = 0.42f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.14f) * (1.0f - (t_sfx / 0.42f));
                if (env < 0.0f) env = 0.0f;
                float flutter = 0.5f + 0.5f * sinf(ZERO_TWO_PI * 18.0f * t_sfx);
                float f_whistle = 2600.0f - 1200.0f * (t_sfx / 0.42f);
                audio->sfx_phase += ZERO_TWO_PI * f_whistle * dt;
                float nz = zero_audio_xorshift32(&audio->noise_seed);
                float whistle = sinf(audio->sfx_phase);
                s_sfx = (whistle * 0.40f + nz * 0.60f) * flutter * env * 0.72f;
            } else if (audio->sfx_type == ZERO_SFX_RAMP_LAUNCH) {
                /* Supersonic Ramp Launch: Hydraulic suspension pop + rising pitch jet whoosh (180Hz -> 850Hz) */
                float t_sfx = 0.48f - audio->sfx_timer;
                float env = expf(-t_sfx / 0.16f) * (1.0f - (t_sfx / 0.48f));
                if (env < 0.0f) env = 0.0f;
                float f_launch = 180.0f + 670.0f * (t_sfx / 0.48f);
                audio->sfx_phase += ZERO_TWO_PI * f_launch * dt;
                float nz = zero_audio_xorshift32(&audio->noise_seed);
                float pop = sinf(ZERO_TWO_PI * 75.0f * t_sfx) * expf(-t_sfx / 0.05f) * 0.75f;
                float whoosh = sinf(audio->sfx_phase) * 0.45f + nz * 0.35f;
                s_sfx = (pop + whoosh) * env * 0.88f;
            }

            if (audio->sfx_phase >= ZERO_TWO_PI * 4.0f) {
                audio->sfx_phase -= ZERO_TWO_PI * 4.0f;
            }

            audio->sfx_timer -= dt;
            if (audio->sfx_timer <= 0.0f) {
                audio->sfx_timer = 0.0f;
                audio->sfx_type = ZERO_SFX_NONE;
            }
        }

        /* 6. Dynamic Collision Metal Crunch / Grind Synthesizer */
        float s_crash = 0.0f;
        if (audio->crash_timer > 0.0f) {
            float t_crash = 0.38f - audio->crash_timer;
            float env_thud = expf(-t_crash / 0.060f);
            float env_grind = expf(-t_crash / 0.160f);
            audio->crash_phase += ZERO_TWO_PI * (80.0f + 1600.0f * env_thud) * dt;
            if (audio->crash_phase >= ZERO_TWO_PI * 4.0f) {
                audio->crash_phase -= ZERO_TWO_PI * 4.0f;
            }
            float c_noise = zero_audio_xorshift32(&audio->noise_seed);
            float thud = sinf(audio->crash_phase) * env_thud * 0.90f;
            float grind = c_noise * env_grind * 0.80f;
            s_crash = (thud + grind) * audio->crash_gain;

            audio->crash_timer -= dt;
            if (audio->crash_timer <= 0.0f) {
                audio->crash_timer = 0.0f;
            }
        }

        /* 7. Background Music Streaming Track */
        float s_bgm = 0.0f;
        if (audio->bgm_playing && audio->bgm_file) {
            int16_t bgm_samp[2] = {0, 0};
            size_t n_read = fread(bgm_samp, sizeof(int16_t), (size_t)audio->bgm_channels, audio->bgm_file);
            if (n_read == (size_t)audio->bgm_channels) {
                audio->bgm_bytes_read += (uint32_t)(n_read * sizeof(int16_t));
                float mono = (audio->bgm_channels == 2) ?
                             0.5f * (float)(bgm_samp[0] + bgm_samp[1]) :
                             (float)bgm_samp[0];
                s_bgm = (mono / 32768.0f) * audio->bgm_volume;
            } else {
                if (audio->bgm_loop) {
                    fseek(audio->bgm_file, (long)audio->bgm_data_start, SEEK_SET);
                    audio->bgm_bytes_read = 0;
                } else {
                    audio->bgm_playing = false;
                }
            }
        }

        /* 8. Master Mixer with Hyperbolic Tangent Soft-Clipping Saturation */
        float mix = s_engine * 0.50f
                  + s_tire * 0.40f
                  + s_wind * 0.30f
                  + s_boost * 0.55f
                  + s_pop * 0.45f
                  + s_sfx * 0.55f
                  + s_crash * 0.70f
                  + s_bgm * 0.45f;

        float sat = tanhf(mix);
        if (is_muted) {
            sat = 0.0f;
        }

        float final_sample = sat * master_vol * 32000.0f;
        if (final_sample > 32767.0f) final_sample = 32767.0f;
        if (final_sample < -32767.0f) final_sample = -32767.0f;
        int16_t sample_i16 = (int16_t)final_sample;

        if (out_samples) {
            out_samples[i] = sample_i16;
        }

        audio->ring_buffer[audio->ring_write_pos] = sample_i16;
        audio->ring_write_pos = (audio->ring_write_pos + 1) % ZERO_AUDIO_RING_BUFFER_SIZE;
    }

    pthread_mutex_unlock(&audio->lock);
}
