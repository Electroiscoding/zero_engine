#include "zero_net.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>

static const char BASE32_ALPHABET[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";

static inline float net_clampf(float v, float mn, float mx) {
    return v < mn ? mn : (v > mx ? mx : v);
}

static inline float net_lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

bool zero_net_socket_create(ZeroNetSocket *sock, uint16_t port, bool allow_broadcast) {
    if (!sock) return false;
    memset(sock, 0, sizeof(*sock));

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return false;

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        close(fd);
        return false;
    }

    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#ifdef SO_REUSEPORT
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
#endif

    if (allow_broadcast) {
        int bc = 1;
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &bc, sizeof(bc));
        sock->is_broadcast = true;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return false;
    }

    socklen_t addr_len = sizeof(addr);
    if (getsockname(fd, (struct sockaddr *)&addr, &addr_len) == 0) {
        sock->port = ntohs(addr.sin_port);
    } else {
        sock->port = port;
    }

    sock->fd = fd;
    sock->is_bound = true;
    return true;
}

void zero_net_socket_destroy(ZeroNetSocket *sock) {
    if (sock && sock->is_bound && sock->fd >= 0) {
        close(sock->fd);
        sock->fd = -1;
        sock->is_bound = false;
    }
}

int zero_net_send(ZeroNetSocket *sock, const void *data, size_t len, const struct sockaddr_in *dest) {
    if (!sock || !sock->is_bound || sock->fd < 0 || !data || !dest) return -1;
    ssize_t sent = sendto(sock->fd, data, len, 0, (const struct sockaddr *)dest, sizeof(*dest));
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
    return (int)sent;
}

int zero_net_recv(ZeroNetSocket *sock, void *buffer, size_t max_len, struct sockaddr_in *sender) {
    if (!sock || !sock->is_bound || sock->fd < 0 || !buffer || !sender) return -1;
    socklen_t from_len = sizeof(*sender);
    ssize_t r = recvfrom(sock->fd, buffer, max_len, 0, (struct sockaddr *)sender, &from_len);
    if (r < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        return -1;
    }
    return (int)r;
}

void zero_net_encode_room_code(uint32_t ipv4, uint16_t port, char out_code[8]) {
    /* Pack lower 16 bits of IP and 14 bits of port offset into 30 bits (6 chars Base32) */
    uint32_t ip_part = ipv4 & 0xFFFF;
    uint32_t port_part = (port >= ZERO_NET_DEFAULT_PORT) ? (port - ZERO_NET_DEFAULT_PORT) & 0x3FFF : (port & 0x3FFF);
    uint32_t val = (ip_part << 14) | port_part;

    for (int i = 5; i >= 0; --i) {
        out_code[i] = BASE32_ALPHABET[val & 0x1F];
        val >>= 5;
    }
    out_code[6] = '\0';
}

bool zero_net_decode_room_code(const char in_code[8], uint32_t *out_ipv4, uint16_t *out_port) {
    if (!in_code || !out_ipv4 || !out_port) return false;
    size_t len = strlen(in_code);
    if (len < 6) return false;

    uint32_t val = 0;
    for (int i = 0; i < 6; ++i) {
        char c = in_code[i];
        if (c >= 'a' && c <= 'z') c -= ('a' - 'A');
        const char *p = strchr(BASE32_ALPHABET, c);
        if (!p) return false;
        val = (val << 5) | (uint32_t)(p - BASE32_ALPHABET);
    }

    uint32_t port_part = val & 0x3FFF;
    uint32_t ip_part = (val >> 14) & 0xFFFF;

    *out_ipv4 = (192 << 24) | (168 << 16) | ip_part;
    *out_port = (uint16_t)(ZERO_NET_DEFAULT_PORT + port_part);
    return true;
}

void zero_net_ip_to_string(uint32_t ipv4, char out_str[16]) {
    struct in_addr in;
    in.s_addr = htonl(ipv4);
    const char *s = inet_ntop(AF_INET, &in, out_str, 16);
    if (!s) snprintf(out_str, 16, "0.0.0.0");
}

uint32_t zero_net_string_to_ip(const char *ip_str) {
    if (!ip_str) return 0;
    struct in_addr in;
    if (inet_pton(AF_INET, ip_str, &in) != 1) return 0;
    return ntohl(in.s_addr);
}

void zero_net_interpolator_init(ZeroNetEntityInterpolator *interp, float delay_sec) {
    if (!interp) return;
    memset(interp, 0, sizeof(*interp));
    interp->interpolation_delay_sec = (delay_sec > 0.01f) ? delay_sec : 0.060f;
}

void zero_net_interpolator_push(ZeroNetEntityInterpolator *interp, const ZeroNetVehicleState *state, uint32_t now_ms) {
    if (!interp || !state) return;
    int idx = interp->write_idx;
    interp->snapshots[idx].state = *state;
    interp->snapshots[idx].recv_time_ms = now_ms;
    interp->write_idx = (idx + 1) % 8;
    if (interp->count < 8) interp->count++;
}

bool zero_net_interpolator_sample(ZeroNetEntityInterpolator *interp, uint32_t current_time_ms, ZeroNetVehicleState *out_state) {
    if (!interp || interp->count == 0 || !out_state) return false;

    uint32_t delay_ms = (uint32_t)(interp->interpolation_delay_sec * 1000.0f);
    uint32_t target_time = (current_time_ms > delay_ms) ? (current_time_ms - delay_ms) : 0;

    if (interp->count == 1) {
        int latest_idx = (interp->write_idx - 1 + 8) % 8;
        *out_state = interp->snapshots[latest_idx].state;
        return true;
    }

    int s0 = -1, s1 = -1;
    for (int i = 0; i < interp->count - 1; ++i) {
        int idx0 = (interp->write_idx - interp->count + i + 8) % 8;
        int idx1 = (interp->write_idx - interp->count + i + 1 + 8) % 8;
        uint32_t t0 = interp->snapshots[idx0].recv_time_ms;
        uint32_t t1 = interp->snapshots[idx1].recv_time_ms;
        if (target_time >= t0 && target_time <= t1) {
            s0 = idx0;
            s1 = idx1;
            break;
        }
    }

    if (s0 < 0 || s1 < 0) {
        int latest_idx = (interp->write_idx - 1 + 8) % 8;
        *out_state = interp->snapshots[latest_idx].state;
        return true;
    }

    ZeroNetRemoteSnapshot *snap0 = &interp->snapshots[s0];
    ZeroNetRemoteSnapshot *snap1 = &interp->snapshots[s1];
    float denom = (float)(snap1->recv_time_ms - snap0->recv_time_ms);
    float alpha = (denom > 0.001f) ? ((float)(target_time - snap0->recv_time_ms) / denom) : 0.0f;
    alpha = net_clampf(alpha, 0.0f, 1.0f);

    Vec3 p0 = vec3(snap0->state.pos_x, snap0->state.pos_y, snap0->state.pos_z);
    Vec3 p1 = vec3(snap1->state.pos_x, snap1->state.pos_y, snap1->state.pos_z);
    Vec3 p_interp = vec3_lerp(p0, p1, alpha);
    out_state->pos_x = p_interp.x;
    out_state->pos_y = p_interp.y;
    out_state->pos_z = p_interp.z;

    Vec3 v0 = vec3(snap0->state.vel_x, snap0->state.vel_y, snap0->state.vel_z);
    Vec3 v1 = vec3(snap1->state.vel_x, snap1->state.vel_y, snap1->state.vel_z);
    Vec3 v_interp = vec3_lerp(v0, v1, alpha);
    out_state->vel_x = v_interp.x;
    out_state->vel_y = v_interp.y;
    out_state->vel_z = v_interp.z;

    Quat q0 = {snap0->state.rot_x, snap0->state.rot_y, snap0->state.rot_z, snap0->state.rot_w};
    Quat q1 = {snap1->state.rot_x, snap1->state.rot_y, snap1->state.rot_z, snap1->state.rot_w};
    Quat q_interp = quat_slerp(q0, q1, alpha);
    out_state->rot_x = q_interp.x;
    out_state->rot_y = q_interp.y;
    out_state->rot_z = q_interp.z;
    out_state->rot_w = q_interp.w;

    out_state->speed_kmh = net_lerpf(snap0->state.speed_kmh, snap1->state.speed_kmh, alpha);
    out_state->engine_rpm = net_lerpf(snap0->state.engine_rpm, snap1->state.engine_rpm, alpha);
    out_state->drift_angle = net_lerpf(snap0->state.drift_angle, snap1->state.drift_angle, alpha);
    out_state->spline_t = net_lerpf(snap0->state.spline_t, snap1->state.spline_t, alpha);
    out_state->gear = snap1->state.gear;
    out_state->is_drifting = snap1->state.is_drifting;
    out_state->is_boosting = snap1->state.is_boosting;
    return true;
}
