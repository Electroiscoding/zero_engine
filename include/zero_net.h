#ifndef ZERO_NET_H
#define ZERO_NET_H

#include "zero_math.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZERO_NET_MAGIC 0x5A45524FU
#define ZERO_NET_PROTOCOL_VERSION 1
#define ZERO_NET_DEFAULT_PORT 27015
#define ZERO_NET_MAX_CLIENTS 4
#define ZERO_NET_MAX_PACKET_SIZE 1024
#define ZERO_NET_DISCOVERY_PORT 27015

typedef enum ZeroNetMsgType {
    ZERO_MSG_DISCOVERY_PING = 1,
    ZERO_MSG_DISCOVERY_PONG,
    ZERO_MSG_JOIN_REQUEST,
    ZERO_MSG_JOIN_ACCEPT,
    ZERO_MSG_JOIN_REJECT,
    ZERO_MSG_LOBBY_UPDATE,
    ZERO_MSG_PLAYER_READY,
    ZERO_MSG_START_COUNTDOWN,
    ZERO_MSG_CLIENT_INPUT,
    ZERO_MSG_WORLD_SNAPSHOT,
    ZERO_MSG_VEHICLE_EVENT,
    ZERO_MSG_RACE_FINISH,
    ZERO_MSG_HEARTBEAT,
    ZERO_MSG_DISCONNECT,
    ZERO_MSG_KICK_PLAYER
} ZeroNetMsgType;

typedef struct __attribute__((packed)) ZeroNetHeader {
    uint32_t magic;
    uint16_t version;
    uint8_t  msg_type;
    uint8_t  slot_id;
    uint32_t seq;
    uint32_t ack;
} ZeroNetHeader;

typedef struct __attribute__((packed)) ZeroNetDiscoveryPong {
    char     room_name[32];
    char     room_code[8];
    uint8_t  player_count;
    uint8_t  max_players;
    uint8_t  track_idx;
    uint8_t  state;
} ZeroNetDiscoveryPong;

typedef struct __attribute__((packed)) ZeroNetJoinRequest {
    char     player_name[32];
    uint8_t  car_idx;
    uint8_t  color_idx;
} ZeroNetJoinRequest;

typedef struct __attribute__((packed)) ZeroNetJoinAccept {
    uint8_t  assigned_slot;
    uint8_t  track_idx;
    uint8_t  time_of_day_idx;
    uint8_t  lap_count;
    char     room_code[8];
} ZeroNetJoinAccept;

typedef struct __attribute__((packed)) ZeroNetKickNotification {
    char     reason[64];
} ZeroNetKickNotification;

typedef struct __attribute__((packed)) ZeroNetLobbySlot {
    char     name[32];
    uint8_t  slot_id;
    uint8_t  car_idx;
    uint8_t  color_idx;
    uint8_t  is_ready;
    uint8_t  is_connected;
    uint8_t  slot_type; // 0 = Open/Human, 1 = AI Bot, 2 = Locked
    uint16_t ping_ms;
} ZeroNetLobbySlot;

typedef struct __attribute__((packed)) ZeroNetLobbySync {
    uint8_t          player_count;
    uint8_t          track_idx;
    uint8_t          time_of_day_idx;
    uint8_t          lap_count;
    uint8_t          ai_fill_count;
    uint8_t          countdown_active;
    float            countdown_timer;
    ZeroNetLobbySlot slots[ZERO_NET_MAX_CLIENTS];
} ZeroNetLobbySync;

typedef struct __attribute__((packed)) ZeroNetClientInput {
    uint32_t input_seq;
    float    steer;
    float    throttle;
    float    brake;
    uint8_t  handbrake;
    uint8_t  nitro;
} ZeroNetClientInput;

typedef struct __attribute__((packed)) ZeroNetVehicleState {
    float    pos_x, pos_y, pos_z;
    float    vel_x, vel_y, vel_z;
    float    rot_x, rot_y, rot_z, rot_w;
    float    speed_kmh;
    float    engine_rpm;
    int8_t   gear;
    uint8_t  is_drifting;
    uint8_t  is_boosting;
    float    drift_angle;
    float    spline_t;
} ZeroNetVehicleState;

typedef struct __attribute__((packed)) ZeroNetWorldSnapshot {
    uint32_t           server_tick;
    uint32_t           timestamp_ms;
    ZeroNetVehicleState cars[ZERO_NET_MAX_CLIENTS];
} ZeroNetWorldSnapshot;

typedef struct ZeroNetSocket {
    int      fd;
    uint16_t port;
    bool     is_bound;
    bool     is_broadcast;
} ZeroNetSocket;

typedef struct ZeroNetRemoteSnapshot {
    ZeroNetVehicleState state;
    uint32_t            recv_time_ms;
} ZeroNetRemoteSnapshot;

typedef struct ZeroNetEntityInterpolator {
    ZeroNetRemoteSnapshot snapshots[8];
    int                   count;
    int                   write_idx;
    float                 interpolation_delay_sec;
} ZeroNetEntityInterpolator;

/* Core Socket API */
bool zero_net_socket_create(ZeroNetSocket *sock, uint16_t port, bool allow_broadcast);
void zero_net_socket_destroy(ZeroNetSocket *sock);
int  zero_net_send(ZeroNetSocket *sock, const void *data, size_t len, const struct sockaddr_in *dest);
int  zero_net_recv(ZeroNetSocket *sock, void *buffer, size_t max_len, struct sockaddr_in *sender);

/* Room Code & IP Utilities */
void zero_net_encode_room_code(uint32_t ipv4, uint16_t port, char out_code[8]);
bool zero_net_decode_room_code(const char in_code[8], uint32_t *out_ipv4, uint16_t *out_port);
void zero_net_ip_to_string(uint32_t ipv4, char out_str[16]);
uint32_t zero_net_string_to_ip(const char *ip_str);

/* Entity Interpolation API */
void zero_net_interpolator_init(ZeroNetEntityInterpolator *interp, float delay_sec);
void zero_net_interpolator_push(ZeroNetEntityInterpolator *interp, const ZeroNetVehicleState *state, uint32_t now_ms);
bool zero_net_interpolator_sample(ZeroNetEntityInterpolator *interp, uint32_t current_time_ms, ZeroNetVehicleState *out_state);

#ifdef __cplusplus
}
#endif

#endif /* ZERO_NET_H */
