#include "zero_net.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <math.h>

#define TEST_ASSERT(cond, msg) do { \
    if (!(cond)) { \
        printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
        exit(1); \
    } else { \
        printf("[PASS] %s\n", msg); \
    } \
} while (0)

static void test_socket_lifecycle(void) {
    ZeroNetSocket sock1, sock2;
    bool ok1 = zero_net_socket_create(&sock1, 0, false);
    TEST_ASSERT(ok1, "Socket 1 created and bound to ephemeral port");
    TEST_ASSERT(sock1.port > 1024, "Socket 1 assigned valid ephemeral port");

    bool ok2 = zero_net_socket_create(&sock2, 0, false);
    TEST_ASSERT(ok2, "Socket 2 created and bound to ephemeral port");
    TEST_ASSERT(sock2.port != sock1.port, "Sockets bound to distinct ports");

    zero_net_socket_destroy(&sock1);
    zero_net_socket_destroy(&sock2);
    TEST_ASSERT(!sock1.is_bound && !sock2.is_bound, "Sockets cleanly closed");
}

static void test_loopback_transmission(void) {
    ZeroNetSocket server, client;
    bool ok_s = zero_net_socket_create(&server, 0, false);
    bool ok_c = zero_net_socket_create(&client, 0, false);
    TEST_ASSERT(ok_s && ok_c, "Server and client sockets initialized");

    struct sockaddr_in srv_addr;
    memset(&srv_addr, 0, sizeof(srv_addr));
    srv_addr.sin_family = AF_INET;
    srv_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    srv_addr.sin_port = htons(server.port);

    // Send Join Request from Client to Server
    ZeroNetHeader hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_JOIN_REQUEST,
        .slot_id = 1,
        .seq = 101,
        .ack = 0
    };
    ZeroNetJoinRequest req = {
        .player_name = "SpeedDemon",
        .car_idx = 0,
        .color_idx = 2
    };

    uint8_t packet[sizeof(hdr) + sizeof(req)];
    memcpy(packet, &hdr, sizeof(hdr));
    memcpy(packet + sizeof(hdr), &req, sizeof(req));

    int sent = zero_net_send(&client, packet, sizeof(packet), &srv_addr);
    TEST_ASSERT(sent == (int)sizeof(packet), "Client sent packet over loopback");

    // Receive on Server
    uint8_t recv_buf[512];
    struct sockaddr_in from_addr;
    int recvd = 0;
    for (int retry = 0; retry < 10 && recvd <= 0; ++retry) {
        recvd = zero_net_recv(&server, recv_buf, sizeof(recv_buf), &from_addr);
    }
    TEST_ASSERT(recvd == (int)sizeof(packet), "Server received exact packet payload");

    ZeroNetHeader *r_hdr = (ZeroNetHeader *)recv_buf;
    TEST_ASSERT(r_hdr->magic == ZERO_NET_MAGIC, "Packet header magic validated");
    TEST_ASSERT(r_hdr->msg_type == ZERO_MSG_JOIN_REQUEST, "Packet message type is JOIN_REQUEST");
    TEST_ASSERT(r_hdr->seq == 101, "Packet sequence number preserved");

    ZeroNetJoinRequest *r_req = (ZeroNetJoinRequest *)(recv_buf + sizeof(ZeroNetHeader));
    TEST_ASSERT(strcmp(r_req->player_name, "SpeedDemon") == 0, "Player name correctly parsed");
    TEST_ASSERT(r_req->color_idx == 2, "Color index correctly parsed");

    // Non-blocking empty receive test
    int empty_recv = zero_net_recv(&server, recv_buf, sizeof(recv_buf), &from_addr);
    TEST_ASSERT(empty_recv == 0, "Non-blocking receive returns 0 when no packets waiting");

    zero_net_socket_destroy(&server);
    zero_net_socket_destroy(&client);
}

static void test_room_code_codec(void) {
    uint32_t ip = (192 << 24) | (168 << 16) | (1 << 8) | 42;
    uint16_t port = ZERO_NET_DEFAULT_PORT + 5;

    char code[8];
    zero_net_encode_room_code(ip, port, code);
    TEST_ASSERT(strlen(code) == 6, "Room code is exactly 6 characters");

    uint32_t dec_ip = 0;
    uint16_t dec_port = 0;
    bool ok = zero_net_decode_room_code(code, &dec_ip, &dec_port);
    TEST_ASSERT(ok, "Room code successfully decoded");
    TEST_ASSERT(dec_port == port, "Decoded port matches original port");
    TEST_ASSERT((dec_ip & 0xFFFF) == (ip & 0xFFFF), "Decoded LAN host IP matches original lower 16 bits");

    // Case-insensitivity test
    char lower_code[8];
    for (int i = 0; i < 6; ++i) {
        lower_code[i] = (code[i] >= 'A' && code[i] <= 'Z') ? (code[i] + 32) : code[i];
    }
    lower_code[6] = '\0';
    uint32_t lower_ip = 0;
    uint16_t lower_port = 0;
    bool lower_ok = zero_net_decode_room_code(lower_code, &lower_ip, &lower_port);
    TEST_ASSERT(lower_ok && lower_port == port, "Room code decoding is case-insensitive");
}

static void test_entity_interpolation(void) {
    ZeroNetEntityInterpolator interp;
    zero_net_interpolator_init(&interp, 0.060f); // 60ms jitter buffer

    ZeroNetVehicleState s0, s1;
    memset(&s0, 0, sizeof(s0));
    memset(&s1, 0, sizeof(s1));

    s0.pos_x = 0.0f; s0.pos_y = 0.0f; s0.pos_z = 0.0f;
    s0.vel_x = 100.0f; s0.vel_y = 0.0f; s0.vel_z = 0.0f;
    s0.rot_x = 0.0f; s0.rot_y = 0.0f; s0.rot_z = 0.0f; s0.rot_w = 1.0f;
    s0.speed_kmh = 100.0f;
    s0.spline_t = 0.10f;

    s1.pos_x = 10.0f; s1.pos_y = 0.0f; s1.pos_z = 0.0f;
    s1.vel_x = 100.0f; s1.vel_y = 0.0f; s1.vel_z = 0.0f;
    s1.rot_x = 0.0f; s1.rot_y = 0.0f; s1.rot_z = 0.0f; s1.rot_w = 1.0f;
    s1.speed_kmh = 100.0f;
    s1.spline_t = 0.20f;

    zero_net_interpolator_push(&interp, &s0, 100); // at t = 100ms
    zero_net_interpolator_push(&interp, &s1, 200); // at t = 200ms

    // Sample at current time t = 210ms with 60ms delay -> target time = 150ms (exact midpoint)
    ZeroNetVehicleState sampled;
    bool sampled_ok = zero_net_interpolator_sample(&interp, 210, &sampled);
    TEST_ASSERT(sampled_ok, "Interpolator successfully sampled midway state");

    float dist_from_mid = fabsf(sampled.pos_x - 5.0f);
    TEST_ASSERT(dist_from_mid < 0.001f, "Position interpolated with high precision at midpoint");

    float spline_delta = fabsf(sampled.spline_t - 0.15f);
    TEST_ASSERT(spline_delta < 0.001f, "Spline t coordinate smoothly interpolated");

    // Sample beyond latest with extrapolation/clamping
    ZeroNetVehicleState late_sampled;
    bool late_ok = zero_net_interpolator_sample(&interp, 300, &late_sampled);
    TEST_ASSERT(late_ok, "Interpolator gracefully handles future extrapolation");
    TEST_ASSERT(fabsf(late_sampled.pos_x - 10.0f) < 0.001f, "Late sampling clamped smoothly to latest snapshot");
}

static void test_match_combo_and_member_controls(void) {
    ZeroNetSocket server, client;
    zero_net_socket_create(&server, 0, false);
    zero_net_socket_create(&client, 0, false);

    struct sockaddr_in srv_addr;
    memset(&srv_addr, 0, sizeof(srv_addr));
    srv_addr.sin_family = AF_INET;
    srv_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    srv_addr.sin_port = htons(server.port);

    // Test Lobby Sync with Time of Day, Lap Count, AI fill, and Slot Type
    ZeroNetHeader hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_LOBBY_UPDATE,
        .slot_id = 0,
        .seq = 202,
        .ack = 0
    };
    ZeroNetLobbySync sync;
    memset(&sync, 0, sizeof(sync));
    sync.track_idx = 1;         // Sunset Ridge
    sync.time_of_day_idx = 2;   // Midnight Neon
    sync.lap_count = 5;         // 5 Laps Pro
    sync.ai_fill_count = 2;     // 2 AI Bots
    sync.slots[1].slot_type = 1; // Bot
    sync.slots[2].slot_type = 2; // Locked

    uint8_t pkt[sizeof(hdr) + sizeof(sync)];
    memcpy(pkt, &hdr, sizeof(hdr));
    memcpy(pkt + sizeof(hdr), &sync, sizeof(sync));

    zero_net_send(&client, pkt, sizeof(pkt), &srv_addr);

    uint8_t rx[512];
    struct sockaddr_in from;
    int recvd = 0;
    for (int i = 0; i < 10 && recvd <= 0; ++i) {
        recvd = zero_net_recv(&server, rx, sizeof(rx), &from);
    }
    TEST_ASSERT(recvd == (int)sizeof(pkt), "Server received full lobby sync with match combo");

    ZeroNetLobbySync *r_sync = (ZeroNetLobbySync *)(rx + sizeof(ZeroNetHeader));
    TEST_ASSERT(r_sync->track_idx == 1, "Track index synchronized");
    TEST_ASSERT(r_sync->time_of_day_idx == 2, "Time of Day synchronized (Midnight Neon)");
    TEST_ASSERT(r_sync->lap_count == 5, "Lap count synchronized (5 Laps)");
    TEST_ASSERT(r_sync->ai_fill_count == 2, "AI fill count synchronized");
    TEST_ASSERT(r_sync->slots[1].slot_type == 1, "Slot 1 type synchronized (AI Bot)");
    TEST_ASSERT(r_sync->slots[2].slot_type == 2, "Slot 2 type synchronized (Locked)");

    // Test Host Member Kick
    ZeroNetHeader k_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_KICK_PLAYER,
        .slot_id = 2,
        .seq = 203,
        .ack = 0
    };
    ZeroNetKickNotification k_notif;
    snprintf(k_notif.reason, sizeof(k_notif.reason), "Disruptive driving");

    uint8_t k_pkt[sizeof(k_hdr) + sizeof(k_notif)];
    memcpy(k_pkt, &k_hdr, sizeof(k_hdr));
    memcpy(k_pkt + sizeof(k_hdr), &k_notif, sizeof(k_notif));

    zero_net_send(&server, k_pkt, sizeof(k_pkt), &from);

    int k_recvd = 0;
    for (int i = 0; i < 10 && k_recvd <= 0; ++i) {
        k_recvd = zero_net_recv(&client, rx, sizeof(rx), &from);
    }
    TEST_ASSERT(k_recvd == (int)sizeof(k_pkt), "Client received kick packet");

    ZeroNetHeader *r_khdr = (ZeroNetHeader *)rx;
    TEST_ASSERT(r_khdr->msg_type == ZERO_MSG_KICK_PLAYER, "Kick packet message type verified");
    ZeroNetKickNotification *r_knotif = (ZeroNetKickNotification *)(rx + sizeof(ZeroNetHeader));
    TEST_ASSERT(strcmp(r_knotif->reason, "Disruptive driving") == 0, "Kick reason correctly delivered");

    zero_net_socket_destroy(&server);
    zero_net_socket_destroy(&client);
}

int main(void) {
    printf("=== RUNNING ZERO ENGINE MULTIPLAYER NETWORKING TESTS ===\n");
    test_socket_lifecycle();
    test_loopback_transmission();
    test_room_code_codec();
    test_entity_interpolation();
    test_match_combo_and_member_controls();
    printf("=== ALL ZERO ENGINE MULTIPLAYER TESTS PASSED ===\n");
    return 0;
}
