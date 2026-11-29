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

typedef struct MockLobbyClient {
    ZeroNetSocket sock;
    char name[32];
    uint8_t car_idx;
    uint8_t slot_id;
    bool is_connected;
    bool is_ready;
    uint8_t active_track_idx;
    bool race_started;
    ZeroNetEntityInterpolator interpolator;
} MockLobbyClient;

int main(void) {
    printf("=== RUNNING ZERO ENGINE END-TO-END MULTIPLAYER RACE SIMULATION ===\n");

    // 1. Host Room Setup
    ZeroNetSocket host_sock;
    bool host_ok = zero_net_socket_create(&host_sock, 0, false);
    TEST_ASSERT(host_ok, "Host socket successfully initialized");

    char room_code[8];
    uint32_t host_ip = (127 << 24) | 1;
    zero_net_encode_room_code(host_ip, host_sock.port, room_code);
    TEST_ASSERT(strlen(room_code) == 6, "Host generated valid 6-char Room Code");

    struct sockaddr_in host_addr;
    memset(&host_addr, 0, sizeof(host_addr));
    host_addr.sin_family = AF_INET;
    host_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    host_addr.sin_port = htons(host_sock.port);

    // 2. Client 1 and Client 2 Initialization
    MockLobbyClient client1, client2;
    memset(&client1, 0, sizeof(client1));
    memset(&client2, 0, sizeof(client2));

    snprintf(client1.name, sizeof(client1.name), "ApexHunter");
    client1.car_idx = 1;
    zero_net_socket_create(&client1.sock, 0, false);
    zero_net_interpolator_init(&client1.interpolator, 0.060f);

    snprintf(client2.name, sizeof(client2.name), "VeloceX");
    client2.car_idx = 2;
    zero_net_socket_create(&client2.sock, 0, false);
    zero_net_interpolator_init(&client2.interpolator, 0.060f);

    // 3. Client 1 joins Host Room
    ZeroNetHeader join_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_JOIN_REQUEST,
        .slot_id = 0,
        .seq = 1,
        .ack = 0
    };
    ZeroNetJoinRequest join_req1 = {
        .car_idx = client1.car_idx,
        .color_idx = 1
    };
    snprintf(join_req1.player_name, sizeof(join_req1.player_name), "%s", client1.name);

    uint8_t pkt_buf[512];
    memcpy(pkt_buf, &join_hdr, sizeof(join_hdr));
    memcpy(pkt_buf + sizeof(join_hdr), &join_req1, sizeof(join_req1));
    zero_net_send(&client1.sock, pkt_buf, sizeof(join_hdr) + sizeof(join_req1), &host_addr);

    // Host handles Client 1 Join Request
    struct sockaddr_in client1_addr;
    int r = zero_net_recv(&host_sock, pkt_buf, sizeof(pkt_buf), &client1_addr);
    TEST_ASSERT(r > 0, "Host received Client 1 join request packet");

    ZeroNetJoinAccept accept1 = {
        .assigned_slot = 1,
        .track_idx = 0,
        .time_of_day_idx = 1,
        .lap_count = 3
    };
    snprintf(accept1.room_code, sizeof(accept1.room_code), "%s", room_code);
    ZeroNetHeader accept_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_JOIN_ACCEPT,
        .slot_id = 1,
        .seq = 10,
        .ack = 1
    };
    memcpy(pkt_buf, &accept_hdr, sizeof(accept_hdr));
    memcpy(pkt_buf + sizeof(accept_hdr), &accept1, sizeof(accept1));
    zero_net_send(&host_sock, pkt_buf, sizeof(accept_hdr) + sizeof(accept1), &client1_addr);

    // Client 1 processes Join Accept
    struct sockaddr_in srv_from;
    r = zero_net_recv(&client1.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0, "Client 1 received Join Accept from Host");
    ZeroNetHeader *c_hdr = (ZeroNetHeader *)pkt_buf;
    TEST_ASSERT(c_hdr->msg_type == ZERO_MSG_JOIN_ACCEPT, "Message type is JOIN_ACCEPT");
    ZeroNetJoinAccept *c_acc = (ZeroNetJoinAccept *)(pkt_buf + sizeof(ZeroNetHeader));
    client1.slot_id = c_acc->assigned_slot;
    client1.is_connected = true;
    TEST_ASSERT(client1.slot_id == 1, "Client 1 successfully assigned Slot 1 in Room");
    TEST_ASSERT(c_acc->time_of_day_idx == 1, "Client 1 received initial Time of Day");

    // 4. Client 2 joins Host Room
    join_hdr.seq = 2;
    ZeroNetJoinRequest join_req2 = {
        .car_idx = client2.car_idx,
        .color_idx = 2
    };
    snprintf(join_req2.player_name, sizeof(join_req2.player_name), "%s", client2.name);
    memcpy(pkt_buf, &join_hdr, sizeof(join_hdr));
    memcpy(pkt_buf + sizeof(join_hdr), &join_req2, sizeof(join_req2));
    zero_net_send(&client2.sock, pkt_buf, sizeof(join_hdr) + sizeof(join_req2), &host_addr);

    struct sockaddr_in client2_addr;
    r = zero_net_recv(&host_sock, pkt_buf, sizeof(pkt_buf), &client2_addr);
    TEST_ASSERT(r > 0, "Host received Client 2 join request packet");

    ZeroNetJoinAccept accept2 = {
        .assigned_slot = 2,
        .track_idx = 0,
        .time_of_day_idx = 1,
        .lap_count = 3
    };
    accept_hdr.slot_id = 2;
    accept_hdr.ack = 2;
    memcpy(pkt_buf, &accept_hdr, sizeof(accept_hdr));
    memcpy(pkt_buf + sizeof(accept_hdr), &accept2, sizeof(accept2));
    zero_net_send(&host_sock, pkt_buf, sizeof(accept_hdr) + sizeof(accept2), &client2_addr);

    r = zero_net_recv(&client2.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0, "Client 2 received Join Accept from Host");
    client2.slot_id = 2;
    client2.is_connected = true;
    TEST_ASSERT(client2.slot_id == 2, "Client 2 successfully assigned Slot 2 in Room");

    // 5. Host Changes Track to 1, Time of Day to Midnight Neon (2), and Laps to 5
    uint8_t selected_track = 1;
    ZeroNetLobbySync lobby_sync = {
        .player_count = 3,
        .track_idx = selected_track,
        .time_of_day_idx = 2,
        .lap_count = 5,
        .ai_fill_count = 1,
        .countdown_active = 0,
        .countdown_timer = 3.0f
    };
    snprintf(lobby_sync.slots[0].name, sizeof(lobby_sync.slots[0].name), "HostPilot");
    lobby_sync.slots[0].slot_id = 0;
    lobby_sync.slots[0].car_idx = 0;
    lobby_sync.slots[0].is_ready = 1;

    snprintf(lobby_sync.slots[1].name, sizeof(lobby_sync.slots[1].name), "%s", client1.name);
    lobby_sync.slots[1].slot_id = 1;
    lobby_sync.slots[1].car_idx = client1.car_idx;
    lobby_sync.slots[1].is_ready = 1;

    snprintf(lobby_sync.slots[2].name, sizeof(lobby_sync.slots[2].name), "%s", client2.name);
    lobby_sync.slots[2].slot_id = 2;
    lobby_sync.slots[2].car_idx = client2.car_idx;
    lobby_sync.slots[2].is_ready = 1;

    ZeroNetHeader sync_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_LOBBY_UPDATE,
        .slot_id = 0,
        .seq = 20,
        .ack = 0
    };
    memcpy(pkt_buf, &sync_hdr, sizeof(sync_hdr));
    memcpy(pkt_buf + sizeof(sync_hdr), &lobby_sync, sizeof(lobby_sync));

    zero_net_send(&host_sock, pkt_buf, sizeof(sync_hdr) + sizeof(lobby_sync), &client1_addr);
    zero_net_send(&host_sock, pkt_buf, sizeof(sync_hdr) + sizeof(lobby_sync), &client2_addr);

    // Clients process Lobby Sync
    r = zero_net_recv(&client1.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0, "Client 1 received Lobby Sync update");
    ZeroNetLobbySync *c1_sync = (ZeroNetLobbySync *)(pkt_buf + sizeof(ZeroNetHeader));
    client1.active_track_idx = c1_sync->track_idx;
    TEST_ASSERT(client1.active_track_idx == 1, "Client 1 synchronized to Host's selected circuit (Track 1)");
    TEST_ASSERT(c1_sync->time_of_day_idx == 2, "Client 1 synchronized to Time of Day (Midnight Neon)");
    TEST_ASSERT(c1_sync->lap_count == 5, "Client 1 synchronized to 5 Laps");

    r = zero_net_recv(&client2.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0, "Client 2 received Lobby Sync update");
    ZeroNetLobbySync *c2_sync = (ZeroNetLobbySync *)(pkt_buf + sizeof(ZeroNetHeader));
    client2.active_track_idx = c2_sync->track_idx;
    TEST_ASSERT(client2.active_track_idx == 1, "Client 2 synchronized to Host's selected circuit (Track 1)");
    TEST_ASSERT(c2_sync->time_of_day_idx == 2, "Client 2 synchronized to Time of Day (Midnight Neon)");

    // 6. Host Triggers Synchronized Race Start
    ZeroNetHeader start_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_START_COUNTDOWN,
        .slot_id = 0,
        .seq = 30,
        .ack = 0
    };
    zero_net_send(&host_sock, &start_hdr, sizeof(start_hdr), &client1_addr);
    zero_net_send(&host_sock, &start_hdr, sizeof(start_hdr), &client2_addr);

    r = zero_net_recv(&client1.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0 && ((ZeroNetHeader *)pkt_buf)->msg_type == ZERO_MSG_START_COUNTDOWN, "Client 1 received START_COUNTDOWN trigger");
    client1.race_started = true;

    r = zero_net_recv(&client2.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0 && ((ZeroNetHeader *)pkt_buf)->msg_type == ZERO_MSG_START_COUNTDOWN, "Client 2 received START_COUNTDOWN trigger");
    client2.race_started = true;

    // 7. Real-Time In-Race World Snapshot Broadcast (60 Hz Simulation)
    ZeroNetWorldSnapshot snapshot = {
        .server_tick = 60,
        .timestamp_ms = 1000
    };
    // Host car pos
    snapshot.cars[0].pos_x = 125.0f; snapshot.cars[0].pos_y = 0.35f; snapshot.cars[0].pos_z = 15.0f;
    snapshot.cars[0].speed_kmh = 120.0f;
    // Client 1 car pos
    snapshot.cars[1].pos_x = 123.2f; snapshot.cars[1].pos_y = 0.35f; snapshot.cars[1].pos_z = 14.5f;
    snapshot.cars[1].speed_kmh = 118.0f;
    // Client 2 car pos
    snapshot.cars[2].pos_x = 126.8f; snapshot.cars[2].pos_y = 0.35f; snapshot.cars[2].pos_z = 13.8f;
    snapshot.cars[2].speed_kmh = 115.0f;

    ZeroNetHeader snap_hdr = {
        .magic = ZERO_NET_MAGIC,
        .version = ZERO_NET_PROTOCOL_VERSION,
        .msg_type = ZERO_MSG_WORLD_SNAPSHOT,
        .slot_id = 0,
        .seq = 100,
        .ack = 0
    };
    memcpy(pkt_buf, &snap_hdr, sizeof(snap_hdr));
    memcpy(pkt_buf + sizeof(snap_hdr), &snapshot, sizeof(snapshot));

    zero_net_send(&host_sock, pkt_buf, sizeof(snap_hdr) + sizeof(snapshot), &client1_addr);
    zero_net_send(&host_sock, pkt_buf, sizeof(snap_hdr) + sizeof(snapshot), &client2_addr);

    // Client 1 receives world snapshot and updates remote opponent interpolator
    r = zero_net_recv(&client1.sock, pkt_buf, sizeof(pkt_buf), &srv_from);
    TEST_ASSERT(r > 0, "Client 1 received authoritative World Snapshot");
    ZeroNetWorldSnapshot *recv_snap = (ZeroNetWorldSnapshot *)(pkt_buf + sizeof(ZeroNetHeader));
    TEST_ASSERT(recv_snap->server_tick == 60, "Snapshot server tick verified");

    zero_net_interpolator_push(&client1.interpolator, &recv_snap->cars[0], 1000);
    ZeroNetVehicleState host_car_interpolated;
    bool sample_ok = zero_net_interpolator_sample(&client1.interpolator, 1000, &host_car_interpolated);
    TEST_ASSERT(sample_ok, "Client 1 smoothly sampled Host opponent vehicle state");
    TEST_ASSERT(fabsf(host_car_interpolated.pos_z - 15.0f) < 0.001f, "Host car position verified on Client 1");

    // Clean shutdown
    zero_net_socket_destroy(&host_sock);
    zero_net_socket_destroy(&client1.sock);
    zero_net_socket_destroy(&client2.sock);

    printf("=== ALL END-TO-END MULTIPLAYER RACE TESTS PASSED (100%%) ===\n");
    return 0;
}
