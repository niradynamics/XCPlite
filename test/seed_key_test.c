#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "xcpLite.h"
#include "xcpTl.h"

static tXcpCto response;
static uint8_t response_length;

#define CHECK(condition)                                                                                                                                        \
    do {                                                                                                                                                       \
        if (!(condition)) {                                                                                                                                    \
            fprintf(stderr, "line %d: %s\n", __LINE__, #condition);                                                                                              \
            exit(EXIT_FAILURE);                                                                                                                                \
        }                                                                                                                                                      \
    } while (0)

// Capture responses sent through the transport interface.
static void capture_response(const uint8_t *data, uint8_t size) {
    memcpy(response.b, data, size);
    response_length = size;
}

static int32_t handle_queue(void) { return 0; }

static bool wait_for_empty_queue(uint16_t timeout_ms) {
    (void)timeout_ms;
    return true;
}

// Feed aligned command data to the public protocol entry point.
static void send_command(uint8_t expected, const uint8_t *command, uint8_t length) {
    tXcpCto packet;
    memcpy(packet.b, command, length);
    response_length = 0;
    uint8_t result = XcpCommand(packet.dw, length);
    if (result != expected) {
        fprintf(stderr, "command 0x%02X returned 0x%02X, expected 0x%02X\n", command[0], result, expected);
        exit(EXIT_FAILURE);
    }
    if (expected == CRC_CMD_IGNORED) {
        CHECK(response_length == 0);
    } else if (expected == CRC_CMD_OK) {
        CHECK(response_length >= 1 && response.b[0] == PID_RES);
    } else {
        CHECK(response_length == 2 && response.b[0] == PID_ERR && response.b[1] == expected);
    }
}

#define SEND(expected, ...) send_command(expected, (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

enum { SEED_SIZE = 16, MAX_FRAGMENTS = 3 };

typedef struct {
    uint8_t data[SEED_SIZE + XCP_SEED_KEY_HEADER_LEN + 1]; // Room for padding checks.
    uint8_t size;
} UnlockFragment;

// Verify the advertised remaining length and invert the bytes for UNLOCK.
static void prepare_unlock(UnlockFragment *fragment, uint8_t remaining, uint8_t chunk) {
    CHECK(response_length == XCP_SEED_KEY_HEADER_LEN + chunk && response.b[1] == remaining);
    fragment->data[0] = CC_UNLOCK;
    fragment->data[1] = remaining;
    for (unsigned int i = 0; i < chunk; ++i)
        fragment->data[i + 2] = response.b[i + 2] ^ 0xFFu;
    fragment->size = XCP_SEED_KEY_HEADER_LEN + chunk;
}

// Read the first response and request any remaining seed fragments.
static void collect_key(UnlockFragment *fragments, uint8_t count, uint8_t capacity, bool check_early_unlock) {
    uint8_t remaining = SEED_SIZE;
    for (uint8_t i = 0; i < count; ++i) {
        if (i > 0)
            SEND(CRC_CMD_OK, CC_GET_SEED, 1, 0);
        uint8_t chunk = remaining < capacity ? remaining : capacity;
        prepare_unlock(&fragments[i], remaining, chunk);
        remaining -= chunk;
        if (check_early_unlock && remaining != 0)
            send_command(CRC_SEQUENCE, fragments[i].data, fragments[i].size);
    }
    CHECK(remaining == 0);
}

static void check_protection(uint8_t mask) {
    SEND(CRC_CMD_OK, CC_GET_STATUS);
    CHECK(response_length == CRM_GET_STATUS_LEN && response.b[2] == mask);
}

static void test_exchange(tXcpTransportType type, uint8_t max_cto, uint8_t fragment_count) {
    // Run the same resource and session checks with Ethernet and CAN framing.
    tXcpTlCallbacks transport = {type, max_cto, max_cto, 10, capture_response, handle_queue, wait_for_empty_queue};
    CHECK(XcpTlRegister(&transport));
    XcpInit("seed_key_test", "seed_key_test", true);
    uint8_t both = XCP_SEED_KEY_CAL_PAG | XCP_SEED_KEY_DAQ;
    CHECK(!XcpSetSeedKeyProtection(RM_PGM));
    CHECK(XcpSetSeedKeyProtection(both));
    XcpStart(NULL, false);
    CHECK(!XcpSetSeedKeyProtection(0));

    // EPK reads work while DAQ and CAL/PAG are locked.
    SEND(CRC_CMD_OK, CC_CONNECT, 0);
    check_protection(both);
    SEND(CRC_CMD_OK, CC_GET_ID, IDT_ASAM_EPK);
    SEND(CRC_CMD_OK, CC_UPLOAD, 1);
    CHECK(response_length == 2 && response.b[1] == (uint8_t)XcpGetEpk()[0]);
    SEND(CRC_CMD_OK, CC_SHORT_UPLOAD, 1, 0, XCP_ADDR_EXT_EPK, (uint8_t)XCP_ADDR_EPK,
         (uint8_t)(XCP_ADDR_EPK >> 8), (uint8_t)(XCP_ADDR_EPK >> 16), (uint8_t)(XCP_ADDR_EPK >> 24));
    CHECK(response_length == 2 && response.b[1] == (uint8_t)XcpGetEpk()[0]);

    // Reject malformed requests and keep calibration writes and DAQ setup protected.
    SEND(CRC_ACCESS_LOCKED, CC_DOWNLOAD, 1, 0);
    SEND(CRC_ACCESS_LOCKED, CC_FREE_DAQ);
    SEND(CRC_CMD_SYNTAX, CC_GET_SEED, 0);
    SEND(CRC_OUT_OF_RANGE, CC_GET_SEED, 0, both);
    SEND(CRC_SEQUENCE, CC_GET_SEED, 1, XCP_SEED_KEY_DAQ);
    SEND(CRC_CMD_SYNTAX, CC_UNLOCK, 2, 1);
    SEND(CRC_SEQUENCE, CC_UNLOCK, 1, 1);

    // Collect all 16 bytes, including any continuations required by the transport.
    if (type == XCP_TRANSPORT_CAN) {
        SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_DAQ, 0, 0, 0, 0, 0);
    } else {
        SEND(CRC_CMD_SYNTAX, CC_GET_SEED, 0, XCP_SEED_KEY_DAQ, 0);
        SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_DAQ);
    }
    uint8_t capacity = max_cto - XCP_SEED_KEY_HEADER_LEN;
    UnlockFragment key[MAX_FRAGMENTS] = {0};
    collect_key(key, fragment_count, capacity, true);
    SEND(CRC_SEQUENCE, CC_GET_SEED, 1, 0);

    // Unlock DAQ independently. Partial keys leave the resource locked.
    for (uint8_t i = 0; i < fragment_count; ++i) {
        bool final = i + 1 == fragment_count;
        uint8_t size = key[i].size;
        if (type == XCP_TRANSPORT_ETH)
            send_command(CRC_CMD_SYNTAX, key[i].data, size + 1);
        if (final && max_cto == 8)
            size = max_cto; // Accept padding on the last classic CAN packet.
        send_command(CRC_CMD_OK, key[i].data, size);
        CHECK(response_length == CRM_UNLOCK_LEN && response.b[1] == (final ? XCP_SEED_KEY_CAL_PAG : both));
        if (!final) {
            SEND(CRC_ACCESS_LOCKED, CC_FREE_DAQ);
            send_command(CRC_SEQUENCE, key[i].data, key[i].size);
        }
    }
    SEND(CRC_CMD_OK, CC_FREE_DAQ);
    send_command(CRC_SEQUENCE, key[0].data, key[0].size);
    SEND(CRC_ACCESS_LOCKED, CC_DOWNLOAD, 1, 0);
    SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_DAQ);
    CHECK(response_length == XCP_SEED_KEY_HEADER_LEN && response.b[1] == 0);

    // Unlock calibration using a fresh challenge.
    SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_CAL_PAG);
    collect_key(key, fragment_count, capacity, false);
    for (uint8_t i = 0; i < fragment_count; ++i)
        send_command(CRC_CMD_OK, key[i].data, key[i].size);
    check_protection(0);
    SEND(CRC_CMD_OK, CC_USER_CMD, 1, 0, 0);
    SEND(CRC_CMD_OK, CC_USER_CMD, 2, 0, 0);

    // Reconnect discards the challenge and any key fragments already received.
    SEND(CRC_CMD_OK, CC_CONNECT, 0);
    check_protection(both);
    SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_CAL_PAG);
    collect_key(key, fragment_count, capacity, false);
    uint8_t next = 0;
    if (fragment_count > 1) {
        send_command(CRC_CMD_OK, key[0].data, key[0].size);
        next = 1;
    }
    SEND(CRC_CMD_OK, CC_CONNECT, 0);
    send_command(CRC_SEQUENCE, key[next].data, key[next].size);
    SEND(CRC_SEQUENCE, CC_GET_SEED, 1, 0);
    check_protection(both);

    // Reject a bad key at the final packet, even when the wrong byte arrived earlier.
    SEND(CRC_CMD_OK, CC_GET_SEED, 0, XCP_SEED_KEY_CAL_PAG);
    collect_key(key, fragment_count, capacity, false);
    key[0].data[2] ^= 1;
    for (uint8_t i = 0; i < fragment_count; ++i) {
        uint8_t expected = i + 1 == fragment_count ? CRC_ACCESS_LOCKED : CRC_CMD_OK;
        send_command(expected, key[i].data, key[i].size);
    }
    SEND(CRC_CMD_IGNORED, CC_GET_STATUS);
    SEND(CRC_CMD_OK, CC_CONNECT, 0);
    check_protection(both);
    SEND(CRC_CMD_OK, CC_DISCONNECT);
    XcpReset();
    XcpTlUnregister(type);
}

int main(void) {
    // Ethernet and large CAN FD packets fit all 16 bytes; smaller CAN packets need continuations.
    test_exchange(XCP_TRANSPORT_ETH, XCPTL_MAX_CTO_SIZE, 1);
    test_exchange(XCP_TRANSPORT_CAN, 8, 3);
    test_exchange(XCP_TRANSPORT_CAN, 12, 2);
    test_exchange(XCP_TRANSPORT_CAN, 64, 1);

    // Verify that seed/key commands are unavailable by default.
    tXcpTlCallbacks transport = {XCP_TRANSPORT_ETH, 32, 32, 10, capture_response, handle_queue, wait_for_empty_queue};
    CHECK(XcpTlRegister(&transport));
    XcpInit("seed_key_test", "seed_key_test", true);
    XcpStart(NULL, false);
    SEND(CRC_CMD_OK, CC_CONNECT, 0);
    check_protection(0);
    SEND(CRC_CMD_UNKNOWN, CC_GET_SEED, 0, XCP_SEED_KEY_DAQ);
    SEND(CRC_CMD_UNKNOWN, CC_UNLOCK, 1, 1);
    SEND(CRC_CMD_OK, CC_FREE_DAQ);
    SEND(CRC_CMD_OK, CC_DISCONNECT);
    XcpReset();
    XcpTlUnregister(XCP_TRANSPORT_ETH);
    return EXIT_SUCCESS;
}
