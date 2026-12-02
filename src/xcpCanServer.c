/* Linux SocketCAN transport and server lifecycle for XCP on CAN/CAN FD. */

#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include "xcplib.h"

#include <assert.h>
#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "dbg_print.h"
#include "main_cfg.h"
#include "platform.h"
#include "xcp.h"
#include "xcpLite.h"
#include "xcpQueue.h"
#include "xcpTl.h"
#include "xcptl_cfg.h"

typedef struct {
    uint16_t dlc;
    uint16_t ctr;
} tXcpCanQueueHeader;

_Static_assert(sizeof(tXcpCanQueueHeader) == 4, "CAN queue metadata must match the shared queue envelope");

static struct {
    bool is_init;
    volatile bool receive_running;
    volatile bool transmit_running;
    volatile bool io_healthy;
    int socket_fd;
    THREAD receive_thread;
    THREAD transmit_thread;
    MUTEX transmit_mutex;
    tQueueHandle transmit_queue;
    char interface_name[IFNAMSIZ];
    uint32_t cro_id;
    uint32_t dto_id;
    bool cro_extended;
    bool dto_extended;
    bool can_fd;
    bool enable_brs;
    uint8_t max_payload_size;
} gXcpCan;

static bool XcpCanTlWaitForTransmitQueueEmpty(uint16_t timeout_ms);
static int32_t XcpCanTlHandleTransmitQueue(void);
static void XcpCanTlSendCrm(const uint8_t *data, uint8_t size);

static bool XcpCanIsLegalFdSize(uint8_t size) {
    // CAN FD maps these payload sizes exactly to its extended DLC values.
    return size == 8 || size == 12 || size == 16 || size == 20 || size == 24 || size == 32 || size == 48 || size == 64;
}

static uint8_t XcpCanRoundFdSize(uint8_t size) {
    static const uint8_t legal_sizes[] = {8, 12, 16, 20, 24, 32, 48, 64};
    for (size_t i = 0; i < sizeof(legal_sizes); i++) {
        if (size <= legal_sizes[i])
            return legal_sizes[i];
    }
    return 0;
}

static bool XcpCanValidateConfig(const tXcpCanServerConfig *config) {
    if (config == NULL || config->interface_name == NULL || config->interface_name[0] == '\0' || strlen(config->interface_name) >= IFNAMSIZ)
        return false;

    // Validate each identifier against its selected standard or extended format.
    uint32_t cro_max = config->cro_extended ? CAN_EFF_MASK : CAN_SFF_MASK;
    uint32_t dto_max = config->dto_extended ? CAN_EFF_MASK : CAN_SFF_MASK;
    if (config->cro_id > cro_max || config->dto_id > dto_max || (config->cro_id == config->dto_id && config->cro_extended == config->dto_extended))
        return false;

    if (config->mode == XCP_CAN_CLASSIC)
        return config->max_payload_size == CAN_MAX_DLEN && !config->enable_brs;
    if (config->mode == XCP_CAN_FD)
        return XcpCanIsLegalFdSize(config->max_payload_size);
    return false;
}

static bool XcpCanWritePacket(const uint8_t *data, uint16_t size) {
    bool ok = false;
    mutexLock(&gXcpCan.transmit_mutex);

    // Build exactly one CAN or CAN FD frame for each XCP packet.
    if (gXcpCan.can_fd) {
        struct canfd_frame frame;
        memset(&frame, 0, sizeof(frame));
        frame.can_id = gXcpCan.dto_id | (gXcpCan.dto_extended ? CAN_EFF_FLAG : 0);
        frame.len = XcpCanRoundFdSize((uint8_t)size);
        frame.flags = gXcpCan.enable_brs ? CANFD_BRS : 0;
        if (frame.len != 0 && frame.len <= gXcpCan.max_payload_size) {
            memcpy(frame.data, data, size);
            ssize_t result;
            do {
                result = write(gXcpCan.socket_fd, &frame, CANFD_MTU);
            } while (result < 0 && errno == EINTR);
            ok = result == CANFD_MTU;
        }
    } else if (size <= CAN_MAX_DLEN) {
        struct can_frame frame;
        memset(&frame, 0, sizeof(frame));
        frame.can_id = gXcpCan.dto_id | (gXcpCan.dto_extended ? CAN_EFF_FLAG : 0);
        frame.len = (uint8_t)size;
        memcpy(frame.data, data, size);
        ssize_t result;
        do {
            result = write(gXcpCan.socket_fd, &frame, CAN_MTU);
        } while (result < 0 && errno == EINTR);
        ok = result == CAN_MTU;
    }

    if (!ok) {
        gXcpCan.io_healthy = false;
        DBG_PRINTF_ERROR("XCP on CAN transmit failed: errno=%d\n", errno);
    }
    mutexUnlock(&gXcpCan.transmit_mutex);
    return ok;
}

static void XcpCanTlSendCrm(const uint8_t *data, uint8_t size) {
    assert(size <= gXcpCan.max_payload_size);
    (void)XcpCanWritePacket(data, size);
}

static int32_t XcpCanTlHandleTransmitQueue(void) {
    int32_t transmitted = 0;

    // Drain committed queue segments and split their internal packet envelopes into CAN frames.
    for (uint32_t outer = 0; outer < 10 && gXcpCan.io_healthy; outer++) {
        bool flush = outer == 8;
        for (uint32_t inner = 0; inner < 1000; inner++) {
            uint32_t lost = 0;
            tQueueBuffer queue_buffer = QueuePeek(gXcpCan.transmit_queue, flush, &lost);
            (void)lost;
            if (queue_buffer.buffer == NULL)
                break;

            uint16_t offset = 0;
            while (offset + sizeof(tXcpCanQueueHeader) <= queue_buffer.size) {
                tXcpCanQueueHeader header;
                memcpy(&header, &queue_buffer.buffer[offset], sizeof(header));
                offset = (uint16_t)(offset + sizeof(header));
                if (header.dlc == 0 || offset + header.dlc > queue_buffer.size || header.dlc > gXcpCan.max_payload_size ||
                    !XcpCanWritePacket(&queue_buffer.buffer[offset], header.dlc)) {
                    gXcpCan.io_healthy = false;
                    break;
                }
                transmitted += header.dlc;
                offset = (uint16_t)(offset + header.dlc);
            }
            QueueRelease(gXcpCan.transmit_queue, &queue_buffer);
            if (!gXcpCan.io_healthy)
                return -1;
        }
        sleepMs(1);
    }
    return gXcpCan.io_healthy ? transmitted : -1;
}

static bool XcpCanTlWaitForTransmitQueueEmpty(uint16_t timeout_ms) {
    // Poll the lock-free queue with the same bounded behavior as the Ethernet backend.
    do {
        if (QueueLevel(gXcpCan.transmit_queue) == 0)
            return true;
        sleepMs(20);
        if (timeout_ms < 20)
            return false;
        timeout_ms = (uint16_t)(timeout_ms - 20);
    } while (true);
}

static bool XcpCanHandleCommand(const uint8_t *data, uint8_t size) {
    bool was_connected = XcpIsConnected();

    // A disconnected slave accepts only a padded or unpadded CONNECT command.
    if (!was_connected) {
        if (size < 2 || data[0] != CC_CONNECT) {
            DBG_PRINT_WARNING("XCP on CAN ignored command before CONNECT\n");
            return true;
        }
        QueueClear(gXcpCan.transmit_queue);
    }

    XcpCommand((const uint32_t *)data, size);
    return true;
}

static void *XcpCanReceiveThread(void *parameter) {
    (void)parameter;
    gXcpCan.receive_running = true;

    // Receive only frames matching the configured CRO filter and forward their XCP payload.
    while (gXcpCan.receive_running && gXcpCan.io_healthy) {
        // Wake periodically so shutdown can stop the worker without closing a socket in use.
        struct pollfd socket_poll = {.fd = gXcpCan.socket_fd, .events = POLLIN};
        int ready = poll(&socket_poll, 1, 100);
        if (ready == 0 || (ready < 0 && errno == EINTR))
            continue;
        if (!gXcpCan.receive_running)
            break;
        if (ready < 0) {
            gXcpCan.io_healthy = false;
            DBG_PRINTF_ERROR("XCP on CAN receive poll failed: errno=%d\n", errno);
            break;
        }
        if ((socket_poll.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            gXcpCan.io_healthy = false;
            DBG_PRINTF_ERROR("XCP on CAN receive socket error: revents=0x%X\n", socket_poll.revents);
            break;
        }
        if ((socket_poll.revents & POLLIN) == 0)
            continue;

        struct canfd_frame frame;
        ssize_t size;
        do {
            size = read(gXcpCan.socket_fd, &frame, CANFD_MTU);
        } while (size < 0 && errno == EINTR);
        if (size < 0) {
            if (!gXcpCan.receive_running)
                break;
            gXcpCan.io_healthy = false;
            DBG_PRINTF_ERROR("XCP on CAN receive failed: errno=%d\n", errno);
            break;
        }

        bool is_fd = size == CANFD_MTU;
        uint32_t expected_id = gXcpCan.cro_id | (gXcpCan.cro_extended ? CAN_EFF_FLAG : 0);
        uint32_t id_mask = (gXcpCan.cro_extended ? CAN_EFF_MASK : CAN_SFF_MASK) | CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG;
        if ((size != CAN_MTU && !is_fd) || (frame.can_id & id_mask) != expected_id || is_fd != gXcpCan.can_fd || frame.len == 0 || frame.len > gXcpCan.max_payload_size)
            continue;
        XcpCanHandleCommand(frame.data, frame.len);
        XcpBackgroundTasks();
    }

    gXcpCan.receive_running = false;
    return NULL;
}

static void *XcpCanTransmitThread(void *parameter) {
    (void)parameter;
    gXcpCan.transmit_running = true;

    // Continuously convert queued DAQ/event packets into individual CAN frames.
    while (gXcpCan.transmit_running && gXcpCan.io_healthy) {
        if (XcpTlHandleTransmitQueue() < 0)
            break;
    }

    gXcpCan.transmit_running = false;
    return NULL;
}

static bool XcpCanOpenSocket(const tXcpCanServerConfig *config) {
    gXcpCan.socket_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (gXcpCan.socket_fd < 0)
        return false;

    // Enable mixed CAN/CAN-FD kernel ABI support when the configured transport uses FD.
    if (config->mode == XCP_CAN_FD) {
        int enable_fd = 1;
        if (setsockopt(gXcpCan.socket_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) < 0)
            return false;
    }

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, config->interface_name, IFNAMSIZ - 1);
    if (ioctl(gXcpCan.socket_fd, SIOCGIFINDEX, &ifr) < 0)
        return false;
    int interface_index = ifr.ifr_ifindex;
    if (ioctl(gXcpCan.socket_fd, SIOCGIFMTU, &ifr) < 0 || (config->mode == XCP_CAN_FD && ifr.ifr_mtu != CANFD_MTU) || ifr.ifr_mtu < CAN_MTU)
        return false;

    // Install an exact identifier and frame-format filter for master commands.
    struct can_filter filter;
    filter.can_id = config->cro_id | (config->cro_extended ? CAN_EFF_FLAG : 0);
    filter.can_mask = (config->cro_extended ? CAN_EFF_MASK : CAN_SFF_MASK) | CAN_EFF_FLAG | CAN_RTR_FLAG;
    if (setsockopt(gXcpCan.socket_fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0)
        return false;

    struct sockaddr_can address;
    memset(&address, 0, sizeof(address));
    address.can_family = AF_CAN;
    address.can_ifindex = interface_index;
    return bind(gXcpCan.socket_fd, (struct sockaddr *)&address, sizeof(address)) == 0;
}

bool XcpCanServerInit(const tXcpCanServerConfig *config, uint32_t measurement_queue_size) {
    bool transmit_thread_created = false;
    if (!XcpIsActivated())
        return true;
    if (gXcpCan.is_init || XcpTlIsActive() || measurement_queue_size == 0 || !XcpCanValidateConfig(config)) {
        DBG_PRINT_ERROR("Invalid XCP on CAN configuration or another transport is active\n");
        return false;
    }

    // Copy caller configuration before creating resources used by worker threads.
    memset(&gXcpCan, 0, sizeof(gXcpCan));
    gXcpCan.socket_fd = -1;
    strncpy(gXcpCan.interface_name, config->interface_name, IFNAMSIZ - 1);
    gXcpCan.cro_id = config->cro_id;
    gXcpCan.dto_id = config->dto_id;
    gXcpCan.cro_extended = config->cro_extended;
    gXcpCan.dto_extended = config->dto_extended;
    gXcpCan.can_fd = config->mode == XCP_CAN_FD;
    gXcpCan.enable_brs = config->enable_brs;
    gXcpCan.max_payload_size = config->max_payload_size;
    gXcpCan.io_healthy = true;

    gXcpCan.transmit_queue = QueueInit(measurement_queue_size);
    if (gXcpCan.transmit_queue == NULL || !XcpCanOpenSocket(config))
        goto error;
    mutexInit(&gXcpCan.transmit_mutex, false, 0);

    tXcpTlCallbacks callbacks = {
        .type = XCP_TRANSPORT_CAN,
        .max_cto = config->max_payload_size,
        .max_dto = config->max_payload_size,
        .max_daq = 256,
        .send_crm = XcpCanTlSendCrm,
        .handle_transmit_queue = XcpCanTlHandleTransmitQueue,
        .wait_for_transmit_queue_empty = XcpCanTlWaitForTransmitQueueEmpty,
    };
    if (!XcpTlRegister(&callbacks))
        goto error_with_mutex;

    // Start the protocol only after transport callbacks and negotiated limits are available.
    XcpStart(gXcpCan.transmit_queue, false);
    if (create_thread(&gXcpCan.transmit_thread, XcpCanTransmitThread) != 0)
        goto error_registered;
    transmit_thread_created = true;
    if (create_thread(&gXcpCan.receive_thread, XcpCanReceiveThread) != 0)
        goto error_registered;
    gXcpCan.is_init = true;
    DBG_PRINTF3("XCP on %s started on %s, CRO=0x%X, DTO=0x%X\n", gXcpCan.can_fd ? "CAN FD" : "CAN", gXcpCan.interface_name, gXcpCan.cro_id, gXcpCan.dto_id);
    return true;

error_registered:
    // Stop a partially created worker before releasing its queue and socket.
    if (transmit_thread_created) {
        gXcpCan.transmit_running = false;
        gXcpCan.io_healthy = false;
        shutdown(gXcpCan.socket_fd, SHUT_RDWR);
        join_thread(gXcpCan.transmit_thread);
    }
    XcpReset();
    XcpTlUnregister(XCP_TRANSPORT_CAN);
error_with_mutex:
    mutexDestroy(&gXcpCan.transmit_mutex);
error:
    if (gXcpCan.socket_fd >= 0)
        close(gXcpCan.socket_fd);
    if (gXcpCan.transmit_queue != NULL)
        QueueDeinit(gXcpCan.transmit_queue);
    memset(&gXcpCan, 0, sizeof(gXcpCan));
    gXcpCan.socket_fd = -1;
    return false;
}

bool XcpCanServerShutdown(void) {
    if (!gXcpCan.is_init)
        return true;

    // Stop protocol traffic and let the bounded receive poll release the reader.
    XcpDisconnect();
    gXcpCan.receive_running = false;
    gXcpCan.transmit_running = false;
    join_thread(gXcpCan.receive_thread);
    join_thread(gXcpCan.transmit_thread);
    // Close the socket only after no worker can be using its descriptor.
    close(gXcpCan.socket_fd);
    gXcpCan.socket_fd = -1;
    mutexDestroy(&gXcpCan.transmit_mutex);
    QueueDeinit(gXcpCan.transmit_queue);
    XcpReset();
    XcpTlUnregister(XCP_TRANSPORT_CAN);
    memset(&gXcpCan, 0, sizeof(gXcpCan));
    gXcpCan.socket_fd = -1;
    return true;
}

bool XcpCanServerStatus(void) { return gXcpCan.is_init && gXcpCan.receive_running && gXcpCan.transmit_running && gXcpCan.io_healthy; }
