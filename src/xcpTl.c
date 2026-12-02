/* Transport-neutral dispatch used by the singleton XCP protocol instance. */

#include "xcpTl.h"

#include <assert.h>
#include <string.h>

#include "platform.h"
#include "xcptl_cfg.h"
#include "xcp_cfg.h"

static tXcpTlCallbacks gXcpTlCallbacks;
static MUTEX gXcpTlCounterMutex;
static uint16_t gXcpTlCounter;

bool XcpTlRegister(const tXcpTlCallbacks *callbacks) {
    assert(callbacks != NULL);

    // Only one transport may own the singleton protocol instance at a time.
    if (gXcpTlCallbacks.type != XCP_TRANSPORT_NONE || callbacks->type == XCP_TRANSPORT_NONE || callbacks->max_cto < 8 || callbacks->max_cto > XCPTL_MAX_CTO_SIZE ||
        callbacks->max_dto < callbacks->max_cto || callbacks->max_dto > XCPTL_MAX_DTO_SIZE || callbacks->max_daq == 0 || callbacks->max_daq > XCP_MAX_DAQ_COUNT ||
        callbacks->send_crm == NULL || callbacks->handle_transmit_queue == NULL || callbacks->wait_for_transmit_queue_empty == NULL) {
        return false;
    }

    // Protect the shared Ethernet counter on platforms without native atomics as well.
    mutexInit(&gXcpTlCounterMutex, false, 0);
    gXcpTlCallbacks = *callbacks;
    gXcpTlCounter = 0;
    return true;
}

void XcpTlUnregister(tXcpTransportType type) {
    // Do not let one backend unregister another active backend.
    if (gXcpTlCallbacks.type == type) {
        mutexDestroy(&gXcpTlCounterMutex);
        memset(&gXcpTlCallbacks, 0, sizeof(gXcpTlCallbacks));
    }
}

bool XcpTlIsActive(void) { return gXcpTlCallbacks.type != XCP_TRANSPORT_NONE; }

tXcpTransportType XcpTlGetType(void) { return gXcpTlCallbacks.type; }

uint16_t XcpTlGetMaxCto(void) { return XcpTlIsActive() ? gXcpTlCallbacks.max_cto : XCPTL_MAX_CTO_SIZE; }

uint16_t XcpTlGetMaxDto(void) { return XcpTlIsActive() ? gXcpTlCallbacks.max_dto : XCPTL_MAX_DTO_SIZE; }

uint16_t XcpTlGetMaxDaq(void) { return XcpTlIsActive() ? gXcpTlCallbacks.max_daq : XCP_MAX_DAQ_COUNT; }

void XcpTlSendCrm(const uint8_t *data, uint8_t size) {
    assert(gXcpTlCallbacks.send_crm != NULL);
    assert(size <= gXcpTlCallbacks.max_cto);
    gXcpTlCallbacks.send_crm(data, size);
}

int32_t XcpTlHandleTransmitQueue(void) {
    assert(gXcpTlCallbacks.handle_transmit_queue != NULL);
    return gXcpTlCallbacks.handle_transmit_queue();
}

bool XcpTlWaitForTransmitQueueEmpty(uint16_t timeout_ms) {
    assert(gXcpTlCallbacks.wait_for_transmit_queue_empty != NULL);
    return gXcpTlCallbacks.wait_for_transmit_queue_empty(timeout_ms);
}

uint16_t XcpTlGetCtr(void) {
    mutexLock(&gXcpTlCounterMutex);
    uint16_t counter = gXcpTlCounter++;
    mutexUnlock(&gXcpTlCounterMutex);
    return counter;
}

void XcpTlAdvanceCtr(uint32_t count) {
    mutexLock(&gXcpTlCounterMutex);
    gXcpTlCounter = (uint16_t)(gXcpTlCounter + count);
    mutexUnlock(&gXcpTlCounterMutex);
}
