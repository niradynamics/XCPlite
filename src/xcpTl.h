#pragma once

/* Transport-neutral dispatch between the XCP protocol layer and its active transport. */

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    XCP_TRANSPORT_NONE = 0,
    XCP_TRANSPORT_ETH,
    XCP_TRANSPORT_CAN
} tXcpTransportType;

typedef struct {
    tXcpTransportType type;
    uint16_t max_cto;
    uint16_t max_dto;
    uint16_t max_daq;
    void (*send_crm)(const uint8_t *data, uint8_t size);
    int32_t (*handle_transmit_queue)(void);
    bool (*wait_for_transmit_queue_empty)(uint16_t timeout_ms);
} tXcpTlCallbacks;

bool XcpTlRegister(const tXcpTlCallbacks *callbacks);
void XcpTlUnregister(tXcpTransportType type);
bool XcpTlIsActive(void);
tXcpTransportType XcpTlGetType(void);
uint16_t XcpTlGetMaxCto(void);
uint16_t XcpTlGetMaxDto(void);
uint16_t XcpTlGetMaxDaq(void);

void XcpTlSendCrm(const uint8_t *data, uint8_t size);
int32_t XcpTlHandleTransmitQueue(void);
bool XcpTlWaitForTransmitQueueEmpty(uint16_t timeout_ms);

uint16_t XcpTlGetCtr(void);
void XcpTlAdvanceCtr(uint32_t count);
