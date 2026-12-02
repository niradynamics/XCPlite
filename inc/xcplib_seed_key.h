#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// XCP resource bits accepted by XcpSetSeedKeyProtection.
enum { XCP_SEED_KEY_CAL_PAG = 0x01, XCP_SEED_KEY_DAQ = 0x04 };

/// Configure resources to lock at CONNECT. Call after XcpInit and before starting the server.
/// Pass zero to disable protection. Each of the 16 seed bytes is XORed with 0xFF to form the demo key.
bool XcpSetSeedKeyProtection(uint8_t resources);

#ifdef __cplusplus
} // extern "C"
#endif
