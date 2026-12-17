/* 授权模块内部状态、存储及编解码接口。 */
#ifndef LICENSE_INTERNAL_H
#define LICENSE_INTERNAL_H
#include "license.h"
#include "license_port.h"
#include "license_crypto.h"
#define LIC_PERPETUAL 1u
#define LIC_DEBUG_ACTIVE 2u
#define LIC_SEQ_EXHAUSTED (LICENSE_SEQUENCE_MAX + 1u)
typedef struct
{
    uint64_t generation, formal_until, debug_until, last_time, lock_until;
    uint32_t formal_seq, debug_seq, flags, failures;
} LicState;
typedef struct
{
    LicensePort port;
    LicenseConfig config;
    LicState state;
    uint8_t key[32], identity_hash[32];
    uint64_t device, last_observed;
    LicenseResult fault;
    unsigned active_slot;
    int bound, loaded, blank;
} LicCore;
LicenseResult lic_request(uint64_t device, uint32_t sequence, char out[17]);
LicenseResult lic_verify(uint64_t device, uint32_t sequence, LicensePurpose purpose,
                         const char *text, const uint8_t key[32], uint16_t *duration);
LicenseResult lic_load(LicCore *g);
LicenseResult lic_save(LicCore *g, const LicState *next);
#endif
