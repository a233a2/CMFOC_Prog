#ifndef CMFOC_VERSION_H
#define CMFOC_VERSION_H

/* ==========================================================================
 * CMFOC_Prog Unified Version & Protocol Identification
 * Shared contract across Firmware, UART Protocol, CAN Protocol, and Host GUI.
 * ========================================================================== */

#define CMFOC_PRODUCT_NAME      "CMFOC_Prog"
#define CMFOC_RELEASE_TAG       "CMFOC_Prog1.0"

#define CMFOC_FW_MAJOR          1U
#define CMFOC_FW_MINOR          7U
#define CMFOC_FW_PATCH          0U
#define CMFOC_FW_VERSION_STR    "1.7.0"

/* Unified protocol version: major in high nibble (1), minor in low nibble (0) */
#define CMFOC_PROTO_MAJOR       1U
#define CMFOC_PROTO_MINOR       0U
#define CMFOC_PROTO_VER_BYTE    0x10U
#define CMFOC_PROTO_VER_U16     0x0100U
#define CMFOC_PROTO_VER_STR     "1.0"

/* Hardware revision identification */
#if defined(CMFOC_HW_REV_31)
#define CMFOC_HW_REV_CODE       31U
#define CMFOC_HW_REV_STR        "CMFOC3.1"
#else
#ifndef CMFOC_HW_REV_30
#define CMFOC_HW_REV_30         1
#endif
#define CMFOC_HW_REV_CODE       30U
#define CMFOC_HW_REV_STR        "CMFOC3.0"
#endif

#define CMFOC_AXIS_COUNT        2U

#endif /* CMFOC_VERSION_H */
