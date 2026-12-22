/*
 * SPDX-FileCopyrightText: 2017-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <string.h>

#include "sysinit/sysinit.h"
#include "syscfg/syscfg.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "services/htp/ble_svc_htp.h"
#include "host/ble_hs_log.h"
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
#include "esp_nimble_mem.h"
#endif

#if MYNEWT_VAL(BLE_GATTS) && CONFIG_BT_NIMBLE_HTP_SERVICE

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)

typedef struct {
    uint16_t _ble_svc_htp_temp_type;
    uint16_t _ble_svc_htp_temp_msr_itvl;
    struct chr_subscribe _conn_chr_subs[MYNEWT_VAL(BLE_MAX_CONNECTIONS) + 1];
} ble_svc_htp_ctx_t;

static ble_svc_htp_ctx_t * ble_svc_htp_ctx;

#define ble_svc_htp_temp_type (ble_svc_htp_ctx->_ble_svc_htp_temp_type)
#define ble_svc_htp_temp_msr_itvl (ble_svc_htp_ctx->_ble_svc_htp_temp_msr_itvl)
#define conn_chr_subs (ble_svc_htp_ctx->_conn_chr_subs)

#else /* MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC) */

/* Characteristic values */
static uint16_t ble_svc_htp_temp_type;
static uint16_t ble_svc_htp_temp_msr_itvl;

static struct chr_subscribe conn_chr_subs[MYNEWT_VAL(BLE_MAX_CONNECTIONS) + 1];
#endif /* MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC) */

/* Health thermometer characteristic value handles */
static uint16_t ble_svc_htp_temp_measurement_val_handle;
static uint16_t ble_svc_htp_temp_type_val_handle;
static uint16_t ble_svc_htp_intr_temp_val_handle;
static uint16_t ble_svc_htp_msr_itvl_val_handle;

static int
ble_svc_htp_access(uint16_t conn_handle, uint16_t attr_handle,
                   struct ble_gatt_access_ctxt *ctxt,
                   void *arg);
int ble_svc_htp_notify_measurement(void);
static int
ble_svc_htp_chr_write(struct os_mbuf *om, uint16_t min_len,
                      uint16_t max_len, void *dst,
                      uint16_t *len);

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
int
ble_svc_htp_ensure_ctx_init()
{
    if (ble_svc_htp_ctx == NULL) {
        ble_svc_htp_ctx = nimble_platform_mem_calloc(1, sizeof(ble_svc_htp_ctx_t));
        if (ble_svc_htp_ctx == NULL) {
            return BLE_HS_ENOMEM;
        }
    }
    return 0;
}

void
ble_svc_htp_ctx_deinit()
{
    if (ble_svc_htp_ctx) {
        nimble_platform_mem_free(ble_svc_htp_ctx);
        ble_svc_htp_ctx = NULL;
    }
}
#endif

static const ble_uuid16_t uuid_svc_htp = BLE_UUID16_INIT(BLE_SVC_HTP_UUID16);
static const ble_uuid16_t uuid_chr_temp_measurement = BLE_UUID16_INIT(BLE_SVC_HTP_CHR_UUID16_TEMP_MEASUREMENT);
static const ble_uuid16_t uuid_chr_temp_type = BLE_UUID16_INIT(BLE_SVC_HTP_CHR_UUID16_TEMP_TYPE);
static const ble_uuid16_t uuid_chr_intermediate_temp = BLE_UUID16_INIT(BLE_SVC_HTP_CHR_UUID16_INTERMEDIATE_TEMP);
static const ble_uuid16_t uuid_chr_measurement_itvl = BLE_UUID16_INIT(BLE_SVC_HTP_CHR_UUID16_MEASUREMENT_ITVL);
static const ble_uuid16_t uuid_dsc_valid_range = BLE_UUID16_INIT(BLE_SVC_HTP_DSC_UUID16_VALID_RANGE);

static const struct ble_gatt_svc_def ble_svc_htp_defs[] = {
    {
        /*** Health Thermometer Service. */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &uuid_svc_htp.u,
        .characteristics = (const struct ble_gatt_chr_def[])
        { {
                /** Temperature Measurement Characteristic */
                .uuid = &uuid_chr_temp_measurement.u,
                .access_cb = ble_svc_htp_access,
                .val_handle = &ble_svc_htp_temp_measurement_val_handle,
                .flags = BLE_GATT_CHR_F_INDICATE,
            }, {
                /** Temperature Type Characteristic */
                .uuid = &uuid_chr_temp_type.u,
                .access_cb = ble_svc_htp_access,
                .val_handle = &ble_svc_htp_temp_type_val_handle,
                .flags = BLE_GATT_CHR_F_READ,
            }, {
                /** Intermediate Temperature Characteristic */
                .uuid = &uuid_chr_intermediate_temp.u,
                .access_cb = ble_svc_htp_access,
                .val_handle = &ble_svc_htp_intr_temp_val_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            }, {
                /** Temperature Measurement Interval Characteristic */
                .uuid = &uuid_chr_measurement_itvl.u,
                .access_cb = ble_svc_htp_access,
                .val_handle = &ble_svc_htp_msr_itvl_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_INDICATE,
                .descriptors = (struct ble_gatt_dsc_def *)(const struct ble_gatt_dsc_def[])
                {
                    {
                        .uuid = &uuid_dsc_valid_range.u,
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = ble_svc_htp_access,
                    }, {
                        0,
                    }
                },
            }, {
                0, /* No more characteristics in this service. */
            }
        },
    },
    {
        0, /* No more services. */
    },
};

/**
 * HTP access function
 */
static int
ble_svc_htp_access(uint16_t conn_handle, uint16_t attr_handle,
                   struct ble_gatt_access_ctxt *ctxt,
                   void *arg)
{
    uint16_t uuid16;
    int rc;

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_svc_htp_ctx == NULL) {
        return BLE_ATT_ERR_UNLIKELY;
    }
#endif

    uuid16 = ble_uuid_u16(ctxt->chr->uuid);
    assert(uuid16 != 0);

    switch (uuid16) {
    case BLE_SVC_HTP_CHR_UUID16_TEMP_MEASUREMENT:
        return BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_SVC_HTP_CHR_UUID16_TEMP_TYPE:
        assert(ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR);
        rc = os_mbuf_append(ctxt->om, &ble_svc_htp_temp_type,
                            sizeof(ble_svc_htp_temp_type));
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_SVC_HTP_CHR_UUID16_INTERMEDIATE_TEMP:
        return BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_SVC_HTP_CHR_UUID16_MEASUREMENT_ITVL:
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            rc = ble_svc_htp_chr_write(ctxt->om, sizeof(ble_svc_htp_temp_msr_itvl), sizeof(ble_svc_htp_temp_msr_itvl),
                                       &ble_svc_htp_temp_msr_itvl,
                                       NULL);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        } else if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            rc = os_mbuf_append(ctxt->om, &ble_svc_htp_temp_msr_itvl,
                                sizeof(ble_svc_htp_temp_msr_itvl));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        } else {
            return BLE_SVC_HS_ERR_OUT_OF_RANGE;
        }

    case BLE_SVC_HTP_DSC_UUID16_VALID_RANGE:
        /* Valid Range descriptor is read-only; minimum and maximum interval values */
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_DSC) {
            static const uint16_t valid_range[2] = {1, 65535};
            rc = os_mbuf_append(ctxt->om, valid_range, sizeof(valid_range));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

void
ble_svc_htp_on_disconnect(uint16_t conn_handle)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_svc_htp_ctx == NULL) {
        return;
    }
#endif

    if (conn_handle > MYNEWT_VAL(BLE_MAX_CONNECTIONS)) {
        return;
    }
    conn_chr_subs[conn_handle].chr_subs[TEMP_MEASUREMENT] = false;
    conn_chr_subs[conn_handle].chr_subs[INTERMEDIATE_TEMP] = false;
    conn_chr_subs[conn_handle].chr_subs[MEASUREMENT_ITVL]  = false;
}

/**
 * Returns if the characteristic is subscribed or not
 */
bool
ble_svc_htp_is_subscribed(uint16_t conn_handle, int chr)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if(ble_svc_htp_ensure_ctx_init()) {
        return false;
    }
#endif

    if (conn_handle > MYNEWT_VAL(BLE_MAX_CONNECTIONS)) {
        return false;
    }
    if (chr < 0 || chr >= 3) {
        return false;
    }
    return conn_chr_subs[conn_handle].chr_subs[chr];
}

/**
 * Stores the subscribed state of each characteristic
 *
 * @params
 * attr_handle:     Attribute handle of the characteristic
 *
 * @return 0 on success, non-zero error code otherwise.
 */
void
ble_svc_htp_subscribe(uint16_t conn_handle, uint16_t attr_handle)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if(ble_svc_htp_ensure_ctx_init()) {
        return;
    }
#endif

    if (conn_handle > MYNEWT_VAL(BLE_MAX_CONNECTIONS)) {
        return;
    }
    if (attr_handle == ble_svc_htp_temp_measurement_val_handle) {
        conn_chr_subs[conn_handle].chr_subs[TEMP_MEASUREMENT] = true;

    } else if (attr_handle == ble_svc_htp_intr_temp_val_handle) {
        conn_chr_subs[conn_handle].chr_subs[INTERMEDIATE_TEMP] = true;

    } else if (attr_handle == ble_svc_htp_msr_itvl_val_handle) {
        conn_chr_subs[conn_handle].chr_subs[MEASUREMENT_ITVL] = true;
    }
}

/**
 * Send a notification for intermediate temperature
 *
 * @return 0 on success, non-zero error code otherwise.
 */
int
ble_svc_htp_notify(uint16_t conn_handle, float temp, bool temp_unit)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if(ble_svc_htp_ensure_ctx_init()) {
        return BLE_HS_ENOMEM;
    }
#endif

    int rc;
    struct os_mbuf *txom = NULL;

    /* 0th byte is flag, next 4 bytes is the temperature */
    uint8_t flags = {0x00};

    if (temp_unit) {
        flags |= 1 << 0; /* Setting 0 th bit of flags to 1 if temp unit is Fahrenheit */
    }

    txom = ble_hs_mbuf_from_flat(&flags, sizeof(flags));
    if (!txom) {
        return BLE_HS_ENOMEM;
    }

    rc = os_mbuf_copyinto(txom, sizeof(flags), &temp, sizeof(temp));
    if (rc != 0) {
        os_mbuf_free_chain(txom);
        goto err;
    }

    rc = ble_gatts_notify_custom(conn_handle,
                                 ble_svc_htp_intr_temp_val_handle, txom);
    if (rc != 0) {
        goto err;
    }

    ble_gatts_chr_updated(ble_svc_htp_intr_temp_val_handle);
err:
    return rc;
}

/**
 * Send a indicate for temperature measurement
 *
 * @return 0 on success, non-zero error code otherwise.
 */
int
ble_svc_htp_indicate(uint16_t conn_handle, float temp, bool temp_unit)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if(ble_svc_htp_ensure_ctx_init()) {
        return BLE_HS_ENOMEM;
    }
#endif

    int rc;
    struct os_mbuf *txom = NULL;

    /* 0th byte is flag, next 4 bytes is the temperature */

    uint8_t flags = {0x00};

    if (temp_unit) {
        flags |= 1 << 0;   /* Setting 0 th bit of flags to 1 if temp unit is Fahrenheit */
    }

    txom = ble_hs_mbuf_from_flat(&flags, sizeof(flags));
    if (!txom) {
        return BLE_HS_ENOMEM;
    }

    rc = os_mbuf_copyinto(txom, sizeof(flags), &temp, sizeof(temp));
    if (rc != 0) {
        os_mbuf_free_chain(txom);
        return rc;
    }

    rc = ble_gatts_indicate_custom(conn_handle,
                                   ble_svc_htp_temp_measurement_val_handle, txom);
    return rc;
}


/**
 * Writes the received value from a characteristic write to
 * the given destination.
 */
static int
ble_svc_htp_chr_write(struct os_mbuf *om, uint16_t min_len,
                      uint16_t max_len, void *dst,
                      uint16_t *len)
{
    uint16_t om_len;
    int rc;

    om_len = OS_MBUF_PKTLEN(om);
    if (om_len < min_len || om_len > max_len) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    rc = ble_hs_mbuf_to_flat(om, dst, max_len, len);
    if (rc != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    return 0;
}

void
ble_svc_htp_init(void)
{
    int rc;

    /* Ensure this function only gets called by sysinit. */
    SYSINIT_ASSERT_ACTIVE();

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if(ble_svc_htp_ensure_ctx_init()) {
        SYSINIT_PANIC_ASSERT(0);
        return;
    }
#endif

    rc = ble_gatts_count_cfg(ble_svc_htp_defs);
    SYSINIT_PANIC_ASSERT(rc == 0);

    rc = ble_gatts_add_svcs(ble_svc_htp_defs);
    SYSINIT_PANIC_ASSERT(rc == 0);

    ble_svc_htp_temp_type = 2;
    ble_svc_htp_temp_msr_itvl = 2; /* 2 sec */

    memset(&conn_chr_subs, 0, sizeof(conn_chr_subs));
}
#endif
