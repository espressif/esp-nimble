/*
 * Licensed to the Apache Software Foundation (ASF) under one
 * or more contributor license agreements.  See the NOTICE file
 * distributed with this work for additional information
 * regarding copyright ownership.  The ASF licenses this file
 * to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance
 * with the License.  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing,
 * software distributed under the License is distributed on an
 * "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
 * KIND, either express or implied.  See the License for the
 * specific language governing permissions and limitations
 * under the License.
 */

#include <assert.h>
#include <string.h>
#include <stdlib.h>
#include "host/ble_hs.h"
#include "ble_hs_priv.h"
#include "ble_gattc_cache_priv.h"
#include "esp_nimble_mem.h"
#include "host/ble_hs_log.h"

#if MYNEWT_VAL(BLE_GATT_CACHING)
/* Gatt Procedure macros */
#define BLE_GATT_OP_DISC_ALL_SVCS               1
#define BLE_GATT_OP_DISC_SVC_UUID               2
#define BLE_GATT_OP_FIND_INC_SVCS               3
#define BLE_GATT_OP_DISC_ALL_CHRS               4
#define BLE_GATT_OP_DISC_CHR_UUID               5
#define BLE_GATT_OP_DISC_ALL_DSCS               6

#define CHECK_CACHE_CONN_STATE_LOCKED(cache_state, cb, cb_arg, opcode, \
                                       s_handle, e_handle, p_uuid) \
    if (ble_hs_cfg.gatt_use_cache == 0) { \
        ble_hs_unlock_nested(); \
        return BLE_HS_ENOTSUP; \
    } \
    op = &conn->pending_op; \
    switch(cache_state) { \
    case SVC_DISC_IN_PROGRESS: \
        if((void*)ble_gattc_cache_conn_svc_disced == cb) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EINVAL; \
        } \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        ble_hs_unlock_nested(); \
        if (rc != 0) { \
            return rc; \
        } \
        return 0; \
    case CHR_DISC_IN_PROGRESS: \
       if((void*)ble_gattc_cache_conn_chr_disced == cb) { \
           ble_hs_unlock_nested(); \
           return BLE_HS_EINVAL; \
       } \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        ble_hs_unlock_nested(); \
        if (rc != 0) { \
            return rc; \
        } \
        return 0; \
    case INC_DISC_IN_PROGRESS: \
       if((void *)ble_gattc_cache_conn_inc_disced == cb) { \
           ble_hs_unlock_nested(); \
           return BLE_HS_EINVAL; \
        } \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        ble_hs_unlock_nested(); \
        if (rc != 0) { \
            return rc; \
        } \
        return 0; \
    case DSC_DISC_IN_PROGRESS: \
       if((void*)ble_gattc_cache_conn_dsc_disced == cb) { \
           ble_hs_unlock_nested(); \
           return BLE_HS_EINVAL; \
       } \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        ble_hs_unlock_nested(); \
        if (rc != 0) { \
            return rc; \
        } \
        return 0; \
    case VERIFY_IN_PROGRESS: \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        ble_hs_unlock_nested(); \
        if (rc != 0) { \
            return rc; \
        } \
        return 0; \
    case CACHE_INVALID: \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        if (rc != 0) { \
            ble_hs_unlock_nested(); \
            return rc; \
        } \
        /* start discovery here */ \
        BLE_HS_LOG(INFO, "Cache not valid"); \
        ble_gattc_cache_conn_disc_start_schedule_locked(conn); \
        ble_hs_unlock_nested(); \
        return 0; \
    case CACHE_VERIFIED: \
        if (op->active) { \
            ble_hs_unlock_nested(); \
            return BLE_HS_EBUSY; \
        } \
        rc = ble_gattc_cache_conn_fill_op(op, s_handle, e_handle, p_uuid, cb, \
                                          cb_arg, opcode); \
        if (rc != 0) { \
            ble_hs_unlock_nested(); \
            return rc; \
        } \
        break; \
    default: \
        ble_hs_unlock_nested(); \
        return BLE_HS_EINVAL; \
    }
#define BLE_SVC_GATT_CHR_SERVICE_CHANGED_UUID16     0x2a05

SLIST_HEAD(ble_gattc_cache_conn_struct, ble_gattc_cache_conn);

#if !MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
static void *ble_gattc_cache_conn_svc_mem;
static struct os_mempool ble_gattc_cache_conn_svc_pool;

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static void *ble_gattc_cache_conn_incl_svc_mem;
static struct os_mempool ble_gattc_cache_conn_incl_svc_pool;
#endif

static void *ble_gattc_cache_conn_chr_mem;
static struct os_mempool ble_gattc_cache_conn_chr_pool;

static void *ble_gattc_cache_conn_dsc_mem;
static struct os_mempool ble_gattc_cache_conn_dsc_pool;

static void *ble_gattc_cache_conn_mem;
static struct os_mempool ble_gattc_cache_conn_pool;

static SLIST_HEAD(, ble_gattc_cache_conn) ble_gattc_cache_conns;

static struct ble_gatt_error ble_gattc_cache_conn_error;
#endif

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
typedef struct {
    void *_ble_gattc_cache_conn_svc_mem;
    struct os_mempool _ble_gattc_cache_conn_svc_pool;

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    void *_ble_gattc_cache_conn_incl_svc_mem;
    struct os_mempool _ble_gattc_cache_conn_incl_svc_pool;
#endif

    void *_ble_gattc_cache_conn_chr_mem;
    struct os_mempool _ble_gattc_cache_conn_chr_pool;

    void *_ble_gattc_cache_conn_dsc_mem;
    struct os_mempool _ble_gattc_cache_conn_dsc_pool;

    void *_ble_gattc_cache_conn_mem;
    struct os_mempool _ble_gattc_cache_conn_pool;

    SLIST_HEAD(, ble_gattc_cache_conn) _ble_gattc_cache_conns;

    struct ble_gatt_error _ble_gattc_cache_conn_error;
} ble_gattc_cache_conn_static_vars_t;

static ble_gattc_cache_conn_static_vars_t * ble_gattc_cache_conn_static_vars = NULL;

#define ble_gattc_cache_conn_svc_mem (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_svc_mem)
#define ble_gattc_cache_conn_svc_pool (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_svc_pool)
#define ble_gattc_cache_conn_incl_svc_mem (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_incl_svc_mem)
#define ble_gattc_cache_conn_incl_svc_pool (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_incl_svc_pool)
#define ble_gattc_cache_conn_chr_mem (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_chr_mem)
#define ble_gattc_cache_conn_chr_pool (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_chr_pool)
#define ble_gattc_cache_conn_dsc_mem (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_dsc_mem)
#define ble_gattc_cache_conn_dsc_pool (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_dsc_pool)
#define ble_gattc_cache_conn_mem (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_mem)
#define ble_gattc_cache_conn_pool (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_pool)
#define ble_gattc_cache_conns (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conns)
#define ble_gattc_cache_conn_error (ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conn_error)
#endif

static struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find_range(struct ble_gattc_cache_conn *ble_gattc_cache_conn, uint16_t attr_handle);

static struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find(struct ble_gattc_cache_conn *ble_gattc_cache_conn, uint16_t svc_start_handle,
                              struct ble_gattc_cache_conn_svc **out_prev);

int
ble_gattc_cache_conn_svc_is_empty(const struct ble_gattc_cache_conn_svc *svc);

uint16_t
ble_gattc_cache_conn_chr_end_handle(const struct ble_gattc_cache_conn_svc *svc, const struct ble_gattc_cache_conn_chr *chr);

int
ble_gattc_cache_conn_chr_is_empty(const struct ble_gattc_cache_conn_svc *svc, const struct ble_gattc_cache_conn_chr *chr);

static struct ble_gattc_cache_conn_chr *
ble_gattc_cache_conn_chr_find(const struct ble_gattc_cache_conn_svc *svc, uint16_t chr_val_handle,
                              struct ble_gattc_cache_conn_chr **out_prev);

#if MYNEWT_VAL(BLE_GATTC)
static int
ble_gattc_cache_conn_disc(struct ble_gattc_cache_conn *peer);

static void
ble_gattc_cache_conn_disc_chrs(struct ble_gattc_cache_conn *ble_gattc_cache_conn);

static void
ble_gattc_cache_conn_disc_incs(struct ble_gattc_cache_conn *ble_gattc_cache_conn);

static void
ble_gattc_cache_conn_disc_dscs(struct ble_gattc_cache_conn *peer);

static void
ble_gattc_cache_conn_pending_op_fail(struct ble_gattc_cache_conn *peer, int status);

static void
ble_gattc_cache_conn_disc_start_schedule_locked(
    struct ble_gattc_cache_conn *peer);

static bool
ble_gattc_cache_conn_pending_schedule_locked(
    struct ble_gattc_cache_conn *peer);

static void ble_gattc_cache_search_all_svcs_cb(struct ble_npl_event *ev);
static void
ble_gattc_cache_conn_search_svc_by_uuid_cb(struct ble_npl_event *ev);
static void
ble_gattc_cache_conn_search_inc_svcs_cb(struct ble_npl_event *ev);
static void
ble_gattc_cache_conn_search_all_chrs_cb(struct ble_npl_event *ev);
static void
ble_gattc_cache_conn_search_chrs_by_uuid_cb(struct ble_npl_event *ev);
static void
ble_gattc_cache_conn_search_all_dscs_cb(struct ble_npl_event *ev);

static void
ble_gattc_cache_conn_pending_op_dispatch(
    uint16_t conn_handle, const struct ble_gattc_cache_conn_op *op, int status);

static int
ble_gattc_cache_conn_fill_op(struct ble_gattc_cache_conn_op *op,
                             uint16_t start_handle, uint16_t end_handle,
                             const ble_uuid_t *uuid, void *cb, void *cb_arg,
                             uint8_t cb_type);

static bool
ble_gattc_cache_conn_take_op(struct ble_gattc_cache_conn *peer,
                             struct ble_gattc_cache_conn_op *out_op);

static struct ble_gatt_error *
ble_gattc_cache_error(int status, uint16_t att_handle);
#endif

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
static ble_gattc_cache_conn_static_vars_t *
ble_gattc_cache_conn_static_vars_init(void)
{
    if (ble_gattc_cache_conn_static_vars == NULL) {
        ble_gattc_cache_conn_static_vars =
            nimble_platform_mem_calloc(1, sizeof(ble_gattc_cache_conn_static_vars_t));
        if (ble_gattc_cache_conn_static_vars == NULL) {
            return NULL;
        }
    }

    return ble_gattc_cache_conn_static_vars;
}
#endif

struct ble_gattc_cache_conn *
ble_gattc_cache_conn_find(uint16_t conn_handle)
{
    struct ble_gattc_cache_conn *ble_gattc_cache_conn;

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars == NULL) {
        if (ble_gattc_cache_conn_static_vars_init() == NULL) {
            return NULL;
        }
        SLIST_INIT(&ble_gattc_cache_conn_static_vars->_ble_gattc_cache_conns);
    }
    else if (SLIST_FIRST(&ble_gattc_cache_conns) == NULL) {
        SLIST_INIT(&ble_gattc_cache_conns);
    }
#endif
    SLIST_FOREACH(ble_gattc_cache_conn, &ble_gattc_cache_conns, next) {
        if (ble_gattc_cache_conn->conn_handle == conn_handle) {
            return ble_gattc_cache_conn;
        }
    }

    return NULL;
}

struct ble_gattc_cache_conn *
ble_gattc_cache_conn_find_by_addr(ble_addr_t peer_addr)
{
    struct ble_gattc_cache_conn *ble_gattc_cache_conn;
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars == NULL) {
        return NULL;
    }
#endif
    SLIST_FOREACH(ble_gattc_cache_conn, &ble_gattc_cache_conns, next) {
        if (memcmp(&ble_gattc_cache_conn->ble_gattc_cache_conn_addr, &peer_addr, sizeof(peer_addr)) == 0) {
            return ble_gattc_cache_conn;
        }
    }
    return NULL;
}

static bool
ble_gattc_cache_conn_svc_limit_reached(const struct ble_gattc_cache_conn *peer)
{
    const struct ble_gattc_cache_conn_svc *svc;
    size_t count;

    count = 0;
    SLIST_FOREACH(svc, &peer->svcs, next) {
        count++;
    }

    return count >= MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS) *
                    MYNEWT_VAL(BLE_GATT_CACHING_MAX_SVCS);
}

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static bool
ble_gattc_cache_conn_inc_limit_reached(const struct ble_gattc_cache_conn *peer)
{
    const struct ble_gattc_cache_conn_incl_svc *incl_svc;
    const struct ble_gattc_cache_conn_svc *svc;
    size_t count;

    count = 0;
    SLIST_FOREACH(svc, &peer->svcs, next) {
        SLIST_FOREACH(incl_svc, &svc->incl_svc, next) {
            count++;
        }
    }

    return count >= MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS) *
                    MYNEWT_VAL(BLE_GATT_CACHING_MAX_INCL_SVCS);
}
#endif

static bool
ble_gattc_cache_conn_chr_limit_reached(const struct ble_gattc_cache_conn *peer)
{
    const struct ble_gattc_cache_conn_chr *chr;
    const struct ble_gattc_cache_conn_svc *svc;
    size_t count;

    count = 0;
    SLIST_FOREACH(svc, &peer->svcs, next) {
        SLIST_FOREACH(chr, &svc->chrs, next) {
            count++;
        }
    }

    return count >= MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS) *
                    MYNEWT_VAL(BLE_GATT_CACHING_MAX_CHRS);
}

static bool
ble_gattc_cache_conn_dsc_limit_reached(const struct ble_gattc_cache_conn *peer)
{
    const struct ble_gattc_cache_conn_dsc *dsc;
    const struct ble_gattc_cache_conn_chr *chr;
    const struct ble_gattc_cache_conn_svc *svc;
    size_t count;

    count = 0;
    SLIST_FOREACH(svc, &peer->svcs, next) {
        SLIST_FOREACH(chr, &svc->chrs, next) {
            SLIST_FOREACH(dsc, &chr->dscs, next) {
                count++;
            }
        }
    }

    return count >= MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS) *
                    MYNEWT_VAL(BLE_GATT_CACHING_MAX_DSCS);
}

static struct ble_gattc_cache_conn_dsc *
ble_gattc_cache_conn_dsc_find_prev(const struct ble_gattc_cache_conn_chr *chr, uint16_t dsc_handle)
{
    struct ble_gattc_cache_conn_dsc *prev;
    struct ble_gattc_cache_conn_dsc *dsc;

    prev = NULL;
    SLIST_FOREACH(dsc, &chr->dscs, next) {
        if (dsc->dsc.handle >= dsc_handle) {
            break;
        }

        prev = dsc;
    }

    return prev;
}

static struct ble_gattc_cache_conn_dsc *
ble_gattc_cache_conn_dsc_find(const struct ble_gattc_cache_conn_chr *chr, uint16_t dsc_handle,
                              struct ble_gattc_cache_conn_dsc **out_prev)
{
    struct ble_gattc_cache_conn_dsc *prev;
    struct ble_gattc_cache_conn_dsc *dsc;

    prev = ble_gattc_cache_conn_dsc_find_prev(chr, dsc_handle);
    if (prev == NULL) {
        dsc = SLIST_FIRST(&chr->dscs);
    } else {
        dsc = SLIST_NEXT(prev, next);
    }

    if (dsc != NULL && dsc->dsc.handle != dsc_handle) {
        dsc = NULL;
    }

    if (out_prev != NULL) {
        *out_prev = prev;
    }
    return dsc;
}

static struct ble_gattc_cache_conn_chr *
ble_gattc_cache_conn_chr_find_range(const struct ble_gattc_cache_conn_svc *svc, uint16_t dsc_handle)
{
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_chr *prev = NULL;

    SLIST_FOREACH(chr, &svc->chrs, next) {
        if (chr->chr.val_handle <= (dsc_handle)) {
            prev = chr;
        } else {
            break;
        }
    }
    return prev;
}

static int
ble_gattc_cache_conn_dsc_add_locked(ble_addr_t peer_addr,
                                    uint16_t chr_val_handle,
                                    const struct ble_gatt_dsc *gatt_dsc)
{
    struct ble_gattc_cache_conn_dsc *prev;
    struct ble_gattc_cache_conn_dsc *dsc;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn *peer;

    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Conn not found");
        return BLE_HS_EUNKNOWN;
    }

    svc = ble_gattc_cache_conn_svc_find_range(peer, gatt_dsc->handle);
    if (svc == NULL) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    if (chr_val_handle == 0) {
        chr = ble_gattc_cache_conn_chr_find_range(svc, gatt_dsc->handle);
    } else {
        chr = ble_gattc_cache_conn_chr_find(svc, chr_val_handle, NULL);
    }

    if (chr == NULL) {
        BLE_HS_LOG(ERROR, "Couldn't find characteristc for dsc handle = %d", gatt_dsc->handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    if (gatt_dsc->handle <= chr->chr.val_handle ||
        gatt_dsc->handle > ble_gattc_cache_conn_chr_end_handle(svc, chr)) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EBADDATA);
        return BLE_HS_EBADDATA;
    }

    dsc = ble_gattc_cache_conn_dsc_find(chr, gatt_dsc->handle, &prev);
    if (dsc != NULL) {
        BLE_HS_LOG(DEBUG, "Descriptor already discovered.");
        /* Descriptor already discovered. */
        return 0;
    }

    if (ble_gattc_cache_conn_dsc_limit_reached(peer)) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }

    dsc = os_memblock_get(&ble_gattc_cache_conn_dsc_pool);
    if (dsc == NULL) {
        /* Out of memory. */
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }
    memset(dsc, 0, sizeof * dsc);

    dsc->dsc = *gatt_dsc;

    if (prev == NULL) {
        SLIST_INSERT_HEAD(&chr->dscs, dsc, next);
    } else {
        SLIST_INSERT_AFTER(prev, dsc, next);
    }

    BLE_HS_LOG(DEBUG, "Descriptor added with handle = %d", dsc->dsc.handle);

    return 0;
}

int
ble_gattc_cache_conn_dsc_add(ble_addr_t peer_addr, uint16_t chr_val_handle,
                             const struct ble_gatt_dsc *gatt_dsc)
{
    int rc;

    ble_hs_lock_nested();
    rc = ble_gattc_cache_conn_dsc_add_locked(peer_addr, chr_val_handle,
                                             gatt_dsc);
    ble_hs_unlock_nested();
    return rc;
}

uint16_t
ble_gattc_cache_conn_chr_end_handle(const struct ble_gattc_cache_conn_svc *svc, const struct ble_gattc_cache_conn_chr *chr)
{
    const struct ble_gattc_cache_conn_chr *next_chr;

    next_chr = SLIST_NEXT(chr, next);
    if (next_chr != NULL) {
        uint16_t end = next_chr->chr.def_handle - 1;
        if (end < chr->chr.val_handle) {
            end = chr->chr.val_handle;
        }
        return end;
    } else {
        return svc->svc.end_handle;
    }
}

int
ble_gattc_cache_conn_chr_is_empty(const struct ble_gattc_cache_conn_svc *svc, const struct ble_gattc_cache_conn_chr *chr)
{
    return ble_gattc_cache_conn_chr_end_handle(svc, chr) <= chr->chr.val_handle;
}

static struct ble_gattc_cache_conn_chr *
ble_gattc_cache_conn_chr_find_prev(const struct ble_gattc_cache_conn_svc *svc, uint16_t chr_val_handle)
{
    struct ble_gattc_cache_conn_chr *prev;
    struct ble_gattc_cache_conn_chr *chr;

    prev = NULL;
    SLIST_FOREACH(chr, &svc->chrs, next) {
        if (chr->chr.val_handle >= chr_val_handle) {
            break;
        }

        prev = chr;
    }

    return prev;
}

static struct ble_gattc_cache_conn_chr *
ble_gattc_cache_conn_chr_find(const struct ble_gattc_cache_conn_svc *svc, uint16_t chr_val_handle,
                              struct ble_gattc_cache_conn_chr **out_prev)
{
    struct ble_gattc_cache_conn_chr *prev;
    struct ble_gattc_cache_conn_chr *chr;

    prev = ble_gattc_cache_conn_chr_find_prev(svc, chr_val_handle);
    if (prev == NULL) {
        chr = SLIST_FIRST(&svc->chrs);
    } else {
        chr = SLIST_NEXT(prev, next);
    }

    if (chr != NULL && chr->chr.val_handle != chr_val_handle) {
        chr = NULL;
    }

    if (out_prev != NULL) {
        *out_prev = prev;
    }
    return chr;
}

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static void
ble_gattc_cache_conn_incl_svc_delete(struct ble_gattc_cache_conn_incl_svc *incl_svc)
{
    os_memblock_put(&ble_gattc_cache_conn_incl_svc_pool, incl_svc);
}
#endif
static void
ble_gattc_cache_conn_chr_delete(struct ble_gattc_cache_conn_chr *chr)
{
    struct ble_gattc_cache_conn_dsc *dsc;

    while ((dsc = SLIST_FIRST(&chr->dscs)) != NULL) {
        SLIST_REMOVE_HEAD(&chr->dscs, next);
        os_memblock_put(&ble_gattc_cache_conn_dsc_pool, dsc);
    }

    os_memblock_put(&ble_gattc_cache_conn_chr_pool, chr);
}

#if MYNEWT_VAL(BLE_GATTC)
static int
ble_gattc_cache_conn_db_hash_read(uint16_t conn_handle,
                                  const struct ble_gatt_error *error,
                                  struct ble_gatt_attr *attr,
                                  void *arg)
{
    uint16_t res;
    struct ble_gattc_cache_conn *peer;

    peer = arg;
    if (error->status == BLE_HS_EDONE) {
        return 0;
    }
    if (error->status != 0) {
        res = error->status;
        return res;
    }
    if (attr == NULL || attr->om == NULL ||
        OS_MBUF_PKTLEN(attr->om) != sizeof(peer->database_hash)) {
        return BLE_HS_EBADDATA;
    }
    res = ble_hs_mbuf_to_flat(attr->om, peer->database_hash, sizeof(uint8_t) * 16, NULL);
    return res;
}
#endif

static const struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find_uuid(const struct ble_gattc_cache_conn *ble_gattc_cache_conn, const ble_uuid_t *uuid)
{
    const struct ble_gattc_cache_conn_svc *svc;

    SLIST_FOREACH(svc, &ble_gattc_cache_conn->svcs, next) {
        if (ble_uuid_cmp(&svc->svc.uuid.u, uuid) == 0) {
            return svc;
        }
    }

    return NULL;
}

static const struct ble_gattc_cache_conn_chr *
ble_gattc_cache_conn_chr_find_uuid(const struct ble_gattc_cache_conn *ble_gattc_cache_conn, const ble_uuid_t *svc_uuid,
                                   const ble_uuid_t *chr_uuid)
{
    const struct ble_gattc_cache_conn_svc *svc;
    const struct ble_gattc_cache_conn_chr *chr;

    svc = ble_gattc_cache_conn_svc_find_uuid(ble_gattc_cache_conn, svc_uuid);
    if (svc == NULL) {
        return NULL;
    }

    SLIST_FOREACH(chr, &svc->chrs, next) {
        if (ble_uuid_cmp(&chr->chr.uuid.u, chr_uuid) == 0) {
            return chr;
        }
    }

    return NULL;
}

static int
ble_gattc_cache_conn_chr_add_locked(ble_addr_t peer_addr,
                                    uint16_t svc_start_handle,
                                    const struct ble_gatt_chr *gatt_chr)
{
    struct ble_gattc_cache_conn_chr *prev;
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn *peer;

    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Peer not found");
        return BLE_HS_EUNKNOWN;
    }

    if (svc_start_handle == 0) {
        svc = ble_gattc_cache_conn_svc_find_range(peer, gatt_chr->val_handle);
    } else {
        svc = ble_gattc_cache_conn_svc_find(peer, svc_start_handle, NULL);
    }

    if (svc == NULL) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    if (gatt_chr->def_handle <= svc->svc.start_handle ||
        gatt_chr->def_handle >= gatt_chr->val_handle ||
        gatt_chr->val_handle > svc->svc.end_handle) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EBADDATA);
        return BLE_HS_EBADDATA;
    }

    chr = ble_gattc_cache_conn_chr_find(svc, gatt_chr->val_handle, &prev);
    if (chr != NULL) {
        /* Characteristic already discovered. */
        return 0;
    }

    if (ble_gattc_cache_conn_chr_limit_reached(peer)) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }

    chr = os_memblock_get(&ble_gattc_cache_conn_chr_pool);
    if (chr == NULL) {
        /* Out of memory. */
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }
    memset(chr, 0, sizeof * chr);

    chr->chr = *gatt_chr;

    if (prev == NULL) {
        SLIST_INSERT_HEAD(&svc->chrs, chr, next);
    } else {
        SLIST_INSERT_AFTER(prev, chr, next);
    }

    /* ble_gattc_db_hash_chr_present(chr->chr.uuid.u16); */

    BLE_HS_LOG(DEBUG, "Characteristic added with def_handle = %d and val_handle = %d",
               chr->chr.def_handle, chr->chr.val_handle);

    return 0;
}

int
ble_gattc_cache_conn_chr_add(ble_addr_t peer_addr, uint16_t svc_start_handle,
                             const struct ble_gatt_chr *gatt_chr)
{
    int rc;

    ble_hs_lock_nested();
    rc = ble_gattc_cache_conn_chr_add_locked(peer_addr, svc_start_handle,
                                             gatt_chr);
    ble_hs_unlock_nested();
    return rc;
}

int
ble_gattc_cache_conn_svc_is_empty(const struct ble_gattc_cache_conn_svc *svc)
{
    return svc->svc.end_handle <= svc->svc.start_handle;
}

static struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find_prev(struct ble_gattc_cache_conn *peer, uint16_t svc_start_handle)
{
    struct ble_gattc_cache_conn_svc *prev;
    struct ble_gattc_cache_conn_svc *svc;

    prev = NULL;
    SLIST_FOREACH(svc, &peer->svcs, next) {
        if (svc->svc.start_handle >= svc_start_handle) {
            break;
        }

        prev = svc;
    }

    return prev;
}

static struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find(struct ble_gattc_cache_conn *ble_gattc_cache_conn, uint16_t svc_start_handle,
                              struct ble_gattc_cache_conn_svc **out_prev)
{
    struct ble_gattc_cache_conn_svc *prev;
    struct ble_gattc_cache_conn_svc *svc;

    prev = ble_gattc_cache_conn_svc_find_prev(ble_gattc_cache_conn, svc_start_handle);
    if (prev == NULL) {
        svc = SLIST_FIRST(&ble_gattc_cache_conn->svcs);
    } else {
        svc = SLIST_NEXT(prev, next);
    }

    if (svc != NULL && svc->svc.start_handle != svc_start_handle) {
        svc = NULL;
    }

    if (out_prev != NULL) {
        *out_prev = prev;
    }
    return svc;
}

static struct ble_gattc_cache_conn_svc *
ble_gattc_cache_conn_svc_find_range(struct ble_gattc_cache_conn *ble_gattc_cache_conn, uint16_t attr_handle)
{
    struct ble_gattc_cache_conn_svc *svc;

    SLIST_FOREACH(svc, &ble_gattc_cache_conn->svcs, next) {
        if (svc->svc.start_handle <= attr_handle &&
                svc->svc.end_handle >= attr_handle) {

            return svc;
        }
    }

    return NULL;
}

const struct ble_gattc_cache_conn_dsc *
ble_gattc_cache_conn_dsc_find_uuid(const struct ble_gattc_cache_conn *ble_gattc_cache_conn, const ble_uuid_t *svc_uuid,
                                   const ble_uuid_t *chr_uuid, const ble_uuid_t *dsc_uuid)
{
    const struct ble_gattc_cache_conn_chr *chr;
    const struct ble_gattc_cache_conn_dsc *dsc;

    chr = ble_gattc_cache_conn_chr_find_uuid(ble_gattc_cache_conn, svc_uuid, chr_uuid);
    if (chr == NULL) {
        return NULL;
    }

    SLIST_FOREACH(dsc, &chr->dscs, next) {
        if (ble_uuid_cmp(&dsc->dsc.uuid.u, dsc_uuid) == 0) {
            return dsc;
        }
    }

    return NULL;
}

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static struct ble_gattc_cache_conn_incl_svc *
ble_gattc_cache_conn_incl_svc_find_prev(const struct ble_gattc_cache_conn_svc *svc, uint16_t incl_svc_handle)
{
    struct ble_gattc_cache_conn_incl_svc *prev;
    struct ble_gattc_cache_conn_incl_svc *incl_svc;

    prev = NULL;
    SLIST_FOREACH(incl_svc, &svc->incl_svc, next) {
        if (incl_svc->svc.handle >= incl_svc_handle) {
            break;
        }

        prev = incl_svc;
    }

    return prev;
}

static struct ble_gattc_cache_conn_incl_svc *
ble_gattc_cache_conn_incl_svc_find(const struct ble_gattc_cache_conn_svc *svc, uint16_t incl_svc_handle,
                              struct ble_gattc_cache_conn_incl_svc **out_prev)
{
    struct ble_gattc_cache_conn_incl_svc *prev;
    struct ble_gattc_cache_conn_incl_svc *incl_svc;

    prev = ble_gattc_cache_conn_incl_svc_find_prev(svc, incl_svc_handle);
    if (prev == NULL) {
        incl_svc = SLIST_FIRST(&svc->incl_svc);
    } else {
        incl_svc = SLIST_NEXT(prev, next);
    }

    if (incl_svc != NULL && incl_svc->svc.handle != incl_svc_handle) {
        incl_svc = NULL;
    }

    if (out_prev != NULL) {
        *out_prev = prev;
    }
    return incl_svc;
}
#endif

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static int
ble_gattc_cache_conn_inc_add_locked(ble_addr_t peer_addr,
                                    const struct ble_gatt_incl_svc *gatt_svc)
#else
static int
ble_gattc_cache_conn_inc_add_locked(ble_addr_t peer_addr,
                                    const struct ble_gatt_svc *gatt_svc)
#endif
{
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_svc *prev;
    struct ble_gattc_cache_conn *peer;

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *incl_svc;
    struct ble_gattc_cache_conn_incl_svc *incl_svc_prev;
    struct ble_gattc_cache_conn_svc *cur_svc;
#endif

    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Peer not found");
        return BLE_HS_EUNKNOWN;
    }

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    cur_svc = ble_gattc_cache_conn_svc_find_range(peer, gatt_svc->handle);
    if (cur_svc == NULL) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    incl_svc = ble_gattc_cache_conn_incl_svc_find(cur_svc, gatt_svc->handle,
                                                  &incl_svc_prev);
    if (incl_svc != NULL) {
        /* Already discovered. */
        return 0;
    }

    if (ble_gattc_cache_conn_inc_limit_reached(peer)) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }
#endif

    svc = ble_gattc_cache_conn_svc_find(peer, gatt_svc->start_handle, &prev);

    if (!svc) {
        /* Secondary Service */
        if (ble_gattc_cache_conn_svc_limit_reached(peer)) {
            BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
            return BLE_HS_ENOMEM;
        }

        svc = os_memblock_get(&ble_gattc_cache_conn_svc_pool);
        if (svc == NULL) {
            /* Out of memory. */
            BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
            return BLE_HS_ENOMEM;
        }

        memset(svc, 0, sizeof * svc);

        svc->type = BLE_GATT_SVC_TYPE_SECONDARY;
        svc->svc.start_handle = gatt_svc->start_handle;
        svc->svc.end_handle = gatt_svc->end_handle;
        memcpy(&svc->svc.uuid, &gatt_svc->uuid, sizeof(ble_uuid_any_t));

        SLIST_INIT(&svc->chrs);
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        SLIST_INIT(&svc->incl_svc);
#endif
        if (prev == NULL) {
            SLIST_INSERT_HEAD(&peer->svcs, svc, next);
        } else {
            SLIST_INSERT_AFTER(prev, svc, next);
        }

        BLE_HS_LOG(DEBUG, "Secondary Svc added with start_handle = %d , end_handle = %d",
                   gatt_svc->start_handle, gatt_svc->end_handle);
    }

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    incl_svc = os_memblock_get(&ble_gattc_cache_conn_incl_svc_pool);
    if (incl_svc == NULL) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }

    incl_svc->svc.handle = gatt_svc->handle;
    incl_svc->svc.start_handle = gatt_svc->start_handle;
    incl_svc->svc.end_handle = gatt_svc->end_handle;
    memcpy(&incl_svc->svc.uuid, &gatt_svc->uuid, sizeof(ble_uuid_any_t));

    if (incl_svc_prev == NULL) {
        SLIST_INSERT_HEAD(&cur_svc->incl_svc, incl_svc, next);
    } else {
        SLIST_INSERT_AFTER(incl_svc_prev, incl_svc, next);
    }

    BLE_HS_LOG(DEBUG, "Inc added with handle = %d",
               gatt_svc->handle);
#endif
    return 0;
}

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
int
ble_gattc_cache_conn_inc_add(ble_addr_t peer_addr,
                             const struct ble_gatt_incl_svc *gatt_svc)
#else
int
ble_gattc_cache_conn_inc_add(ble_addr_t peer_addr,
                             const struct ble_gatt_svc *gatt_svc)
#endif
{
    int rc;

    ble_hs_lock_nested();
    rc = ble_gattc_cache_conn_inc_add_locked(peer_addr, gatt_svc);
    ble_hs_unlock_nested();
    return rc;
}

static int
ble_gattc_cache_conn_svc_add_locked(ble_addr_t peer_addr,
                                    const struct ble_gatt_svc *gatt_svc,
                                    bool is_primary)
{
    struct ble_gattc_cache_conn_svc *prev;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn *peer;

    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Peer not found");
        return BLE_HS_EUNKNOWN;
    }

    svc = ble_gattc_cache_conn_svc_find(peer, gatt_svc->start_handle, &prev);
    if (svc != NULL) {
        /* Service already discovered. */
        return 0;
    }

    if (ble_gattc_cache_conn_svc_limit_reached(peer)) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }

    svc = os_memblock_get(&ble_gattc_cache_conn_svc_pool);
    if (svc == NULL) {
        /* Out of memory. */
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }
    memset(svc, 0, sizeof * svc);

    if (is_primary) {
        svc->type = BLE_GATT_SVC_TYPE_PRIMARY;
    } else {
        svc->type = BLE_GATT_SVC_TYPE_SECONDARY;
    }

    svc->svc = *gatt_svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    SLIST_INIT(&svc->incl_svc);
#endif
    SLIST_INIT(&svc->chrs);

    if (prev == NULL) {
        SLIST_INSERT_HEAD(&peer->svcs, svc, next);
    } else {
        SLIST_INSERT_AFTER(prev, svc, next);
    }

    BLE_HS_LOG(DEBUG, "Service added with start_handle = %d and end_handle = %d",
               gatt_svc->start_handle, gatt_svc->end_handle);

    return 0;
}

int
ble_gattc_cache_conn_svc_add(ble_addr_t peer_addr,
                             const struct ble_gatt_svc *gatt_svc,
                             bool is_primary)
{
    int rc;

    ble_hs_lock_nested();
    rc = ble_gattc_cache_conn_svc_add_locked(peer_addr, gatt_svc, is_primary);
    ble_hs_unlock_nested();
    return rc;
}

static void
ble_gattc_cache_conn_svc_delete(struct ble_gattc_cache_conn_svc *svc)
{
    struct ble_gattc_cache_conn_chr *chr;

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *incl_svc;
    // Free included services
    while ((incl_svc = SLIST_FIRST(&svc->incl_svc)) != NULL) {
        SLIST_REMOVE_HEAD(&svc->incl_svc, next);
        ble_gattc_cache_conn_incl_svc_delete(incl_svc);
    }
#endif
    while ((chr = SLIST_FIRST(&svc->chrs)) != NULL) {
        SLIST_REMOVE_HEAD(&svc->chrs, next);
        ble_gattc_cache_conn_chr_delete(chr);
    }

    os_memblock_put(&ble_gattc_cache_conn_svc_pool, svc);
}

size_t
ble_gattc_cache_conn_get_db_size(struct ble_gattc_cache_conn *peer)
{
    if (peer == NULL) {
        return 0;
    }

    size_t db_size = 0;
    struct ble_gattc_cache_conn_svc *svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *included_svc;
#endif
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;

    SLIST_FOREACH(svc, &peer->svcs, next) {
        db_size++;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        SLIST_FOREACH(included_svc, &svc->incl_svc, next) {
            db_size++;
        }
#endif
        SLIST_FOREACH(chr, &svc->chrs, next) {
            db_size++;
            SLIST_FOREACH(dsc, &chr->dscs, next) {
                db_size++;
            }
        }
    }

    return db_size;
}

size_t
ble_gattc_get_db_size_with_handle(struct ble_gattc_cache_conn *peer, uint16_t start_handle, uint16_t end_handle)
{
    if (peer == NULL || SLIST_EMPTY(&peer->svcs)) {
        return 0;
    }

    struct ble_gattc_cache_conn_svc *svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *included_svc;
#endif
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;
    size_t db_size = 0;

    SLIST_FOREACH(svc, &peer->svcs, next) {
        if (svc->svc.end_handle < start_handle) {
            continue;
        }
        if (svc->svc.start_handle > end_handle) {
            break;
        }

        if (svc->svc.start_handle >= start_handle) {
            db_size++;
        }
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        SLIST_FOREACH(included_svc, &svc->incl_svc, next) {
            if (included_svc->svc.handle < start_handle) {
                continue;
            }
            if (included_svc->svc.handle > end_handle) {
                return db_size;
            }

            db_size++;
        }
#endif
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (chr->chr.val_handle < start_handle) {
                continue;
            }
            if (chr->chr.val_handle > end_handle) {
                return db_size;
            }
            db_size++;

            SLIST_FOREACH(dsc, &chr->dscs, next) {
                if (dsc->dsc.handle < start_handle) {
                    continue;
                }

                if (dsc->dsc.handle > end_handle) {
                    return db_size;
                }
                db_size++;
            }
        }
    }

    return db_size;
}

size_t
ble_gattc_get_db_size_with_type(struct ble_gattc_cache_conn *peer, uint8_t type,
                                uint16_t start_handle, uint16_t end_handle, uint16_t char_handle)
{
    if (peer == NULL || SLIST_EMPTY(&peer->svcs)) {
        return 0;
    }
    struct ble_gattc_cache_conn_svc *svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *included_svc;
#endif
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;
    size_t db_size = 0;
    // Iterate through the services in the cache connection.
    SLIST_FOREACH(svc, &peer->svcs, next) {
        // Skip services that are out of the requested handle range.
        if (svc->svc.end_handle < start_handle || svc->svc.start_handle > end_handle) {
            continue;
        }

        // Handle the different types of GATT database entries.
        switch (type) {
            case BLE_GATT_DB_PRIMARY_SERVICE:
                if (svc->type == BLE_GATT_SVC_TYPE_PRIMARY &&
                    svc->svc.start_handle >= start_handle) {
                    db_size++;
                }
                break;

            case BLE_GATT_DB_SECONDARY_SERVICE:
                if (svc->type == BLE_GATT_SVC_TYPE_SECONDARY &&
                    svc->svc.start_handle >= start_handle) {
                    db_size++;
                }
                break;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
            case BLE_GATT_DB_INCLUDED_SERVICE:
                // Iterate through included service.
                SLIST_FOREACH(included_svc, &svc->incl_svc, next) {
                    if (included_svc->svc.handle >= start_handle && included_svc->svc.handle <= end_handle) {
                          db_size++;
                    }
                }
                break;
#endif
            case BLE_GATT_DB_CHARACTERISTIC:
                // Iterate through characteristics.
                SLIST_FOREACH(chr, &svc->chrs, next) {
                      if (chr->chr.val_handle >= start_handle && chr->chr.val_handle <= end_handle) {
                          db_size++;
                      }
                }
                break;

            case BLE_GATT_DB_DESCRIPTOR:
                // Iterate through characteristics and their descriptors.
                SLIST_FOREACH(chr, &svc->chrs, next) {
                    if (chr->chr.val_handle == char_handle) {
                        SLIST_FOREACH(dsc, &chr->dscs, next) {
                        if (dsc->dsc.handle >= start_handle &&
                            dsc->dsc.handle <= end_handle) {
                                db_size++;
                            }
                        }
                    }
                }
                break;
          }
    }

    return db_size;
}

// fill a element into database
void ble_gattc_fill_gatt_db_el(ble_gattc_db_elem_t *attr,
                               ble_gattc_db_attr_type type,
                               uint16_t handle,
                               uint16_t s_handle,
                               uint16_t e_handle,
                               uint8_t prop,
                               ble_uuid_any_t uuid)
{
        attr->type             = type;
        attr->handle           = handle;
        attr->start_handle     = s_handle;
        attr->end_handle       = e_handle;
        attr->properties       = prop;
        attr->uuid             = uuid;
}

static void
ble_gattc_get_service_with_uuid_locked(uint16_t conn_handle,
                                       ble_uuid_t *svc_uuid,
                                       ble_gattc_db_elem_t **svc_db,
                                       uint16_t *count)
{

    struct ble_gattc_cache_conn *cache_conn;
    struct ble_gattc_cache_conn_svc *svc;

    // Find the connection in the cache
    cache_conn = ble_gattc_cache_conn_find(conn_handle);
    if (cache_conn == NULL || cache_conn->cache_state != CACHE_VERIFIED ||
        SLIST_EMPTY(&cache_conn->svcs)) {
        BLE_HS_LOG(WARN, "%s(), no service.", __func__);
        *count = 0;
        *svc_db = NULL;
        return;
    }

    size_t db_size = 0;
    SLIST_FOREACH(svc, &cache_conn->svcs, next) {
        if (svc_uuid == NULL || ble_uuid_cmp(&svc->svc.uuid.u, svc_uuid) == 0) {
            db_size++;
        }
    }

    if (!db_size) {
        BLE_HS_LOG(DEBUG, "the db size is 0.");
        *count = 0;
        *svc_db = NULL;
        return;
    }

    // Allocate memory for the GATT database
    void *buffer = nimble_platform_mem_malloc(db_size * sizeof(ble_gattc_db_elem_t));
    if (!buffer) {
        BLE_HS_LOG(WARN, "%s(), no resource.", __func__);
        *count = 0;
        *svc_db = NULL;
        return;
    }
    ble_gattc_db_elem_t *curr_db_attr = buffer;
    const size_t capacity = db_size;
    db_size = 0;

    // Iterate through services in the cache
    SLIST_FOREACH(svc, &cache_conn->svcs, next) {
          if (svc_uuid == NULL || ble_uuid_cmp(&svc->svc.uuid.u, svc_uuid) == 0) {
                if (db_size >= capacity) {
                    break;
                }
                ble_gattc_fill_gatt_db_el(curr_db_attr,
                                          svc->type == BLE_GATT_SVC_TYPE_PRIMARY ?  /* attr type */
                                          BLE_GATT_DB_PRIMARY_SERVICE:BLE_GATT_DB_SECONDARY_SERVICE,
                                          0,                                        /* handle   */
                                          svc->svc.start_handle,                    /* s_handle */
                                          svc->svc.end_handle,                      /* e_handle */
                                          0,                                        /* property */
                                          svc->svc.uuid);                           /* uuid     */
                curr_db_attr++;
                db_size++;
            }
    }

    *svc_db = buffer;
    *count = db_size;
}

void
ble_gattc_get_service_with_uuid(uint16_t conn_handle, ble_uuid_t *svc_uuid,
                                ble_gattc_db_elem_t **svc_db, uint16_t *count)
{
    ble_hs_lock_nested();
    ble_gattc_get_service_with_uuid_locked(conn_handle, svc_uuid, svc_db,
                                           count);
    ble_hs_unlock_nested();
}

static void
ble_gattc_get_db_with_operation_locked(uint16_t conn_handle,
                                       ble_gatt_get_db_op_t op,
                                       uint16_t char_handle,
                                       ble_uuid_t *char_uuid,
                                       ble_uuid_t *descr_uuid,
                                       ble_uuid_t *incl_uuid,
                                       uint16_t start_handle,
                                       uint16_t end_handle,
                                       ble_gattc_db_elem_t **char_db,
                                       uint16_t *count)
{

    struct ble_gattc_cache_conn *cache_conn;
    struct ble_gattc_cache_conn_svc *svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *included_svc;
#endif
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;

    // Find the connection in the cache
    cache_conn = ble_gattc_cache_conn_find(conn_handle);
    if (cache_conn == NULL || cache_conn->cache_state != CACHE_VERIFIED ||
        SLIST_EMPTY(&cache_conn->svcs)) {
        BLE_HS_LOG(WARN, "the service cache is empty.");
        *count = 0;
        *char_db = NULL;
        return;
    }
    size_t db_size = ble_gattc_get_db_size_with_handle(cache_conn, start_handle, end_handle);

    if (!db_size) {
        BLE_HS_LOG(DEBUG, "the db size is 0.");
        *count = 0;
        *char_db = NULL;
        return;
    }

    // Allocate memory for the GATT database
    void *buffer = nimble_platform_mem_malloc(db_size * sizeof(ble_gattc_db_elem_t));
    if (!buffer) {
        BLE_HS_LOG(WARN, "%s(), no resource.", __func__);
        *count = 0;
        *char_db = NULL;
        return;
    }
    ble_gattc_db_elem_t *curr_db_attr = buffer;
    const size_t capacity = db_size;
    db_size = 0;

    // Iterate through services in the cache
    SLIST_FOREACH(svc, &cache_conn->svcs, next) {
        if (svc->svc.end_handle < start_handle || svc->svc.start_handle > end_handle) {
            continue;
        }

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        // Check for included services
        if (op == BLE_GATT_OP_GET_INCLUDE_SVC) {
            if (SLIST_EMPTY(&svc->incl_svc)) {
                continue;
            }
            SLIST_FOREACH(included_svc, &svc->incl_svc, next) {
                if (included_svc->svc.handle < start_handle || included_svc->svc.handle > end_handle) {
                      continue;
                }

                if (incl_uuid == NULL || ble_uuid_cmp(&included_svc->svc.uuid.u, incl_uuid) == 0) {
                    if (db_size >= capacity) {
                        break;
                    }
                    ble_gattc_fill_gatt_db_el(curr_db_attr,
                                              BLE_GATT_DB_INCLUDED_SERVICE,    /* attr type*/
                                              included_svc->svc.handle,        /* handle */
                                              included_svc->svc.start_handle,  /* s_handle */
                                              included_svc->svc.end_handle,    /* e_handle */
                                              0,                               /* property */
                                              included_svc->svc.uuid);         /* uuid     */
                    curr_db_attr++;
                    db_size++;
                }
            }
            continue;
        }
#endif
        // Check for characteristics
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (chr->chr.val_handle < start_handle || chr->chr.val_handle > end_handle) {
                continue;
            }
            if ((op == BLE_GATT_OP_GET_ALL_CHAR || op == BLE_GATT_OP_GET_CHAR_BY_UUID) &&
                (char_uuid == NULL || ble_uuid_cmp(&chr->chr.uuid.u, char_uuid) == 0)) {
                    if (db_size >= capacity) {
                        break;
                    }
                    ble_gattc_fill_gatt_db_el(curr_db_attr,
                                              BLE_GATT_DB_CHARACTERISTIC,   /* attr type*/
                                              chr->chr.val_handle,          /* handle   */
                                              0,                            /* s_handle */
                                              0,                            /* e_handle */
                                              chr->chr.properties,          /* property */
                                              chr->chr.uuid);               /* uuid     */
                    curr_db_attr++;
                    db_size++;
                    continue;
            }

            if ((op == BLE_GATT_OP_GET_DESC_BY_HANDLE || op == BLE_GATT_OP_GET_ALL_DESC) &&
                (chr->chr.val_handle != char_handle)) {
                 continue;
            }

            if ((op == BLE_GATT_OP_GET_DESC_BY_UUID && ble_uuid_cmp(&chr->chr.uuid.u, char_uuid) != 0)) {
                continue;
            }

            // Check for descriptors
            if (!SLIST_EMPTY(&chr->dscs)) {
                SLIST_FOREACH(dsc, &chr->dscs, next) {
                    if (dsc->dsc.handle < start_handle || dsc->dsc.handle > end_handle) {
                        continue;
                    }
                    if (((op == BLE_GATT_OP_GET_ALL_DESC || op == BLE_GATT_OP_GET_DESC_BY_UUID) &&
                        (descr_uuid == NULL || ble_uuid_cmp(&dsc->dsc.uuid.u, descr_uuid) == 0)) ||
                        (op == BLE_GATT_OP_GET_DESC_BY_HANDLE && ble_uuid_cmp(&dsc->dsc.uuid.u, descr_uuid) == 0)) {
                            if (db_size >= capacity) {
                                break;
                            }
                            ble_gattc_fill_gatt_db_el(curr_db_attr,
                                                      BLE_GATT_DB_DESCRIPTOR, /* attr type*/
                                                      dsc->dsc.handle,        /* handle   */
                                                      0,                      /* s_handle */
                                                      0,                      /* e_handle */
                                                      0,                      /* property */
                                                      dsc->dsc.uuid);         /* uuid     */
                            curr_db_attr++;
                            db_size++;
                    }
                }
            }

        }
    }

    *char_db = buffer;
    *count = db_size;
    return;
}

void
ble_gattc_get_db_with_operation(uint16_t conn_handle,
                                ble_gatt_get_db_op_t op,
                                uint16_t char_handle,
                                ble_uuid_t *char_uuid,
                                ble_uuid_t *descr_uuid,
                                ble_uuid_t *incl_uuid,
                                uint16_t start_handle, uint16_t end_handle,
                                ble_gattc_db_elem_t **char_db,
                                uint16_t *count)
{
    ble_hs_lock_nested();
    ble_gattc_get_db_with_operation_locked(
        conn_handle, op, char_handle, char_uuid, descr_uuid, incl_uuid,
        start_handle, end_handle, char_db, count);
    ble_hs_unlock_nested();
}

static void
ble_gattc_get_db_size_with_type_handle_locked(
    uint16_t conn_handle, ble_gattc_db_attr_type type, uint16_t start_handle,
    uint16_t end_handle, uint16_t char_handle, uint16_t *count)
{
    struct ble_gattc_cache_conn *cache_conn;

    cache_conn = ble_gattc_cache_conn_find(conn_handle);
    if (cache_conn == NULL) {
        *count = 0;
        return ;
    }
    if (cache_conn->cache_state != CACHE_VERIFIED) {
        *count = 0;
        return;
    }

    *count =  ble_gattc_get_db_size_with_type(cache_conn, type, start_handle, end_handle, char_handle);
}

void
ble_gattc_get_db_size_with_type_handle(uint16_t conn_handle,
                                       ble_gattc_db_attr_type type,
                                       uint16_t start_handle,
                                       uint16_t end_handle,
                                       uint16_t char_handle, uint16_t *count)
{
    ble_hs_lock_nested();
    ble_gattc_get_db_size_with_type_handle_locked(
        conn_handle, type, start_handle, end_handle, char_handle, count);
    ble_hs_unlock_nested();
}

static void
ble_gattc_get_db_size_handle_locked(uint16_t conn_handle,
                                    uint16_t start_handle,
                                    uint16_t end_handle, uint16_t *count)
{
    struct ble_gattc_cache_conn *cache_conn;

    cache_conn = ble_gattc_cache_conn_find(conn_handle);
    if (cache_conn == NULL) {
        *count = 0;
        return;
    }
    if (cache_conn->cache_state != CACHE_VERIFIED) {
        *count = 0;
        return;
    }
    *count = ble_gattc_get_db_size_with_handle(cache_conn, start_handle, end_handle);
}

void
ble_gattc_get_db_size_handle(uint16_t conn_handle, uint16_t start_handle,
                             uint16_t end_handle, uint16_t *count)
{
    ble_hs_lock_nested();
    ble_gattc_get_db_size_handle_locked(conn_handle, start_handle, end_handle,
                                        count);
    ble_hs_unlock_nested();
}

// Copy the server GATT database into db parameter.

static void ble_gattc_get_gatt_db_impl(struct ble_gattc_cache_conn *peer,
                                       uint16_t start_handle,
                                       uint16_t end_handle,
                                       ble_gattc_db_elem_t **db,
                                       uint16_t *count, uint16_t *db_num)
{
    if (!peer || SLIST_EMPTY(&peer->svcs)) {
        *count = 0;
        *db = NULL;
        return;
    }

    size_t db_size = ble_gattc_get_db_size_with_handle(peer, start_handle, end_handle);
    if (!db_size) {
        BLE_HS_LOG(DEBUG, "the db size is 0.");
        *count = 0;
        *db = NULL;
        return;
    }
    db_size = (*db_num > db_size) ? db_size : (*db_num);
    // Allocate memory for the GATT database
    void *buffer = nimble_platform_mem_malloc(db_size * sizeof(ble_gattc_db_elem_t));
    if (!buffer) {
        BLE_HS_LOG(WARN, "%s(), no resource.", __func__);
        *count = 0;
        *db = NULL;
        return;
    }

    ble_gattc_db_elem_t *curr_db_attr = buffer;
    size_t written = 0;
    struct ble_gattc_cache_conn_svc *svc;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *included_svc;
#endif
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;


    SLIST_FOREACH(svc, &peer->svcs, next) {
        if (svc->svc.end_handle < start_handle) {
            continue;
        }

        if (svc->svc.start_handle > end_handle) {
            break;
        }
        if (written >= db_size) {
            break;
        }
        if (svc->svc.start_handle >= start_handle) {
            ble_gattc_fill_gatt_db_el(curr_db_attr,
                                      svc->type == BLE_GATT_SVC_TYPE_PRIMARY ? /* attr type */
                                      BLE_GATT_DB_PRIMARY_SERVICE:
                                      BLE_GATT_DB_SECONDARY_SERVICE,
                                      0,                                      /* attr handle */
                                      svc->svc.start_handle,                  /* start handle*/
                                      svc->svc.end_handle,                    /* end handle  */
                                      0,                                      /* property    */
                                      svc->svc.uuid);                         /* uuid        */
            curr_db_attr++;
            written++;
        }
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        // Iterate over included services
        SLIST_FOREACH(included_svc, &svc->incl_svc, next) {
            if (included_svc->svc.handle < start_handle) {
                continue;
            }

            if (included_svc->svc.handle > end_handle) {
                *db = buffer;
                *count = (uint16_t)written;
                return;
            }

            if (written >= db_size) {
                break;
            }
            ble_gattc_fill_gatt_db_el(curr_db_attr,
                                      BLE_GATT_DB_INCLUDED_SERVICE,    /* attr type   */
                                      included_svc->svc.handle,        /* attr handle */
                                      included_svc->svc.start_handle,  /* s_handle    */
                                      included_svc->svc.end_handle,    /* e_handle    */
                                      0,                               /* property    */
                                      included_svc->svc.uuid);         /* uuid        */
            curr_db_attr++;
            written++;
        }
#endif
        // Iterate over characterstic
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (chr->chr.val_handle < start_handle) {
                 continue;
            }

            if (chr->chr.val_handle > end_handle) {
                *db = buffer;
                *count = (uint16_t)written;
                return;
            }
            if (written >= db_size) {
                break;
            }
            ble_gattc_fill_gatt_db_el(curr_db_attr,
                                      BLE_GATT_DB_CHARACTERISTIC,     /* attr type   */
                                      chr->chr.val_handle,            /* attr handle */
                                      0,                              /* s_handle    */
                                      0,                              /* e_handle    */
                                      chr->chr.properties,            /* property    */
                                      chr->chr.uuid);                 /* uuid        */
              curr_db_attr++;
              written++;
               // Iterate over descriptors
               SLIST_FOREACH(dsc, &chr->dscs, next) {
                    if (dsc->dsc.handle < start_handle) {
                        continue;
                    }

                    if (dsc->dsc.handle > end_handle) {
                        *db = buffer;
                        *count = (uint16_t)written;
                        return;
                    }
                    if (written >= db_size) {
                        break;
                    }
                    ble_gattc_fill_gatt_db_el(curr_db_attr,
                                              BLE_GATT_DB_DESCRIPTOR,   /* attr type   */
                                              dsc->dsc.handle,          /* attr handle */
                                              0,                        /* s_handle    */
                                              0,                        /* e_handle    */
                                              0,                        /* property    */
                                              dsc->dsc.uuid);           /* uuid        */
                    curr_db_attr++;
                    written++;
              }
        }
    }

    *db = buffer;
    *count = (uint16_t)written;

    return;
}

// Copy the server GATT database into db parameter
static void
ble_gattc_get_gatt_db_locked(uint16_t conn_handle, uint16_t start_handle,
                             uint16_t end_handle, ble_gattc_db_elem_t **db,
                             uint16_t *count, uint16_t *db_num)
{
    struct ble_gattc_cache_conn *cache_conn;

    if (db != NULL) {
        *db = NULL;
    }
    if (count != NULL) {
        *count = 0;
    }

    cache_conn = ble_gattc_cache_conn_find(conn_handle);

    if (cache_conn == NULL) {
          BLE_HS_LOG(ERROR, "Unknown conn ID: %d", conn_handle);
          return;
    }

    if (cache_conn->cache_state != CACHE_VERIFIED){
        BLE_HS_LOG(ERROR, "server cache not available, server state = %d",cache_conn->cache_state);
        return;
    }

    if (SLIST_EMPTY(&cache_conn->svcs)) {
          BLE_HS_LOG(ERROR, "the service cache is empty.");
          return;
    }
    ble_gattc_get_gatt_db_impl(cache_conn, start_handle, end_handle, db, count, db_num);

}

void
ble_gattc_get_gatt_db(uint16_t conn_handle, uint16_t start_handle,
                      uint16_t end_handle, ble_gattc_db_elem_t **db,
                      uint16_t *count, uint16_t *db_num)
{
    ble_hs_lock_nested();
    ble_gattc_get_gatt_db_locked(conn_handle, start_handle, end_handle, db,
                                 count, db_num);
    ble_hs_unlock_nested();
}

#if MYNEWT_VAL(BLE_GATTC)
static void
ble_gattc_cache_conn_cache_peer(struct ble_gattc_cache_conn *peer)
{
    /* Cache the discovered peer */
    size_t db_size = ble_gattc_cache_conn_get_db_size(peer);
    ble_gattc_cache_save(peer, db_size);
}
#endif

static void
ble_gattc_cache_conn_disc_ev_deinit(struct ble_gattc_cache_conn *conn)
{
    if (!conn->disc_ev_initialized) {
        return;
    }

    if (ble_npl_event_is_queued(&conn->disc_ev)) {
        ble_npl_eventq_remove((struct ble_npl_eventq *)ble_hs_evq_get(),
                              &conn->disc_ev);
    }
    ble_npl_event_deinit(&conn->disc_ev);
    conn->disc_ev_initialized = 0;
}

#if MYNEWT_VAL(BLE_GATTC)
static void
ble_gattc_cache_conn_disc_ev_init(struct ble_gattc_cache_conn *conn,
                                  ble_npl_event_fn *fn)
{
    ble_gattc_cache_conn_disc_ev_deinit(conn);
    ble_npl_event_init(&conn->disc_ev, fn, &conn->conn_handle);
    conn->disc_ev_initialized = 1;
}
#endif

void
ble_gattc_cache_conn_broken(uint16_t conn_handle)
{
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn *conn;
#if MYNEWT_VAL(BLE_GATTC)
    struct ble_gattc_cache_conn_op op;
    bool has_pending_op;
#endif

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }
    BLE_HS_DBG_ASSERT(conn != NULL);

    /* clean the cache_conn */
    SLIST_REMOVE(&ble_gattc_cache_conns, conn, ble_gattc_cache_conn, next);

    /* Remove any pending discovery event to prevent UAF after conn is freed. */
    if (conn->disc_ev_initialized) {
        if (ble_npl_event_is_queued(&conn->disc_ev)) {
            ble_npl_eventq_remove((struct ble_npl_eventq *)ble_hs_evq_get(),
                                  &conn->disc_ev);
        }
    }
#if MYNEWT_VAL(BLE_GATTC)
    has_pending_op = ble_gattc_cache_conn_take_op(conn, &op);
#endif
    ble_gattc_cache_conn_disc_ev_deinit(conn);

    while ((svc = SLIST_FIRST(&conn->svcs)) != NULL) {
        SLIST_REMOVE_HEAD(&conn->svcs, next);
        ble_gattc_cache_conn_svc_delete(svc);

    }
    os_memblock_put(&ble_gattc_cache_conn_pool, conn);
    ble_hs_unlock_nested();

#if MYNEWT_VAL(BLE_GATTC)
    if (has_pending_op) {
        ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op,
                                                 BLE_HS_ENOTCONN);
    }
#endif
}

void
ble_gattc_cache_conn_bonding_established(uint16_t conn_handle)
{
    /* update the address of the peer */
    struct ble_hs_conn *conn;
    struct ble_hs_conn_addrs addrs;
    struct ble_gattc_cache_conn *peer;

    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        return;
    }

    ble_hs_lock();

    conn = ble_hs_conn_find(conn_handle);
    BLE_HS_DBG_ASSERT(conn != NULL);
    ble_hs_conn_addrs(conn, &addrs);
    peer->ble_gattc_cache_conn_addr = conn->bhc_peer_addr;

    peer->ble_gattc_cache_conn_addr.type =
        ble_hs_misc_peer_addr_type_to_id(conn->bhc_peer_addr.type);

    ble_hs_unlock();
}

void
ble_gattc_cache_conn_bonding_restored(uint16_t conn_handle)
{
    struct ble_hs_conn *conn;
    struct ble_hs_conn_addrs addrs;
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        return;
    }

    ble_hs_lock();

    conn = ble_hs_conn_find(conn_handle);
    BLE_HS_DBG_ASSERT(conn != NULL);
    ble_hs_conn_addrs(conn, &addrs);
    peer->ble_gattc_cache_conn_addr = conn->bhc_peer_addr;
    peer->ble_gattc_cache_conn_addr.type =
        ble_hs_misc_peer_addr_type_to_id(conn->bhc_peer_addr.type);

    ble_hs_unlock();
    /* try to load if not loaded */
    if (peer->cache_state == CACHE_INVALID) {
        rc = ble_gattc_cache_load(peer->ble_gattc_cache_conn_addr);
        if (rc == 0) {
            peer->cache_state = CACHE_LOADED;
        }
    }

    /* Loaded bond cache is valid until Service Changed. */
    if (peer->cache_state == CACHE_LOADED) {
        peer->cache_state = CACHE_VERIFIED;
    }
}

#if MYNEWT_VAL(BLE_GATTC)
static void service_sanity_check(struct ble_gattc_cache_conn_svc_list *svcs)
{
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_chr *chr, *prev = NULL;
    struct ble_gattc_cache_conn_dsc *dsc;
    uint16_t end_handle = 0;

    SLIST_FOREACH(svc, svcs, next) {
        if (svc->svc.end_handle == 65535) {
            end_handle = svc->svc.start_handle;
            prev = NULL;
            SLIST_FOREACH(chr, &svc->chrs, next) {
                end_handle = chr->chr.val_handle;
                prev = chr;
            }
            if (prev != NULL) {
                SLIST_FOREACH(dsc, &prev->dscs, next) {
                    end_handle = dsc->dsc.handle;
                }
            }
            svc->svc.end_handle = end_handle;
        }
    }
}

static void
ble_gattc_cache_conn_pending_op_dispatch(
    uint16_t conn_handle, const struct ble_gattc_cache_conn_op *op, int status)
{
    ble_gatt_disc_svc_fn *disc_svc_cb;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    ble_gatt_disc_incl_svc_fn *disc_incl_svc_cb;
#endif
    ble_gatt_chr_fn *chr_cb;
    ble_gatt_dsc_fn *dsc_cb;
    void *cb_arg;
    uint8_t cb_type;

    if (!op->active || op->cb == NULL) {
        return;
    }

    cb_type = op->cb_type;
    cb_arg = op->cb_arg;
    disc_svc_cb = (ble_gatt_disc_svc_fn *)op->cb;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    disc_incl_svc_cb = (ble_gatt_disc_incl_svc_fn *)op->cb;
#endif
    chr_cb = (ble_gatt_chr_fn *)op->cb;
    dsc_cb = (ble_gatt_dsc_fn *)op->cb;

    switch (cb_type) {
    case BLE_GATT_OP_DISC_ALL_SVCS:
        disc_svc_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
        break;
    case BLE_GATT_OP_DISC_SVC_UUID:
        disc_svc_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
        break;
    case BLE_GATT_OP_FIND_INC_SVCS:
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
        disc_incl_svc_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
#else
        disc_svc_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
#endif
        break;
    case BLE_GATT_OP_DISC_ALL_CHRS:
        chr_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
        break;
    case BLE_GATT_OP_DISC_CHR_UUID:
        chr_cb(conn_handle,
            ble_gattc_cache_error(status, 0), NULL, cb_arg);
        break;
    case BLE_GATT_OP_DISC_ALL_DSCS:
        dsc_cb(conn_handle,
            ble_gattc_cache_error(status, 0), 0, NULL, cb_arg);
        break;
    default:
        break;
    }
}

static void
ble_gattc_cache_conn_pending_op_fail(struct ble_gattc_cache_conn *peer,
                                     int status)
{
    struct ble_gattc_cache_conn_op op;
    uint16_t conn_handle;
    bool has_pending_op;

    ble_hs_lock_nested();
    conn_handle = peer->conn_handle;
    has_pending_op = ble_gattc_cache_conn_take_op(peer, &op);
    ble_hs_unlock_nested();

    if (has_pending_op) {
        ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op, status);
    }
}

static void
ble_gattc_cache_conn_disc_complete(struct ble_gattc_cache_conn *peer, int rc,
                                   bool cache_unchanged)
{
    struct ble_gattc_cache_conn_op op;
    struct ble_hs_conn *hs_conn;
    const struct ble_gattc_cache_conn_chr *chr;
    uint16_t conn_handle;
    bool has_pending_op;
    bool bonded;

    int rediscover;

    peer->disc_prev_chr_val = 0;
    rediscover = peer->needs_rediscovery;
    peer->needs_rediscovery = 0;
    if (rc == 0) {
        if (rediscover) {
            peer->cache_state = CACHE_INVALID;
            if (!MYNEWT_VAL(BLE_GATT_CACHING_DISABLE_AUTO)) {
                rc = ble_gattc_cache_conn_disc(peer);
                if (rc == 0) {
                    return;
                }
                peer->cache_state = CACHE_INVALID;
            } else {
                rc = BLE_HS_EAGAIN;
            }
            ble_gattc_cache_conn_pending_op_fail(peer, rc);
            return;
        }
        /* Promote cache to verified. */
        ble_hs_lock_nested();
        service_sanity_check(&peer->svcs);
        peer->cache_state = CACHE_VERIFIED;
        ble_hs_unlock_nested();

        if (!cache_unchanged) {
            /* Persist cache when bonded and hash is available. */
            ble_addr_t peer_addr;
            ble_hs_lock();
            hs_conn = ble_hs_conn_find(peer->conn_handle);
            if (hs_conn != NULL) {
                bonded = hs_conn->bhc_sec_state.bonded;
                peer_addr = hs_conn->bhc_peer_addr; /* Copy address while holding lock */
                ble_hs_unlock();

                chr = ble_gattc_cache_conn_chr_find_uuid(peer,
                                                         BLE_UUID16_DECLARE(BLE_GATT_SVC_UUID16),
                                                         BLE_UUID16_DECLARE(BLE_SVC_GATT_CHR_DATABASE_HASH_UUID16));
                if (bonded || chr != NULL) {
                    /* persist the cache */
                    ble_gattc_cacheReset(&peer_addr);
                    ble_gattc_cache_conn_cache_peer(peer); /* TODO */
                }
            } else {
                ble_hs_unlock();
            }
        }
    } else {
        peer->cache_state = CACHE_INVALID;
    }
    /* respond to the pending gatt op */
    ble_hs_lock_nested();
    conn_handle = peer->conn_handle;
    has_pending_op = ble_gattc_cache_conn_take_op(peer, &op);
    ble_hs_unlock_nested();
    if (!has_pending_op) {
        return;
    }
    if (rc != 0) {
        ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op, rc);
        return;
    }

    switch (op.cb_type) {
    case BLE_GATT_OP_DISC_ALL_SVCS :
        rc = ble_gattc_cache_conn_search_all_svcs(conn_handle, op.cb,
                                                   op.cb_arg);
        break;
    case BLE_GATT_OP_DISC_SVC_UUID :
        rc = ble_gattc_cache_conn_search_svc_by_uuid(conn_handle, &op.uuid.u,
                                                      op.cb, op.cb_arg);
        break;
    case BLE_GATT_OP_FIND_INC_SVCS :
        rc = ble_gattc_cache_conn_search_inc_svcs(conn_handle, op.start_handle,
                                                   op.end_handle, op.cb,
                                                   op.cb_arg);
        break;
    case BLE_GATT_OP_DISC_ALL_CHRS :
        rc = ble_gattc_cache_conn_search_all_chrs(conn_handle, op.start_handle,
                                                   op.end_handle, op.cb,
                                                   op.cb_arg);
        break;
    case BLE_GATT_OP_DISC_CHR_UUID :
        rc = ble_gattc_cache_conn_search_chrs_by_uuid(
            conn_handle, op.start_handle, op.end_handle, &op.uuid.u, op.cb,
            op.cb_arg);
        break;
    case BLE_GATT_OP_DISC_ALL_DSCS :
        rc = ble_gattc_cache_conn_search_all_dscs(conn_handle, op.start_handle,
                                                   op.end_handle, op.cb,
                                                   op.cb_arg);
        break;
    default:
        rc = BLE_HS_EINVAL;
        break;
    }

    if (rc != 0) {
        BLE_HS_LOG(ERROR, "cached discovery replay failed; rc=%d", rc);
        ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op, rc);
    }
}
#endif

static void
ble_gattc_cache_conn_clear_svcs_locked(struct ble_gattc_cache_conn *peer)
{
    struct ble_gattc_cache_conn_svc *svc;

    while ((svc = SLIST_FIRST(&peer->svcs)) != NULL) {
        SLIST_REMOVE_HEAD(&peer->svcs, next);
        ble_gattc_cache_conn_svc_delete(svc);
    }
    peer->cur_svc = NULL;
}

#if MYNEWT_VAL(BLE_GATT_CACHING_ASSOC_ENABLE)
void
ble_gattc_cache_conn_clear_svcs(ble_addr_t peer_addr)
{
    struct ble_gattc_cache_conn *peer;

    ble_hs_lock_nested();
    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer != NULL) {
        ble_gattc_cache_conn_clear_svcs_locked(peer);
    }
    ble_hs_unlock_nested();
}
#endif

static void
ble_gattc_cache_conn_undisc_all_locked(ble_addr_t peer_addr)
{
    struct ble_gattc_cache_conn *peer;

    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (peer == NULL) {
        return;
    }

    ble_gattc_cacheReset(&peer->ble_gattc_cache_conn_addr);
    ble_gattc_cache_conn_clear_svcs_locked(peer);
}

void
ble_gattc_cache_conn_undisc_all(ble_addr_t peer_addr)
{
    ble_hs_lock_nested();
    ble_gattc_cache_conn_undisc_all_locked(peer_addr);
    ble_hs_unlock_nested();
}

#if MYNEWT_VAL(BLE_GATTC)

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
static int
ble_gattc_cache_conn_inc_disced(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_incl_svc *service, void *arg)
#else
static int
ble_gattc_cache_conn_inc_disced(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg)
#endif
{
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = arg;
    assert(peer->conn_handle == conn_handle);

    switch (error->status) {
    case 0:
        rc = ble_gattc_cache_conn_inc_add(peer->ble_gattc_cache_conn_addr, service);
        break;

    case BLE_HS_EDONE:
        /* All services discovered; start discovering incs. */
        ble_gattc_cache_conn_disc_incs(peer);
        rc = 0;
        break;

    default:
        rc = error->status;
        break;
    }

    if (rc != 0) {
        /* Error; abort discovery. */
        ble_gattc_cache_conn_disc_complete(peer, rc, false);
    }

    return rc;
}



static int
ble_gattc_cache_conn_svc_disced(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg)
{
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = arg;
    assert(peer->conn_handle == conn_handle);

    switch (error->status) {
    case 0:
        rc = ble_gattc_cache_conn_svc_add(peer->ble_gattc_cache_conn_addr, service, true);
        break;

    case BLE_HS_EDONE:
        /* All services discovered; start discovering incs. */
        peer->cur_svc = NULL;
        ble_gattc_cache_conn_disc_incs(peer);
        rc = 0;
        break;

    default:
        rc = error->status;
        break;
    }

    if (rc != 0) {
        /* Error; abort discovery. */
        ble_gattc_cache_conn_disc_complete(peer, rc, false);
    }

    return rc;
}

static int
ble_gattc_cache_conn_disc(struct ble_gattc_cache_conn *peer)
{
    int rc;

    ble_gattc_cache_conn_undisc_all(peer->ble_gattc_cache_conn_addr);

    peer->disc_prev_chr_val = 1;

    BLE_HS_LOG(INFO, "Initiating Remote Service Discovery");
    peer->cache_state = SVC_DISC_IN_PROGRESS;
    rc = ble_gattc_disc_all_svcs(peer->conn_handle, ble_gattc_cache_conn_svc_disced, peer);
    if (rc != 0) {
        peer->cache_state = CACHE_INVALID;
        peer->disc_prev_chr_val = 0;
    }
    return rc;
}

static int
ble_gattc_cache_conn_on_read(uint16_t conn_handle,
                             const struct ble_gatt_error *error,
                             struct ble_gatt_attr *attr,
                             void *arg)
{
    struct ble_gattc_cache_conn *peer;
    int res;

    if ((uint16_t)(uintptr_t)arg != conn_handle) {
        return 0;
    }
    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (peer->cache_state != VERIFY_IN_PROGRESS) {
            /* A value or error callback already handled verification. */
            return 0;
        }
        BLE_HS_LOG(WARN, "Database Hash not found; rediscovering");
    } else if (error->status != 0) {
        if (error->status !=
                BLE_HS_ATT_ERR(BLE_ATT_ERR_ATTR_NOT_FOUND) &&
            error->status !=
                BLE_HS_ATT_ERR(BLE_ATT_ERR_DB_OUT_OF_SYNC)) {
            /* Link/local errors do not invalidate a loaded cache. */
            ble_gattc_cache_conn_disc_complete(peer, error->status, false);
            return error->status;
        }
        BLE_HS_LOG(WARN, "Database Hash unavailable; rediscovering");
    } else {
        res = ble_gattc_cache_check_hash(peer, attr == NULL ? NULL : attr->om);
        if (res == 0) {
            BLE_HS_LOG(INFO, "Hash value up to date, skipping Discovery");
            ble_gattc_cache_conn_disc_complete(peer, 0, true);
            return 0;
        }
    }

    peer->needs_rediscovery = 0;
    res = ble_gattc_cache_conn_disc(peer);
    if (res != 0) {
        ble_gattc_cache_conn_disc_complete(peer, res, false);
    }
    return res;
}
#endif

static int
ble_gattc_cache_conn_create_locked(uint16_t conn_handle,
                                   ble_addr_t ble_gattc_cache_conn_addr)
{
    struct ble_gattc_cache_conn *cache_conn;
    int rc;

    /* Make sure the connection handle is unique. */
    cache_conn = ble_gattc_cache_conn_find(conn_handle);
    if (cache_conn != NULL) {
        /* peer is present already */
        /* TODO : validate cache somehow */
        return 0;
    }

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars == NULL) {
        return BLE_HS_ENOMEM;
    }
#endif
    cache_conn = os_memblock_get(&ble_gattc_cache_conn_pool);
    if (cache_conn == NULL) {
        /* Out of memory. */
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOMEM);
        return BLE_HS_ENOMEM;
    }

    memset(cache_conn, 0, sizeof(struct ble_gattc_cache_conn));

    /* set the conn as dirty initially as the cache is not built */
    cache_conn->cache_state = CACHE_INVALID;
    cache_conn->conn_handle = conn_handle;
#if MYNEWT_VAL(BLE_GATT_CACHING_ASSOC_ENABLE)
    cache_conn->assoc_success = 0;
#endif
    memcpy(&cache_conn->ble_gattc_cache_conn_addr, &ble_gattc_cache_conn_addr, sizeof(ble_addr_t));
    SLIST_INSERT_HEAD(&ble_gattc_cache_conns, cache_conn, next);

    /* Load cache */
    rc = ble_gattc_cache_load(ble_gattc_cache_conn_addr);
    if (rc == 0) {
        cache_conn->cache_state = CACHE_LOADED;
    }

    return 0;
}

int
ble_gattc_cache_conn_create(uint16_t conn_handle,
                            ble_addr_t ble_gattc_cache_conn_addr)
{
    int rc;

    ble_hs_lock_nested();
    rc = ble_gattc_cache_conn_create_locked(conn_handle,
                                             ble_gattc_cache_conn_addr);
    ble_hs_unlock_nested();
    return rc;
}

void
ble_gattc_cache_conn_load_hash(ble_addr_t peer_addr, uint8_t *hash_key)
{
    struct ble_gattc_cache_conn *peer;
    peer = ble_gattc_cache_conn_find_by_addr(peer_addr);

    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "%s peer NULL", __func__);
    } else {
        BLE_HS_LOG(DEBUG, "Saved hash for peer");
        memcpy(&peer->database_hash, hash_key, sizeof(uint8_t) * 16);
    }
}

#if MYNEWT_VAL(BLE_GATTC)
static int
ble_gattc_cache_conn_dsc_disced(uint16_t conn_handle, const struct ble_gatt_error *error,
                                uint16_t chr_val_handle, const struct ble_gatt_dsc *dsc,
                                void *arg)
{
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = arg;
    assert(peer->conn_handle == conn_handle);

    switch (error->status) {
    case 0:
        rc = ble_gattc_cache_conn_dsc_add(peer->ble_gattc_cache_conn_addr, chr_val_handle, dsc);
        break;

    case BLE_HS_EDONE:
        /* All descriptors in this characteristic discovered; start discovering
         * descriptors in the next characteristic.
         */
        if (peer->disc_prev_chr_val > 0) {
            ble_gattc_cache_conn_disc_dscs(peer);
        }
        rc = 0;
        break;

    default:
        /* Error; abort discovery. */
        rc = error->status;
        break;
    }

    if (rc != 0) {
        /* Error; abort discovery. */
        ble_gattc_cache_conn_disc_complete(peer, rc, false);
    }

    return rc;
}

static void
ble_gattc_cache_conn_disc_dscs(struct ble_gattc_cache_conn *peer)
{
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_svc *svc;
    int rc;

    /* Search through the list of discovered characteristics for the first
     * characteristic that contains undiscovered descriptors.  Then, discover
     * all descriptors belonging to that characteristic.
     */
    SLIST_FOREACH(svc, &peer->svcs, next) {
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (!ble_gattc_cache_conn_chr_is_empty(svc, chr) &&
                    SLIST_EMPTY(&chr->dscs) &&
                    (peer->disc_prev_chr_val <= chr->chr.def_handle)) {

                peer->cache_state = DSC_DISC_IN_PROGRESS;
                rc = ble_gattc_disc_all_dscs(peer->conn_handle,
                                             chr->chr.val_handle,
                                             ble_gattc_cache_conn_chr_end_handle(svc, chr),
                                             ble_gattc_cache_conn_dsc_disced, peer);
                if (rc != 0) {
                    ble_gattc_cache_conn_disc_complete(peer, rc, false);
                    return;
                }

                peer->disc_prev_chr_val = chr->chr.val_handle;
                return;
            }
        }
    }

    /* All descriptors discovered. */
    ble_gattc_cache_conn_disc_complete(peer, 0, false);
}

static int
ble_gattc_cache_conn_chr_disced(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_chr *chr, void *arg)
{
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = arg;
    assert(peer->conn_handle == conn_handle);

    switch (error->status) {
    case 0:
        rc = ble_gattc_cache_conn_chr_add(peer->ble_gattc_cache_conn_addr, peer->cur_svc->svc.start_handle, chr);

        if (rc == 0 && chr->uuid.u.type == BLE_UUID_TYPE_16 && chr->uuid.u16.value == BLE_GATTC_DATABASE_HASH_UUID128) {
            int read_rc = ble_gattc_read(peer->conn_handle, chr->val_handle,
                                         ble_gattc_cache_conn_db_hash_read,
                                         peer);
            if (read_rc != 0) {
                BLE_HS_LOG(ERROR, "Failed to read Database Hash %d", read_rc);
            }
        }
        break;

    case BLE_HS_EDONE:
        /* All characteristics in this service discovered; start discovering
         * characteristics in the next service.
         */
        if (peer->disc_prev_chr_val > 0) {
            ble_gattc_cache_conn_disc_chrs(peer);
        }
        rc = 0;
        break;

    default:
        rc = error->status;
        break;
    }

    if (rc != 0) {
        /* Error; abort discovery. */
        ble_gattc_cache_conn_disc_complete(peer, rc, false);
    }

    return rc;
}

static void
ble_gattc_cache_conn_disc_chrs(struct ble_gattc_cache_conn *peer)
{
    struct ble_gattc_cache_conn_svc *svc;
    int rc;
    /* Search through the list of discovered service for the first service that
     * contains undiscovered characteristics.  Then, discover all
     * characteristics belonging to that service.
     */
    SLIST_FOREACH(svc, &peer->svcs, next) {
        if (!ble_gattc_cache_conn_svc_is_empty(svc) &&
            !svc->chrs_discovery_attempted) {
            svc->chrs_discovery_attempted = 1;
            peer->cur_svc = svc;
            peer->cache_state = CHR_DISC_IN_PROGRESS;
            rc = ble_gattc_disc_all_chrs(peer->conn_handle,
                                         svc->svc.start_handle,
                                         svc->svc.end_handle,
                                         ble_gattc_cache_conn_chr_disced, peer);
            if (rc != 0) {
                ble_gattc_cache_conn_disc_complete(peer, rc, false);
            }
            return;
        }
    }

    /* All characteristics discovered. */
    ble_gattc_cache_conn_disc_dscs(peer);
}

/* Note : confirm peer->cur_svc is set correctly before calling */
static void
ble_gattc_cache_conn_disc_incs(struct ble_gattc_cache_conn *peer)
{
    struct ble_gattc_cache_conn_svc *svc;
    int rc;

    if (peer->cur_svc == NULL) {
        peer->cur_svc = SLIST_FIRST(&peer->svcs);
    } else {
        peer->cur_svc = SLIST_NEXT(peer->cur_svc, next);
        if (peer->cur_svc == NULL) {
            if (peer->disc_prev_chr_val > 0) {
                ble_gattc_cache_conn_disc_chrs(peer);
            }
            return;
        }
    }
    svc = peer->cur_svc;
    if (svc !=NULL && !ble_gattc_cache_conn_svc_is_empty(svc)) {
        peer->cache_state = INC_DISC_IN_PROGRESS;
        rc = ble_gattc_find_inc_svcs(peer->conn_handle,
                                     svc->svc.start_handle,
                                     svc->svc.end_handle,
                                     ble_gattc_cache_conn_inc_disced, peer);
        if (rc != 0) {
            ble_gattc_cache_conn_disc_chrs(peer);
        }
    } else {
        ble_gattc_cache_conn_disc_chrs(peer);
    }
    return;
}

/* As esp_nimble only supports adding/deleting whole services
 * It is safe to assume that the start_handle and end_handle
 * spans 1 or more services
 */
void
ble_gattc_cache_conn_update(uint16_t conn_handle, uint16_t start_handle, uint16_t end_handle)
{
    /* All attributes are being rediscovered
       TODO : rediscover only the start_handle to end_handle */
    struct ble_gattc_cache_conn *peer;
    int rc;

    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Cannot find connection with conn_handle %d", conn_handle);
        return; //Update
    }

    if (peer->cache_state == SVC_DISC_IN_PROGRESS ||
        peer->cache_state == CHR_DISC_IN_PROGRESS ||
        peer->cache_state == INC_DISC_IN_PROGRESS ||
        peer->cache_state == DSC_DISC_IN_PROGRESS ||
        peer->cache_state == VERIFY_IN_PROGRESS) {
        peer->needs_rediscovery = 1;
        return;
    }
    peer->cache_state = CACHE_INVALID;
    if (MYNEWT_VAL(BLE_GATT_CACHING_DISABLE_AUTO)) {
	    /* Do not automatically re-discover and correct cache */
        return;
    }
    rc = ble_gattc_cache_conn_disc(peer);
    if (rc != 0) {
        peer->cache_state = CACHE_INVALID;
    }
}

int ble_gattc_cache_refresh(ble_addr_t peer_addr)
{
#if MYNEWT_VAL(BLE_GATTC)
    struct ble_hs_conn *hs_conn;
    struct ble_gattc_cache_conn *conn;
    int rc;

    ble_hs_lock();
    hs_conn = ble_hs_conn_find_by_addr(&peer_addr);

    if (hs_conn == NULL) {
        ble_hs_unlock();
        BLE_HS_LOG(ERROR, "GATT cache refresh: connection not found for peer: %02x:%02x:%02x:%02x:%02x:%02x\n",
                   peer_addr.val[0], peer_addr.val[1], peer_addr.val[2],
                   peer_addr.val[3], peer_addr.val[4], peer_addr.val[5]);

        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        return BLE_HS_ENOTCONN;
    }

    ble_hs_unlock();


    /* Lookup cache connection entry */
    conn = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (conn == NULL) {
        BLE_HS_LOG(WARN, "GATT cache refresh: no cache entry found for peer.");
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    ble_gattc_cacheReset(&peer_addr);
    /* Invalidate and restart discovery*/
    rc = ble_gattc_cache_conn_disc(conn);

    return rc;
#else
    /* Refreshing a peer's GATT cache requires the GATT client. On a
     * server-only build (BLE_GATT_CACHING enabled without BLE_GATTC) there is
     * nothing to refresh, so report the operation as unsupported instead of
     * referencing client-only helpers that are compiled out. */
    (void)peer_addr;
    return BLE_HS_ENOTSUP;
#endif
}

#if MYNEWT_VAL(BLE_GATT_CACHING_ASSOC_ENABLE)
static int
ble_gattc_cache_conn_assoc_on_read(uint16_t conn_handle,
                                   const struct ble_gatt_error *error,
                                   struct ble_gatt_attr *attr,
                                   void *arg)
{
    uint16_t res;
    uint8_t database_hash[16];
    int rc;

    if (error->status == BLE_HS_EDONE) {
        /* Ignore Read by UUID follow-up callback */
        return 0;
    }
    if (error->status != 0) {
        res = error->status;
        return res;
    }
    rc = os_mbuf_copydata(attr->om, 0, sizeof(database_hash), database_hash);
    if (rc != 0) {
        BLE_HS_LOG(WARN, "Failed to copy database hash from attr->om (rc=%d)", rc);
        return rc;
    }
    rc = ble_gattc_cache_find_source((struct ble_gattc_cache_conn *)arg, database_hash);
    if (rc == 0) {
        return BLE_HS_EDONE;
    }
    return rc;
}

int ble_gattc_cache_assoc(ble_addr_t peer_addr)
{
    int rc;
    struct ble_gattc_cache_conn *cache_conn;

    cache_conn = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (cache_conn == NULL) {
        BLE_HS_LOG(WARN, "No cache entry found for peer.");
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    if (cache_conn->cache_state == CACHE_LOADED ||
        cache_conn->cache_state == CACHE_VERIFIED) {

        BLE_HS_LOG(INFO, "Cache already loaded for conn_handle=%d; "
                         "cache state=%d. Skipping association.",
                          cache_conn->conn_handle, cache_conn->cache_state);
        ble_gap_assoc_event(cache_conn->conn_handle, 0, cache_conn->cache_state);
        return 0;
    }

    if (cache_conn->cache_state == CACHE_INVALID) {
        rc = ble_gattc_read_by_uuid(cache_conn->conn_handle, 0x0001, 0xFFFF,
                                    BLE_UUID16_DECLARE(BLE_SVC_GATT_CHR_DATABASE_HASH_UUID16),
                                    ble_gattc_cache_conn_assoc_on_read, cache_conn);

        if (rc != 0) {
            cache_conn->cache_state = CACHE_INVALID;
            return rc;
        }
    }
    return 0;

}
#endif

int ble_gattc_cache_clean(ble_addr_t peer_addr)
{
    struct ble_hs_conn *hs_conn;
    struct ble_gattc_cache_conn *conn;

    ble_hs_lock();

    // Check if the device is connected
    hs_conn = ble_hs_conn_find_by_addr(&peer_addr);

    if (hs_conn == NULL) {
        BLE_HS_LOG(WARN, "GATT cache clean: No active connection found for peer:"
                  " %02x:%02x:%02x:%02x:%02x:%02x, Attempting cache clean anyway.",
                   peer_addr.val[0], peer_addr.val[1], peer_addr.val[2],
                   peer_addr.val[3], peer_addr.val[4], peer_addr.val[5]);

        ble_gattc_cacheReset(&peer_addr);
        ble_hs_unlock();
        return 0;
    }

    // Find cached GATT services for this peer
    conn = ble_gattc_cache_conn_find_by_addr(peer_addr);
    if (conn == NULL) {
        ble_hs_unlock();
        BLE_HS_LOG(WARN, "GATT cache clean: no cache entry found for peer.");
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_EUNKNOWN);
        return BLE_HS_EUNKNOWN;
    }

    // Reset any existing discovery flags/cache markers
    ble_gattc_cacheReset(&peer_addr);

    conn->cache_state = CACHE_INVALID;
    ble_hs_unlock();

    BLE_HS_LOG(INFO, "GATT cache cleaned for peer: %02x:%02x:%02x:%02x:%02x:%02x",
               peer_addr.val[0], peer_addr.val[1], peer_addr.val[2],
               peer_addr.val[3], peer_addr.val[4], peer_addr.val[5]);

    return 0;
}

uint16_t
ble_gattc_cache_conn_get_svc_changed_handle(uint16_t conn_handle)
{
    struct ble_gattc_cache_conn *peer;
    const struct ble_gattc_cache_conn_chr *chr;

    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        BLE_HS_LOG(ERROR, "Cannot find connection with conn_handle %d", conn_handle);
#if MYNEWT_VAL(BLE_DEFER_CONN_EVENTS)
        return 0;
#else
        return -1;
#endif
    }

    /* Check if attr_handle is of service change char */
    chr = ble_gattc_cache_conn_chr_find_uuid(peer, BLE_UUID16_DECLARE(BLE_GATT_SVC_UUID16),
                                             BLE_UUID16_DECLARE(BLE_SVC_GATT_CHR_SERVICE_CHANGED_UUID16));

    if (chr == NULL) {
        BLE_HS_LOG(DEBUG, "Cannot find service change characteristic");
#if MYNEWT_VAL(BLE_DEFER_CONN_EVENTS)
        return 0;
#else
        return -1;
#endif
    }
    return chr->chr.val_handle;
}
#endif

void
ble_gattc_cache_conn_free_mem(void)
{
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars != NULL) {
#endif
    if (ble_gattc_cache_conn_mem) {
        nimble_platform_mem_free(ble_gattc_cache_conn_mem);
        ble_gattc_cache_conn_mem = NULL;
    }
    os_mempool_unregister(&ble_gattc_cache_conn_pool);

    if (ble_gattc_cache_conn_svc_mem) {
        nimble_platform_mem_free(ble_gattc_cache_conn_svc_mem);
        ble_gattc_cache_conn_svc_mem = NULL;
    }
    os_mempool_unregister(&ble_gattc_cache_conn_svc_pool);

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    if (ble_gattc_cache_conn_incl_svc_mem) {
        nimble_platform_mem_free(ble_gattc_cache_conn_incl_svc_mem);
        ble_gattc_cache_conn_incl_svc_mem = NULL;
    }
    os_mempool_unregister(&ble_gattc_cache_conn_incl_svc_pool);
#endif

    if (ble_gattc_cache_conn_chr_mem) {
        nimble_platform_mem_free(ble_gattc_cache_conn_chr_mem);
        ble_gattc_cache_conn_chr_mem = NULL;
    }
    os_mempool_unregister(&ble_gattc_cache_conn_chr_pool);

    if (ble_gattc_cache_conn_dsc_mem) {
        nimble_platform_mem_free(ble_gattc_cache_conn_dsc_mem);
        ble_gattc_cache_conn_dsc_mem = NULL;
    }
    os_mempool_unregister(&ble_gattc_cache_conn_dsc_pool);

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    }
#endif

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars != NULL) {
        nimble_platform_mem_free(ble_gattc_cache_conn_static_vars);
        ble_gattc_cache_conn_static_vars = NULL;
    }
#endif
}

void
ble_gattc_cache_conn_free_all_mem(void)
{
    ble_gattc_cache_conn_free_mem();
#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    ble_gattc_cache_free_mem();
#endif
}

int
ble_gattc_cache_conn_init(void)
{
    int rc;
    int max_ble_gattc_cache_conns;
    int max_svcs;
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    int max_incl_svcs;
#endif
    int max_chrs;
    int max_dscs;
    void *storage_cb;

    max_ble_gattc_cache_conns  = MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS);
    max_svcs = (MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS)) *
               (MYNEWT_VAL(BLE_GATT_CACHING_MAX_SVCS));
#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    max_incl_svcs = (MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS)) *
                    (MYNEWT_VAL(BLE_GATT_CACHING_MAX_INCL_SVCS));
#endif
    max_chrs = (MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS)) *
               (MYNEWT_VAL(BLE_GATT_CACHING_MAX_CHRS));
    max_dscs = (MYNEWT_VAL(BLE_GATT_CACHING_MAX_CONNS)) *
               (MYNEWT_VAL(BLE_GATT_CACHING_MAX_DSCS));
    /* Free memory first in case this function gets called more than once. */
    ble_gattc_cache_conn_free_all_mem();

#if MYNEWT_VAL(BLE_STATIC_TO_DYNAMIC)
    if (ble_gattc_cache_conn_static_vars == NULL) {
        if (ble_gattc_cache_conn_static_vars_init() == NULL) {
            rc = BLE_HS_ENOMEM;
            goto err;
        }
    }
#endif

#if !MYNEWT_VAL(MP_RUNTIME_ALLOC)
    ble_gattc_cache_conn_mem = nimble_platform_mem_malloc(
                                   OS_MEMPOOL_BYTES(max_ble_gattc_cache_conns, sizeof(struct ble_gattc_cache_conn)));
    if (ble_gattc_cache_conn_mem == NULL) {
        rc = BLE_HS_ENOMEM;
        goto err;
    }
#endif

    rc = os_mempool_init(&ble_gattc_cache_conn_pool, max_ble_gattc_cache_conns,
                         sizeof(struct ble_gattc_cache_conn), ble_gattc_cache_conn_mem,
                         "ble_gattc_cache_conn_pool");
    if (rc != 0) {
        rc = BLE_HS_EOS;
        goto err;
    }

#if !MYNEWT_VAL(MP_RUNTIME_ALLOC)
    ble_gattc_cache_conn_svc_mem = nimble_platform_mem_malloc(
                                       OS_MEMPOOL_BYTES(max_svcs, sizeof(struct ble_gattc_cache_conn_svc)));
    if (ble_gattc_cache_conn_svc_mem == NULL) {
        rc = BLE_HS_ENOMEM;
        goto err;
    }
#endif

    rc = os_mempool_init(&ble_gattc_cache_conn_svc_pool, max_svcs,
                         sizeof(struct ble_gattc_cache_conn_svc), ble_gattc_cache_conn_svc_mem,
                         "ble_gattc_cache_conn_svc_pool");
    if (rc != 0) {
        rc = BLE_HS_EOS;
        goto err;
    }

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
#if !MYNEWT_VAL(MP_RUNTIME_ALLOC)
   ble_gattc_cache_conn_incl_svc_mem = nimble_platform_mem_malloc(
                                    OS_MEMPOOL_BYTES(max_incl_svcs, sizeof(struct ble_gattc_cache_conn_incl_svc)));
    if (ble_gattc_cache_conn_incl_svc_mem == NULL) {
        rc = BLE_HS_ENOMEM;
        goto err;
    }
#endif

    rc = os_mempool_init(&ble_gattc_cache_conn_incl_svc_pool, max_incl_svcs,
                         sizeof(struct ble_gattc_cache_conn_incl_svc), ble_gattc_cache_conn_incl_svc_mem,
                         "ble_gattc_cache_conn_incl_svc_pool");
    if (rc != 0) {
        rc = BLE_HS_EOS;
        goto err;
    }
#endif

#if !MYNEWT_VAL(MP_RUNTIME_ALLOC)
    ble_gattc_cache_conn_chr_mem = nimble_platform_mem_malloc(
                                       OS_MEMPOOL_BYTES(max_chrs, sizeof(struct ble_gattc_cache_conn_chr)));
    if (ble_gattc_cache_conn_chr_mem == NULL) {
        rc = BLE_HS_ENOMEM;
        goto err;
    }
#endif

    rc = os_mempool_init(&ble_gattc_cache_conn_chr_pool, max_chrs,
                         sizeof(struct ble_gattc_cache_conn_chr), ble_gattc_cache_conn_chr_mem,
                         "ble_gattc_cache_conn_chr_pool");
    if (rc != 0) {
        rc = BLE_HS_EOS;
        goto err;
    }

#if !MYNEWT_VAL(MP_RUNTIME_ALLOC)
    ble_gattc_cache_conn_dsc_mem = nimble_platform_mem_malloc(
                                       OS_MEMPOOL_BYTES(max_dscs, sizeof(struct ble_gattc_cache_conn_dsc)));
    if (ble_gattc_cache_conn_dsc_mem == NULL) {
        rc = BLE_HS_ENOMEM;
        goto err;
    }
#endif

    rc = os_mempool_init(&ble_gattc_cache_conn_dsc_pool, max_dscs,
                         sizeof(struct ble_gattc_cache_conn_dsc), ble_gattc_cache_conn_dsc_mem,
                         "ble_gattc_cache_conn_dsc_pool");
    if (rc != 0) {
        rc = BLE_HS_EOS;
        goto err;
    }

    storage_cb = NULL;
    rc = ble_gattc_cache_init(storage_cb);
    if (rc != 0) {
        goto err;
    }
    return 0;

err:
    ble_gattc_cache_conn_free_all_mem();
    return rc;
}

#if MYNEWT_VAL(BLE_GATTC)
/**
 * Returns a pointer to a GATT error object with the specified fields.  The
 * returned object is statically allocated, so this function is not reentrant.
 * This function should only ever be called by the ble_hs task.
 */
static struct ble_gatt_error *
ble_gattc_cache_error(int status, uint16_t att_handle)
{
    /* For consistency, always indicate a handle of 0 on success. */
    if (status == 0 || status == BLE_HS_EDONE) {
        att_handle = 0;
    }

    ble_gattc_cache_conn_error.status = status;
    ble_gattc_cache_conn_error.att_handle = att_handle;
    return &ble_gattc_cache_conn_error;
}

static void
ble_gattc_cache_conn_disc_start_ev(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_conn *peer;
    struct ble_gattc_cache_conn_op op;
    uint16_t conn_handle;
    bool has_pending_op;
    int rc;

    conn_handle = *(uint16_t *)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(peer);
    if (peer->cache_state != CACHE_INVALID) {
        if (ble_gattc_cache_conn_pending_schedule_locked(peer)) {
            ble_hs_unlock_nested();
            return;
        }
        has_pending_op = ble_gattc_cache_conn_take_op(peer, &op);
        ble_hs_unlock_nested();
        if (has_pending_op) {
            ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op,
                                                     BLE_HS_EINVAL);
        }
        return;
    }
    ble_hs_unlock_nested();

    rc = ble_gattc_cache_conn_disc(peer);
    if (rc != 0) {
        ble_gattc_cache_conn_disc_complete(peer, rc, false);
    }
}

static void
ble_gattc_cache_conn_disc_start_schedule_locked(
    struct ble_gattc_cache_conn *peer)
{
    ble_gattc_cache_conn_disc_ev_init(peer,
                                      ble_gattc_cache_conn_disc_start_ev);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(),
                       &peer->disc_ev);
}

static void
ble_gattc_cache_conn_verify_start_ev(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_conn *peer;
    struct ble_gattc_cache_conn_op op;
    uint16_t conn_handle;
    bool has_pending_op;
    int rc;

    conn_handle = *(uint16_t *)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    peer = ble_gattc_cache_conn_find(conn_handle);
    if (peer == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(peer);
    if (peer->cache_state != VERIFY_IN_PROGRESS) {
        if (ble_gattc_cache_conn_pending_schedule_locked(peer)) {
            ble_hs_unlock_nested();
            return;
        }
        has_pending_op = ble_gattc_cache_conn_take_op(peer, &op);
        ble_hs_unlock_nested();
        if (has_pending_op) {
            ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op,
                                                     BLE_HS_EINVAL);
        }
        return;
    }
    ble_hs_unlock_nested();

    rc = ble_gattc_read_by_uuid(
        conn_handle, 0x0001, 0xFFFF,
        BLE_UUID16_DECLARE(BLE_SVC_GATT_CHR_DATABASE_HASH_UUID16),
        ble_gattc_cache_conn_on_read, (void *)(uintptr_t)conn_handle);
    if (rc != 0) {
        has_pending_op = false;
        ble_hs_lock_nested();
        peer = ble_gattc_cache_conn_find(conn_handle);
        if (peer != NULL && peer->cache_state == VERIFY_IN_PROGRESS) {
            /* Send failure does not invalidate the cache. */
            peer->cache_state = CACHE_LOADED;
            has_pending_op = ble_gattc_cache_conn_take_op(peer, &op);
        }
        ble_hs_unlock_nested();
        if (has_pending_op) {
            ble_gattc_cache_conn_pending_op_dispatch(conn_handle, &op, rc);
        }
    }
}

/* Caller holds host lock. */
static int
ble_gattc_cache_conn_verify_locked(struct ble_gattc_cache_conn *conn)
{
    const struct ble_gattc_cache_conn_chr *chr;
    struct ble_hs_conn *gap_conn;

    if (conn->cache_state == CACHE_VERIFIED) {
        return 0;
    }

    gap_conn = ble_hs_conn_find(conn->conn_handle);

    if (gap_conn == NULL) {
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        return BLE_HS_ENOTCONN;
    }
#if MYNEWT_VAL(BLE_GATT_CACHING_ASSOC_ENABLE)
    if (conn->assoc_success && conn->cache_state == CACHE_LOADED) {
        service_sanity_check(&conn->svcs);
        conn->cache_state = CACHE_VERIFIED;
        BLE_HS_LOG(INFO, "Associate complete, skipping Discovery");
        return 0;
    }
#endif
    if (conn->cache_state == CACHE_LOADED) {
        chr = ble_gattc_cache_conn_chr_find_uuid(
            conn, BLE_UUID16_DECLARE(BLE_GATT_SVC_UUID16),
            BLE_UUID16_DECLARE(BLE_SVC_GATT_CHR_DATABASE_HASH_UUID16));
        if (chr == NULL) {
            /* No Service Changed; invalidate cache. */
            conn->cache_state = CACHE_INVALID;
            return 0;
        }

        conn->cache_state = VERIFY_IN_PROGRESS;
        ble_gattc_cache_conn_disc_ev_init(
            conn, ble_gattc_cache_conn_verify_start_ev);
        ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(),
                           &conn->disc_ev);
        return 0;
    }
    return 0;
}

static bool
ble_gattc_cache_conn_pending_schedule_locked(
    struct ble_gattc_cache_conn *peer)
{
    ble_npl_event_fn *event_fn;
    int rc;

    if (!peer->pending_op.active) {
        return true;
    }

    switch (peer->cache_state) {
    case CACHE_INVALID:
        ble_gattc_cache_conn_disc_start_schedule_locked(peer);
        return true;
    case CACHE_LOADED:
        rc = ble_gattc_cache_conn_verify_locked(peer);
        if (rc != 0) {
            return false;
        }
        return ble_gattc_cache_conn_pending_schedule_locked(peer);
    case CACHE_VERIFIED:
        switch (peer->pending_op.cb_type) {
        case BLE_GATT_OP_DISC_ALL_SVCS:
            event_fn = ble_gattc_cache_search_all_svcs_cb;
            break;
        case BLE_GATT_OP_DISC_SVC_UUID:
            event_fn = ble_gattc_cache_conn_search_svc_by_uuid_cb;
            break;
        case BLE_GATT_OP_FIND_INC_SVCS:
            event_fn = ble_gattc_cache_conn_search_inc_svcs_cb;
            break;
        case BLE_GATT_OP_DISC_ALL_CHRS:
            event_fn = ble_gattc_cache_conn_search_all_chrs_cb;
            break;
        case BLE_GATT_OP_DISC_CHR_UUID:
            event_fn = ble_gattc_cache_conn_search_chrs_by_uuid_cb;
            break;
        case BLE_GATT_OP_DISC_ALL_DSCS:
            event_fn = ble_gattc_cache_conn_search_all_dscs_cb;
            break;
        default:
            return false;
        }
        ble_gattc_cache_conn_disc_ev_init(peer, event_fn);
        ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(),
                           &peer->disc_ev);
        return true;
    case VERIFY_IN_PROGRESS:
    case SVC_DISC_IN_PROGRESS:
    case CHR_DISC_IN_PROGRESS:
    case INC_DISC_IN_PROGRESS:
    case DSC_DISC_IN_PROGRESS:
        return true;
    default:
        return false;
    }
}

static void ble_gattc_cache_search_all_svcs_cb(struct ble_npl_event *ev)
{
    /* return all services */
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_op op;
    struct ble_gatt_svc *svcs;
    size_t svc_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;
    ble_gatt_disc_svc_fn *dcb;
    bool aborted;

    svcs = NULL;
    svc_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }

    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->type == BLE_GATT_SVC_TYPE_PRIMARY) {
            svc_count++;
        }
    }
    if (svc_count != 0) {
        svcs = nimble_platform_mem_malloc(svc_count * sizeof(*svcs));
        if (svcs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->type == BLE_GATT_SVC_TYPE_PRIMARY) {
                    svcs[i++] = svc->svc;
                }
            }
        }
    }
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(svcs);
        return;
    }

    if (status != 0) {
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
        return;
    }

    aborted = false;
    for (i = 0; i < svc_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0), &svcs[i],
                op.cb_arg) != 0) {
            aborted = true;
            break;
        }
    }
    if (!aborted) {
        status = BLE_HS_EDONE;
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
    }
    nimble_platform_mem_free(svcs);

    return;
}

static int
ble_gattc_cache_conn_fill_op(struct ble_gattc_cache_conn_op *op,
                             uint16_t start_handle, uint16_t end_handle,
                             const ble_uuid_t *uuid, void *cb, void *cb_arg,
                             uint8_t cb_type)
{
    int rc;

    memset(op, 0, sizeof(*op));
    if (uuid != NULL && uuid->type != 0) {
        rc = ble_uuid_to_any(uuid, &op->uuid);
        if (rc != 0) {
            return rc;
        }
    }

    op->cb = cb;
    op->cb_arg = cb_arg;
    op->cb_type = cb_type;
    op->start_handle = start_handle;
    op->end_handle = end_handle;
    op->active = 1;

    return 0;
}

static bool
ble_gattc_cache_conn_take_op(struct ble_gattc_cache_conn *peer,
                             struct ble_gattc_cache_conn_op *out_op)
{
    if (!peer->pending_op.active) {
        return false;
    }

    *out_op = peer->pending_op;
    memset(&peer->pending_op, 0, sizeof(peer->pending_op));
    return true;
}

int
ble_gattc_cache_conn_search_all_svcs(uint16_t conn_handle,
                                     ble_gatt_disc_svc_fn *cb, void *cb_arg)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    ble_uuid_t uuid = {0};
    int rc;

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_DISC_ALL_SVCS, 0, 0, &uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_search_all_svcs_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}

static void
ble_gattc_cache_conn_search_svc_by_uuid_cb(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_op op;
    struct ble_gatt_svc *svcs;
    size_t svc_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;
    ble_gatt_disc_svc_fn *dcb;

    svcs = NULL;
    svc_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    /* this is to confirm if the connection still exist */
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }

    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->type == BLE_GATT_SVC_TYPE_PRIMARY &&
            ble_uuid_cmp(&svc->svc.uuid.u, &op.uuid.u) == 0) {
            svc_count++;
        }
    }
    if (svc_count != 0) {
        svcs = nimble_platform_mem_malloc(svc_count * sizeof(*svcs));
        if (svcs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->type == BLE_GATT_SVC_TYPE_PRIMARY &&
                    ble_uuid_cmp(&svc->svc.uuid.u, &op.uuid.u) == 0) {
                    svcs[i++] = svc->svc;
                }
            }
        }
    }
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(svcs);
        return;
    }
    if (status != 0) {
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
        return;
    }
    for (i = 0; i < svc_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0), &svcs[i],
                op.cb_arg) != 0) {
            nimble_platform_mem_free(svcs);
            return;
        }
    }
    status = BLE_HS_EDONE;
    dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
    nimble_platform_mem_free(svcs);

    return;
}

int
ble_gattc_cache_conn_search_svc_by_uuid(uint16_t conn_handle, const ble_uuid_t *uuid,
                                        ble_gatt_disc_svc_fn *cb, void *cb_arg)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    int rc;

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_DISC_SVC_UUID, 0, 0, uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_conn_search_svc_by_uuid_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}

static void
ble_gattc_cache_conn_search_inc_svcs_cb(struct ble_npl_event *ev)
{
    /* return all included services */
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_op op;
    size_t incl_svc_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    struct ble_gattc_cache_conn_incl_svc *incl_svc;
    struct ble_gatt_incl_svc *incl_svcs;
    ble_gatt_disc_incl_svc_fn *dcb;
#else
    struct ble_gatt_svc *incl_svcs;
    ble_gatt_disc_svc_fn *dcb;
#endif

    incl_svcs = NULL;
    incl_svc_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->svc.end_handle < op.start_handle) {
            continue;
        }
        if (svc->svc.start_handle > op.end_handle) {
            break;
        }
        SLIST_FOREACH(incl_svc, &svc->incl_svc, next) {
            if (incl_svc->svc.handle < op.start_handle ||
                incl_svc->svc.handle > op.end_handle) {
                continue;
            }
            incl_svc_count++;
        }
    }
    if (incl_svc_count != 0) {
        incl_svcs = nimble_platform_mem_malloc(incl_svc_count *
                                                sizeof(*incl_svcs));
        if (incl_svcs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->svc.end_handle < op.start_handle) {
                    continue;
                }
                if (svc->svc.start_handle > op.end_handle) {
                    break;
                }
                SLIST_FOREACH(incl_svc, &svc->incl_svc, next) {
                    if (incl_svc->svc.handle >= op.start_handle &&
                        incl_svc->svc.handle <= op.end_handle) {
                        incl_svcs[i++] = incl_svc->svc;
                    }
                }
            }
        }
    }
#else
    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->type == BLE_GATT_SVC_TYPE_SECONDARY &&
                (svc->svc.start_handle >= op.start_handle &&
                 svc->svc.end_handle <= op.end_handle)) {
            incl_svc_count++;
        }
    }
    if (incl_svc_count != 0) {
        incl_svcs = nimble_platform_mem_malloc(incl_svc_count *
                                                sizeof(*incl_svcs));
        if (incl_svcs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->type == BLE_GATT_SVC_TYPE_SECONDARY &&
                    svc->svc.start_handle >= op.start_handle &&
                    svc->svc.end_handle <= op.end_handle) {
                    incl_svcs[i++] = svc->svc;
                }
            }
        }
    }
#endif
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(incl_svcs);
        return;
    }
    if (status != 0) {
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
        return;
    }
    for (i = 0; i < incl_svc_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0),
                &incl_svcs[i], op.cb_arg) != 0) {
            nimble_platform_mem_free(incl_svcs);
            return;
        }
    }
    status = BLE_HS_EDONE;
    dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
    nimble_platform_mem_free(incl_svcs);
    return;
}

#if MYNEWT_VAL(BLE_GATT_CACHING_INCLUDE_SERVICES)
int
ble_gattc_cache_conn_search_inc_svcs(uint16_t conn_handle, uint16_t start_handle,
                                     uint16_t end_handle,
                                     ble_gatt_disc_incl_svc_fn *cb, void *cb_arg)
#else
int
ble_gattc_cache_conn_search_inc_svcs(uint16_t conn_handle, uint16_t start_handle,
                                     uint16_t end_handle,
                                     ble_gatt_disc_svc_fn *cb, void *cb_arg)
#endif
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    ble_uuid_t uuid = {0};
    int rc;

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_FIND_INC_SVCS,
                                  start_handle, end_handle, &uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_conn_search_inc_svcs_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}

static void
ble_gattc_cache_conn_search_all_chrs_cb(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_op op;
    struct ble_gatt_chr *chrs;
    size_t chr_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;
    ble_gatt_chr_fn *dcb;

    chrs = NULL;
    chr_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }

    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->svc.end_handle < op.start_handle) {
            continue;
        }
        if (svc->svc.start_handle > op.end_handle) {
            break;
        }
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (chr->chr.def_handle < op.start_handle ||
                chr->chr.def_handle > op.end_handle) {
                continue;
            }
            chr_count++;
        }
    }
    if (chr_count != 0) {
        chrs = nimble_platform_mem_malloc(chr_count * sizeof(*chrs));
        if (chrs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->svc.end_handle < op.start_handle) {
                    continue;
                }
                if (svc->svc.start_handle > op.end_handle) {
                    break;
                }
                SLIST_FOREACH(chr, &svc->chrs, next) {
                    if (chr->chr.def_handle >= op.start_handle &&
                        chr->chr.def_handle <= op.end_handle) {
                        chrs[i++] = chr->chr;
                    }
                }
            }
        }
    }
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(chrs);
        return;
    }
    if (status != 0) {
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
        return;
    }
    for (i = 0; i < chr_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0), &chrs[i],
                op.cb_arg) != 0) {
            nimble_platform_mem_free(chrs);
            return;
        }
    }
    status = BLE_HS_EDONE;
    dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
    nimble_platform_mem_free(chrs);

    return;
}

int
ble_gattc_cache_conn_search_all_chrs(uint16_t conn_handle, uint16_t start_handle,
                                     uint16_t end_handle, ble_gatt_chr_fn *cb,
                                     void *cb_arg)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    ble_uuid_t uuid = {0};
    int rc;

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_DISC_ALL_CHRS,
                                  start_handle, end_handle, &uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_conn_search_all_chrs_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}

static void
ble_gattc_cache_conn_search_chrs_by_uuid_cb(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_op op;
    struct ble_gatt_chr *chrs;
    size_t chr_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;
    ble_gatt_chr_fn *dcb;

    chrs = NULL;
    chr_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }

    SLIST_FOREACH(svc, &conn->svcs, next) {
        if (svc->svc.end_handle < op.start_handle) {
            continue;
        }
        if (svc->svc.start_handle > op.end_handle) {
            break;
        }
        SLIST_FOREACH(chr, &svc->chrs, next) {
            if (chr->chr.def_handle >= op.start_handle &&
                chr->chr.def_handle <= op.end_handle &&
                ble_uuid_cmp(&chr->chr.uuid.u, &op.uuid.u) == 0) {
                chr_count++;
            }
        }
    }
    if (chr_count != 0) {
        chrs = nimble_platform_mem_malloc(chr_count * sizeof(*chrs));
        if (chrs == NULL) {
            status = BLE_HS_ENOMEM;
        } else {
            i = 0;
            SLIST_FOREACH(svc, &conn->svcs, next) {
                if (svc->svc.end_handle < op.start_handle) {
                    continue;
                }
                if (svc->svc.start_handle > op.end_handle) {
                    break;
                }
                SLIST_FOREACH(chr, &svc->chrs, next) {
                    if (chr->chr.def_handle >= op.start_handle &&
                        chr->chr.def_handle <= op.end_handle &&
                        ble_uuid_cmp(&chr->chr.uuid.u, &op.uuid.u) == 0) {
                        chrs[i++] = chr->chr;
                    }
                }
            }
        }
    }
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(chrs);
        return;
    }
    if (status != 0) {
        dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
        return;
    }
    for (i = 0; i < chr_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0), &chrs[i],
                op.cb_arg) != 0) {
            nimble_platform_mem_free(chrs);
            return;
        }
    }
    status = BLE_HS_EDONE;
    dcb(conn_handle, ble_gattc_cache_error(status, 0), NULL, op.cb_arg);
    nimble_platform_mem_free(chrs);

    return;
}

int
ble_gattc_cache_conn_search_chrs_by_uuid(uint16_t conn_handle, uint16_t start_handle,
                                         uint16_t end_handle, const ble_uuid_t *uuid,
                                         ble_gatt_chr_fn *cb, void *cb_arg)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    int rc;

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_DISC_CHR_UUID,
                                  start_handle, end_handle, uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_conn_search_chrs_by_uuid_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}

static void
ble_gattc_cache_conn_search_all_dscs_cb(struct ble_npl_event *ev)
{
    struct ble_gattc_cache_dsc_result {
        uint16_t chr_val_handle;
        struct ble_gatt_dsc dsc;
    };
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_svc *svc;
    struct ble_gattc_cache_conn_chr *chr;
    struct ble_gattc_cache_conn_dsc *dsc;
    struct ble_gattc_cache_conn_op op;
    struct ble_gattc_cache_dsc_result *dscs;
    size_t dsc_count;
    size_t i;
    int status = 0;
    uint16_t conn_handle;
    ble_gatt_dsc_fn *dcb;
    bool aborted;

    dscs = NULL;
    dsc_count = 0;
    conn_handle = *(uint16_t*)ble_npl_event_get_arg(ev);
    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        ble_hs_unlock_nested();
        return;
    }

    ble_gattc_cache_conn_disc_ev_deinit(conn);
    if (!ble_gattc_cache_conn_take_op(conn, &op)) {
        ble_hs_unlock_nested();
        return;
    }
    svc = ble_gattc_cache_conn_svc_find_range(conn, op.start_handle);
    if (svc == NULL) {
        status = BLE_HS_EINVAL;
    } else {
        chr = ble_gattc_cache_conn_chr_find_range(svc, op.start_handle);
        if (chr == NULL) {
            status = BLE_HS_EINVAL;
        } else {
            SLIST_FOREACH(dsc, &chr->dscs, next) {
                if (dsc->dsc.handle >= op.start_handle &&
                    dsc->dsc.handle <= op.end_handle) {
                    dsc_count++;
                }
            }
            if (dsc_count != 0) {
                dscs = nimble_platform_mem_malloc(dsc_count * sizeof(*dscs));
                if (dscs == NULL) {
                    status = BLE_HS_ENOMEM;
                } else {
                    i = 0;
                    SLIST_FOREACH(dsc, &chr->dscs, next) {
                        if (dsc->dsc.handle >= op.start_handle &&
                            dsc->dsc.handle <= op.end_handle) {
                            dscs[i].chr_val_handle = chr->chr.val_handle;
                            dscs[i].dsc = dsc->dsc;
                            i++;
                        }
                    }
                }
            }
        }
    }
    ble_hs_unlock_nested();

    dcb = op.cb;
    if (dcb == NULL) {
        nimble_platform_mem_free(dscs);
        return;
    }
    if (status != 0) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0),
                0, NULL, op.cb_arg) != 0) {
            nimble_platform_mem_free(dscs);
            return;
        }
        return;
    }

    aborted = false;
    for (i = 0; i < dsc_count; i++) {
        if (dcb(conn_handle, ble_gattc_cache_error(status, 0),
                dscs[i].chr_val_handle, &dscs[i].dsc, op.cb_arg) != 0) {
            aborted = true;
            break;
        }
    }
    if (!aborted) {
        status = BLE_HS_EDONE;
        dcb(conn_handle, ble_gattc_cache_error(status, 0), 0, NULL,
            op.cb_arg);
    }
    nimble_platform_mem_free(dscs);

    return;
}

int
ble_gattc_cache_conn_search_all_dscs(uint16_t conn_handle, uint16_t start_handle,
                                     uint16_t end_handle,
                                     ble_gatt_dsc_fn *cb, void *cb_arg)
{
    struct ble_gattc_cache_conn *conn;
    struct ble_gattc_cache_conn_op *op;
    int rc;
    ble_uuid_t uuid = {0};

    ble_hs_lock_nested();
    conn = ble_gattc_cache_conn_find(conn_handle);
    if (conn == NULL) {
        BLE_HS_LOG(DEBUG, "No connection in the Cache"
                   "HANDLE=%d\n",
                   conn_handle);
        BLE_HS_LOG(ERROR, "%s rc=%d\n", __func__, BLE_HS_ENOTCONN);
        ble_hs_unlock_nested();
        return BLE_HS_ENOTCONN;
    }

    rc = ble_gattc_cache_conn_verify_locked(conn);
    if (rc != 0) {
        ble_hs_unlock_nested();
        return rc;
    }

    CHECK_CACHE_CONN_STATE_LOCKED(conn->cache_state, cb, cb_arg,
                                  BLE_GATT_OP_DISC_ALL_DSCS,
                                  start_handle, end_handle, &uuid);
    /* put the event in the queue to mimic the gattc behaviour */
    ble_gattc_cache_conn_disc_ev_init(conn, ble_gattc_cache_conn_search_all_dscs_cb);
    ble_npl_eventq_put((struct ble_npl_eventq *)ble_hs_evq_get(), &conn->disc_ev);
    ble_hs_unlock_nested();
    return 0;
}
#endif
#endif
