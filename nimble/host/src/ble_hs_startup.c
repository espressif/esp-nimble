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

#include <stddef.h>
#include <string.h>
#include "host/ble_hs.h"
#include "host/ble_hs_hci.h"
#include "ble_hs_priv.h"
#include "host/ble_hs_log.h"
#if MYNEWT_VAL(BLE_ISO)
#include "host/ble_hs_iso.h"
#endif /* MYNEWT_VAL(BLE_ISO) */

#if !MYNEWT_VAL(BLE_CONTROLLER)
static int
ble_hs_startup_read_sup_f_tx(void)
{
    struct ble_hci_ip_rd_loc_supp_feat_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                      BLE_HCI_OCF_IP_RD_LOC_SUPP_FEAT),
                           NULL, 0, &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    /* for now we don't use it outside of init sequence so check this here
     * LE Supported (Controller) byte 4, bit 6
     */
    if (!(le64toh(rsp.features) & 0x0000004000000000)) {
        BLE_HS_LOG(ERROR, "Controller doesn't support LE\n");
        return BLE_HS_ECONTROLLER;
    }

    return 0;
}
#endif

static int
ble_hs_startup_read_local_ver_tx(void)
{
    struct ble_hci_ip_rd_local_ver_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                      BLE_HCI_OCF_IP_RD_LOCAL_VER),
                           NULL, 0, &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    /* For now we are interested only in HCI Version */
    ble_hs_hci_set_hci_version(rsp.hci_ver);

    return 0;
}

static int
ble_hs_startup_read_sup_cmd_tx(void)
{
    struct ble_hci_ip_rd_loc_supp_cmd_rp rsp;
    struct ble_hs_hci_sup_cmd sup_cmd;
    int rc;

#if MYNEWT_VAL(BLE_ROOB)
    /* commands[] is larger than the v1 response; clear the extra octets. */
    memset(&sup_cmd, 0, sizeof(sup_cmd));
#endif

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                      BLE_HCI_OCF_IP_RD_LOC_SUPP_CMD),
                           NULL, 0, &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    memcpy(sup_cmd.commands, rsp.commands, sizeof(rsp.commands));

#if MYNEWT_VAL(BLE_ROOB)
    /* Octet 49 bit 0 advertises Read Local Supported Commands [v2]. */
    if ((sup_cmd.commands[49] & 0x01) != 0) {
        struct ble_hci_ip_rd_loc_supp_cmd_v2_rp rsp_v2;

        memset(&rsp_v2, 0, sizeof(rsp_v2));
        rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                          BLE_HCI_OCF_IP_RD_LOC_SUPP_CMD_V2),
                               NULL, 0, &rsp_v2, sizeof(rsp_v2));
        if (rc == 0) {
            memcpy(sup_cmd.commands, rsp_v2.commands,
                   sizeof(sup_cmd.commands));
        } else if (rc == BLE_HS_HCI_ERR(BLE_ERR_UNKNOWN_HCI_CMD)) {
            /* Controller set the [v2] bit but rejected the command: keep the
             * v1 octets and clear the bit so the cached table is accurate.
             */
            sup_cmd.commands[49] &= ~0x01;
        } else {
            return rc;
        }
    }
#endif

    ble_hs_hci_set_hci_supported_cmd(sup_cmd);
    return 0;
}

static int
ble_hs_startup_le_read_sup_f_tx(void)
{
    struct ble_hci_le_rd_loc_supp_feat_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                      BLE_HCI_OCF_LE_RD_LOC_SUPP_FEAT),
                           NULL, 0, &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    ble_hs_hci_set_le_supported_feat(le64toh(rsp.features));

    return 0;
}

#if MYNEWT_VAL(BLE_ROLE_CENTRAL) || MYNEWT_VAL(BLE_ROLE_PERIPHERAL)
#if MYNEWT_VAL(BLE_ISO)
static int
ble_hs_startup_le_read_buf_sz_v2_tx(uint16_t *out_acl_pktlen, uint8_t *out_max_acl_pkts,
                                    uint16_t *out_iso_pktlen, uint8_t *out_max_iso_pkts)
{
    struct ble_hci_le_rd_buf_size_v2_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                      BLE_HCI_OCF_LE_RD_BUF_SIZE_V2), NULL, 0,
                           &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    *out_acl_pktlen = le16toh(rsp.data_len);
    *out_max_acl_pkts = rsp.data_packets;
    *out_iso_pktlen = le16toh(rsp.iso_data_len);
    *out_max_iso_pkts = rsp.iso_data_packets;

    BLE_HS_LOG(INFO, "LE Read Buffer Size v2: %u %u %u %u",
               *out_acl_pktlen, *out_max_acl_pkts,
               *out_iso_pktlen, *out_max_iso_pkts);

    return 0;
}
#else /* MYNEWT_VAL(BLE_ISO) */
static int
ble_hs_startup_le_read_buf_sz_tx(uint16_t *out_pktlen, uint8_t *out_max_pkts)
{
    struct ble_hci_le_rd_buf_size_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                      BLE_HCI_OCF_LE_RD_BUF_SIZE), NULL, 0,
                           &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    *out_pktlen = le16toh(rsp.data_len);
    *out_max_pkts = rsp.data_packets;

    return 0;
}
#endif /* MYNEWT_VAL(BLE_ISO) */

static int
ble_hs_startup_read_buf_sz_tx(uint16_t *out_pktlen, uint16_t *out_max_pkts)
{
    struct ble_hci_ip_rd_buf_size_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                      BLE_HCI_OCF_IP_RD_BUF_SIZE), NULL, 0,
                           &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    *out_pktlen = le16toh(rsp.acl_data_len);
    *out_max_pkts = le16toh(rsp.acl_num);

    return 0;
}

static int
ble_hs_startup_read_buf_sz(void)
{
    uint16_t le_pktlen = 0;
    uint16_t max_pkts = 0;
    uint16_t pktlen = 0;
    uint8_t le_max_pkts = 0;
#if MYNEWT_VAL(BLE_ISO)
    uint16_t iso_pktlen = 0;
    uint8_t iso_max_pkts = 0;
#endif /* MYNEWT_VAL(BLE_ISO) */
    int rc;

#if MYNEWT_VAL(BLE_ISO)
    rc = ble_hs_startup_le_read_buf_sz_v2_tx(&le_pktlen, &le_max_pkts, &iso_pktlen, &iso_max_pkts);
#else /* MYNEWT_VAL(BLE_ISO) */
    rc = ble_hs_startup_le_read_buf_sz_tx(&le_pktlen, &le_max_pkts);
#endif /* MYNEWT_VAL(BLE_ISO) */
    if (rc != 0) {
        return rc;
    }

    if (le_pktlen != 0) {
        pktlen = le_pktlen;
        max_pkts = le_max_pkts;
    } else {
        rc = ble_hs_startup_read_buf_sz_tx(&pktlen, &max_pkts);
        if (rc != 0) {
            return rc;
        }
    }

    rc = ble_hs_hci_set_buf_sz(pktlen, max_pkts);
    if (rc != 0) {
        return rc;
    }

#if MYNEWT_VAL(BLE_ISO)
    if (iso_pktlen > 0 && iso_max_pkts > 0) {
        ble_hs_lock();
        rc = ble_hs_hci_set_iso_buf_sz(iso_pktlen, iso_max_pkts);
        ble_hs_unlock();
        if (rc != 0) {
            return rc;
        }
    }
#endif /* MYNEWT_VAL(BLE_ISO) */

    return 0;
}
#endif

static int
ble_hs_startup_read_bd_addr(void)
{
    struct ble_hci_ip_rd_bd_addr_rp rsp;
    int rc;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_INFO_PARAMS,
                                      BLE_HCI_OCF_IP_RD_BD_ADDR),
                           NULL, 0, &rsp, sizeof(rsp));
    if (rc != 0) {
        return rc;
    }

    rc = ble_hs_id_set_pub(rsp.addr);
    if (rc != 0) {
        return rc;
    }
    return 0;
}

static int
ble_hs_startup_le_set_evmask_tx(void)
{
    struct ble_hci_le_set_event_mask_cp cmd;
    uint8_t version;
    uint64_t mask;
    int rc;

    version = ble_hs_hci_get_hci_version();

    /* TODO should we also check for supported commands when setting this? */

    /**
     * Enable the following LE events:
     *     0x0000000000000001 LE Connection Complete Event
     *     0x0000000000000002 LE Advertising Report Event
     *     0x0000000000000004 LE Connection Update Complete Event
     *     0x0000000000000008 LE Read Remote Used Features Complete Event
     *     0x0000000000000010 LE Long Term Key Request Event
     */
    mask = 0x000000000000001f;

    if (version >= BLE_HCI_VER_BCS_4_1) {
        /**
         * Enable the following LE events:
         *   0x0000000000000020 LE Remote Connection Parameter Request Event */
        mask |= 0x0000000000000020;
    }

    if (version >= BLE_HCI_VER_BCS_4_2) {
        /**
         * Enable the following LE events:
         *   0x0000000000000040 LE Data Length Change Event
         *   0x0000000000000200 LE Enhanced Connection Complete Event
         *   0x0000000000000400 LE Directed Advertising Report Event
         */
        mask |= 0x0000000000000640;
    }

    if (version >= BLE_HCI_VER_BCS_5_0) {
        /**
         * Enable the following LE events:
         *   0x0000000000000800 LE PHY Update Complete Event
         *   0x0000000000001000 LE Extended Advertising Report Event
         *   0x0000000000002000 LE Periodic Advertising Sync Established Event
         *   0x0000000000004000 LE Periodic Advertising Report Event
         *   0x0000000000008000 LE Periodic Advertising Sync Lost Event
         *   0x0000000000010000 LE Extended Scan Timeout Event
         *   0x0000000000020000 LE Extended Advertising Set Terminated Event
         *   0x0000000000040000 LE Scan Request Received Event
         *   0x0000000000080000 LE Channel Selection Algorithm Event
         */
        mask |= 0x00000000000ff800;
    }

#if MYNEWT_VAL(BLE_PERIODIC_ADV_SYNC_TRANSFER)
    if (version >= BLE_HCI_VER_BCS_5_1) {
        /**
         * Enable the following LE events:
         * 0x0000000000800000 LE Periodic Advertising Sync Transfer Received event
         */
        mask |= 0x0000000000800000;
    }
#endif

#if MYNEWT_VAL(BLE_CONN_SUBRATING)
    if (version >= BLE_HCI_VER_BCS_5_3) {
        /**
         * Enable the following LE events:
         * 0x0000000400000000 LE Subrate change event
         */
        mask |= 0x0000000400000000;
    }
#endif

#if MYNEWT_VAL(BLE_POWER_CONTROL)
    if (version >= BLE_HCI_VER_BCS_5_2) {
        /**
         * Enable the following LE events:
         * 0x0000000080000000 LE Path Loss Threshold event
         * 0x0000000100000000 LE Transmit Power Reporting event
         */
        mask |= 0x0000000180000000;
    }
#endif

#if MYNEWT_VAL(BLE_PERIODIC_ADV_SYNC_BIGINFO_REPORTS) && !MYNEWT_VAL(BLE_ISO)
    if (version >= BLE_HCI_VER_BCS_5_2) {
        /**
         * Enable the following LE events:
         * 0x0000000200000000 LE BIGInfo Advertising Report event
         */
        mask |= 0x0000000200000000;
    }
#endif

#if MYNEWT_VAL(BLE_AOA_AOD)
    if (version >= BLE_HCI_VER_BCS_5_1) {
        /**
         * Enable the following LE events:
         * 0x0000000000100000 LE Connectionless IQ Report event
         * 0x0000000000200000 LE Connection IQ Report event
         * 0x0000000000400000 LE CTE Request Failed event
         */
        mask |= 0x0000000000700000;
    }
#endif

#if MYNEWT_VAL(BLE_PERIODIC_ADV_WITH_RESPONSES)
    if (version >= BLE_HCI_VER_BCS_5_4) {
        /**
         * Enable the following LE events:
         * 0x0000000800000000 LE Periodic Advertising Sync Established event V2
         * 0x0000001000000000 LE Periodic Advertising Report Event V2
         * 0x0000004000000000 LE Periodic Advertising Subevent Data Request event
         * 0x0000008000000000 LE Periodic Advertising Response Report event
         * 0x0000010000000000 LE Enhanced Connection Complete event V2
         */
        mask |= 0x000001d800000000;
    }
#endif

#if MYNEWT_VAL(BLE_PERIODIC_ADV_SYNC_TRANSFER)
    if (version >= BLE_HCI_VER_BCS_5_4) {
        /**
         * Enable the following LE events:
         * 0x0000002000000000 LE Periodic Advertising Sync Transfer Received event V2
         */
        mask |= 0x0000002000000000;
    }
#endif

#if MYNEWT_VAL(BLE_ISO)
    if (version >= BLE_HCI_VER_BCS_5_2) {
        /**
         * Enable the following LE events:
         * 0x0000000001000000 LE CIS Established event [v1]
         * 0x0000000002000000 LE CIS Request event
         * 0x0000000004000000 LE Create BIG Complete event
         * 0x0000000008000000 LE Terminate BIG Complete event
         * 0x0000000010000000 LE BIG Sync Established event
         * 0x0000000020000000 LE BIG Sync Lost event
         * 0x0000000200000000 LE BIGInfo Advertising Report event
         * 0x0000020000000000 LE CIS Established event [v2]
         */
#if MYNEWT_VAL(BLE_ISO_CENTRAL) || MYNEWT_VAL(BLE_ISO_PERIPHERAL)
        mask |= 0x0000000001000000;
#if MYNEWT_VAL(BLE_ISO_CIS_ESTAB_V2)
        mask |= 0x0000020000000000;
#endif /* MYNEWT_VAL(BLE_ISO_CIS_ESTAB_V2) */
#endif /* MYNEWT_VAL(BLE_ISO_CENTRAL) || MYNEWT_VAL(BLE_ISO_PERIPHERAL) */
#if MYNEWT_VAL(BLE_ISO_PERIPHERAL)
        mask |= 0x0000000002000000;
#endif /* MYNEWT_VAL(BLE_ISO_PERIPHERAL) */
#if MYNEWT_VAL(BLE_ISO_BROADCASTER)
        mask |= 0x000000000c000000;
#endif /* MYNEWT_VAL(BLE_ISO_BROADCASTER) */
#if MYNEWT_VAL(BLE_ISO_SYNC_RECEIVER)
        mask |= 0x0000000030000000;
#endif /* MYNEWT_VAL(BLE_ISO_SYNC_RECEIVER) */
        /* BIGInfo comes with periodic sync, not only with BIG sync */
        mask |= 0x0000000200000000;
    }
#endif /* MYNEWT_VAL(BLE_ISO) */

#if MYNEWT_VAL(BLE_CHANNEL_SOUNDING)
    if (version >= BLE_HCI_VER_BCS_5_4) {
        /**
         * Enable the following LE events:
         * 0x0000080000000000 LE CS Read Remote Supported Capabilities Complete event
         * 0x0000100000000000 LE CS Read Remote FAE Table Complete event
         * 0x0000200000000000 LE CS Security Enable Complete event
         * 0x0000400000000000 LE CS Config Complete event
         * 0x0000800000000000 LE CS Procedure Enable Complete event
         * 0x0001000000000000 LE CS Subevent Result event
         * 0x0002000000000000 LE CS Subevent Result Continue event
         * 0x0004000000000000 LE CS Test End Complete event
         */
        mask |= 0x0007f80000000000;
    }
#endif

    if (version >= BLE_HCI_VER_BCS_6_0) {
        /**
         * Enable following LE events:
         * 0x0000040000000000 LE Read All Remote Features Complete event
         * 0x0008000000000000 LE Monitored Advertisers Report event
         */
#if MYNEWT_VAL(BLE_MONITOR_ADV)
        mask |= 0x0008000000000000;
#endif

        mask |= 0x0000040000000000;
    }

#if MYNEWT_VAL(BLE_FRAME_SPACE_UPDATE)
    if (version >= BLE_HCI_VER_BCS_6_0) {
        /**
         * Enable the following LE events:
         * 0x0010000000000000 LE Frame Space Update Complete event
         */
        mask |= 0x0010000000000000;
    }
#endif

#if MYNEWT_VAL(BLE_UTP_OTA)
    if (version >= BLE_HCI_VER_BCS_6_0) {
        /**
         * Enable the following LE events:
         * 0x0020000000000000 LE UTP Receive event
         */
        mask |= 0x0020000000000000;
    }
#endif

#if MYNEWT_VAL(BLE_SHORTER_CONN_INTERVALS)
    /* SCI is a Core 6.2 feature, but controllers that support it may still
     * report HCI version 6.0, so gate on 6.0 instead of 6.2.
     */
    if (version >= BLE_HCI_VER_BCS_6_0) {
        /**
         * Enable the following LE events:
         * 0x0040000000000000 LE Connection Rate Change event
         */
        mask |= 0x0040000000000000;
    }
#endif

    cmd.event_mask = htole64(mask);

#if MYNEWT_VAL(BLE_ROOB)
    {
        struct ble_hci_le_set_event_mask_v2_cp cmd_v2;
        struct ble_hs_hci_sup_cmd sup_cmd;

        memset(&cmd_v2, 0, sizeof(cmd_v2));
        /* Only LE event bits 0-63 are used so far (highest defined in Core 6.3 is
         * bit 55), so the v2 mask is the legacy 64-bit mask in octets 0-7. Events
         * at bit 64 or above must be set directly in cmd_v2.event_mask.
         */
        memcpy(cmd_v2.event_mask, &cmd.event_mask, sizeof(cmd.event_mask));

        /* Octet 49 bit 1 indicates LE Set Event Mask [v2] support (ROOB). */
        sup_cmd = ble_hs_hci_get_hci_supported_cmd();
        if ((sup_cmd.commands[49] & 0x02) != 0) {
            rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                              BLE_HCI_OCF_LE_SET_EVENT_MASK_V2),
                                   &cmd_v2, sizeof(cmd_v2), NULL, 0);
            if (rc == 0) {
                return 0;
            }
            if (rc != BLE_HS_HCI_ERR(BLE_ERR_UNKNOWN_HCI_CMD)) {
                return rc;
            }
        }
    }
#endif

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                      BLE_HCI_OCF_LE_SET_EVENT_MASK),
                           &cmd, sizeof(cmd), NULL, 0);
    if (rc != 0) {
        return rc;
    }

    return 0;
}

static int
ble_hs_startup_set_evmask_tx(void)
{
    struct ble_hci_cb_set_event_mask_cp cmd;
    struct ble_hci_cb_set_event_mask2_cp cmd2;
    uint8_t version;
    struct ble_hs_hci_sup_cmd sup_cmd;
    int rc;

    version = ble_hs_hci_get_hci_version();
    sup_cmd = ble_hs_hci_get_hci_supported_cmd();

    /**
     * Enable the following events:
     *     0x0000000000000010 Disconnection Complete Event
     *     0x0000000000000080 Encryption Change Event
     *     0x0000000000000800 Read Remote Version Information Complete event
     *     0x0000000000008000 Hardware Error Event
     *     0x0000000002000000 Data Buffer Overflow Event
     *     0x0000800000000000 Encryption Key Refresh Complete Event
     *     0x2000000000000000 LE Meta-Event
     */
    cmd.event_mask = htole64(0x2000800002008890);

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                      BLE_HCI_OCF_CB_SET_EVENT_MASK),
                           &cmd, sizeof(cmd), NULL, 0);
    if (rc != 0) {
        return rc;
    }

    if ((version >= BLE_HCI_VER_BCS_4_1) && ((sup_cmd.commands[22] & 0x04) != 0)) {
        /**
         * Enable the following events:
         *     0x0000000000800000 Authenticated Payload Timeout Event
         */
        cmd2.event_mask2 = htole64(0x0000000000800000);
        rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                          BLE_HCI_OCF_CB_SET_EVENT_MASK2),
                               &cmd2, sizeof(cmd2), NULL, 0);
        if (rc != 0) {
            return rc;
        }
    }

    return 0;
}

#if MYNEWT_VAL(BLE_CHANNEL_SOUNDING)
/* Core 6.0 Vol 6, Part B, Section 4.6.33.4: the peer only starts the CS Security
 * Start procedure once the Channel Sounding (Host Support) bit is set in the
 * local FeatureSet.  The bit is set here, before any connection exists, so that
 * every application does not have to remember to do it. */
#define BLE_HS_STARTUP_HOST_FEAT_CS_BIT     (47)

static int
ble_hs_startup_set_cs_host_feat_tx(void)
{
    struct ble_hci_le_set_host_feature_cp cmd;

    cmd.bit_num = BLE_HS_STARTUP_HOST_FEAT_CS_BIT;
    cmd.bit_val = 1;

    return ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                        BLE_HCI_OCF_LE_SET_HOST_FEATURE),
                             &cmd, sizeof(cmd), NULL, 0);
}
#endif

static int
ble_hs_startup_reset_tx(void)
{
    return ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                        BLE_HCI_OCF_CB_RESET),
                             NULL, 0, NULL, 0);
}

#if MYNEWT_VAL(BLE_SHORTER_CONN_INTERVALS)
/* FeatureSet bit 73: Shorter Connection Intervals (Host Support) */
#define BLE_HS_LE_FEAT_SCI_HOST_SUPPORT     73

static int
ble_hs_startup_set_sci_host_feat(void)
{
    struct ble_hs_hci_sup_cmd sup_cmd;
    int rc;

    /*
     * Advertising SCI host support should not be a startup requirement. Prefer
     * the v2 command when the controller advertises it, but fall back to v1
     * and continue startup even if neither command succeeds.
     */
    sup_cmd = ble_hs_hci_get_hci_supported_cmd();
    if ((sup_cmd.commands[47] & 0x10) != 0) {
        struct ble_hci_le_set_host_feature_v2_cp cmd_v2;

        memset(&cmd_v2, 0, sizeof(cmd_v2));
        cmd_v2.bit_num = htole16(BLE_HS_LE_FEAT_SCI_HOST_SUPPORT);
        cmd_v2.bit_val = 1;

        rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                          BLE_HCI_OCF_LE_SET_HOST_FEATURE_V2),
                               &cmd_v2, sizeof(cmd_v2), NULL, 0);
        if (rc == 0) {
            return 0;
        }

        BLE_HS_LOG(WARN, "LE Set Host Feature v2 (SCI) rc=%d\n", rc);
    }

    if ((sup_cmd.commands[44] & 0x02) != 0) {
        struct ble_hci_le_set_host_feature_cp cmd;

        memset(&cmd, 0, sizeof(cmd));
        cmd.bit_num = BLE_HS_LE_FEAT_SCI_HOST_SUPPORT;
        cmd.bit_val = 1;

        rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_LE,
                                          BLE_HCI_OCF_LE_SET_HOST_FEATURE),
                               &cmd, sizeof(cmd), NULL, 0);
        if (rc != 0) {
            BLE_HS_LOG(WARN, "LE Set Host Feature (SCI) rc=%d\n", rc);
        }
    }

    return 0;
}
#endif

#if MYNEWT_VAL(BLE_FLUSHABLE_ACL)
/* FeatureSet bit 74: LE Flushable ACL Data */
#define BLE_HS_LE_FEAT_FLUSHABLE_ACL        74

static void
ble_hs_startup_read_flushable_acl_feat(void)
{
    struct ble_hci_le_rd_all_local_feat_rp rp;
    struct ble_hs_hci_sup_cmd sup_cmd;
    uint8_t octet;
    uint8_t mask;
    int rc;

    /*
     * PB flag 0b10 is allowed on LE-U only if the Controller supports the
     * LE Flushable ACL Data feature (Core v6.2 Vol 4 Part E, 5.4.2). The
     * feature is in page 1 of the FeatureSet, so it is read with
     * HCI_LE_Read_All_Local_Supported_Features. Without that command,
     * flushable ACL data is treated as not supported.
     */
    ble_hs_hci_set_acl_flushable_supported(0);

    sup_cmd = ble_hs_hci_get_hci_supported_cmd();
    if ((sup_cmd.commands[47] & 0x04) == 0) {
        return;
    }

    rc = ble_hs_hci_rd_all_local_supp_features(&rp.status, &rp.max_page,
                                               rp.le_features);
    if (rc != 0) {
        BLE_HS_LOG(WARN, "LE Read All Local Supported Features rc=%d\n", rc);
        return;
    }

    octet = BLE_HS_LE_FEAT_FLUSHABLE_ACL / 8;
    mask = 1 << (BLE_HS_LE_FEAT_FLUSHABLE_ACL % 8);

    if ((rp.le_features[octet] & mask) != 0) {
        ble_hs_hci_set_acl_flushable_supported(1);
    }
}
#endif

int
ble_hs_startup_go(void)
{
    int rc;

    rc = ble_hs_startup_reset_tx();
    if (rc != 0) {
        return rc;
    }

    rc = ble_hs_startup_read_local_ver_tx();
    if (rc != 0) {
        return rc;
    }

    /* Read local supported commands. */
    rc = ble_hs_startup_read_sup_cmd_tx();
    if (rc != 0) {
        return rc;
    }

    /* we need to check this only if using external controller */
#if !MYNEWT_VAL(BLE_CONTROLLER)
    if (ble_hs_hci_get_hci_version() < BLE_HCI_VER_BCS_4_0) {
        BLE_HS_LOG(ERROR, "Required controller version is 4.0 (6)\n");
        return BLE_HS_ECONTROLLER;
    }

    rc = ble_hs_startup_read_sup_f_tx();
    if (rc != 0) {
        return rc;
    }
#endif

    rc = ble_hs_startup_set_evmask_tx();
    if (rc != 0) {
        return rc;
    }

    rc = ble_hs_startup_le_set_evmask_tx();
    if (rc != 0) {
        return rc;
    }

#if MYNEWT_VAL(BLE_ROLE_CENTRAL) || MYNEWT_VAL(BLE_ROLE_PERIPHERAL)
    rc = ble_hs_startup_read_buf_sz();
    if (rc != 0) {
        return rc;
    }
#endif

    rc = ble_hs_startup_le_read_sup_f_tx();
    if (rc != 0) {
        return rc;
    }

#if MYNEWT_VAL(BLE_SHORTER_CONN_INTERVALS)
    /* Advertise SCI Host Support to the Controller when supported
     * (FeatureSet bit 73). Flushable ACL (bit 74) is not Host Controlled.
     */
    rc = ble_hs_startup_set_sci_host_feat();
    if (rc != 0) {
        return rc;
    }
#endif

#if MYNEWT_VAL(BLE_FLUSHABLE_ACL)
    ble_hs_startup_read_flushable_acl_feat();
#endif

    rc = ble_hs_startup_read_bd_addr();
    if (rc != 0) {
        return rc;
    }

#if MYNEWT_VAL(BLE_HS_PVCY) && NIMBLE_BLE_SM
    struct ble_store_gen_key gen_key;
    int key_rc;

    if (ble_hs_cfg.store_gen_key_cb) {
        memset(&gen_key, 0, sizeof(gen_key));
        key_rc = ble_hs_cfg.store_gen_key_cb(BLE_STORE_GEN_KEY_IRK, &gen_key,
                                         BLE_HS_CONN_HANDLE_NONE);
        if (key_rc == 0) {
            rc = ble_hs_pvcy_set_our_irk(gen_key.irk);
            if (rc != 0) {
                BLE_HS_LOG(WARN, "ble_hs_pvcy_set_our_irk (stored) rc=%d\n", rc);
                return rc;
            }
        }
    } else {
        key_rc = -1;
    }

    if (key_rc != 0) {
        ble_hs_pvcy_set_default_irk();

        rc = ble_hs_pvcy_set_our_irk(NULL);
        if (rc != 0) {
            BLE_HS_LOG(WARN, "ble_hs_pvcy_set_our_irk (default) rc=%d\n", rc);
            return rc;
        }
    }
#elif MYNEWT_VAL(BLE_HS_PVCY)
    /* SM disabled: no bond store or AES for IRK/RPA; skip privacy init. */
#else
    if (ble_hs_cfg.store_gen_key_cb) {
        struct ble_store_gen_key gen_key;

        memset(&gen_key, 0, sizeof(gen_key));
        (void)ble_hs_cfg.store_gen_key_cb(BLE_STORE_GEN_KEY_IRK, &gen_key,
                                          BLE_HS_CONN_HANDLE_NONE);
    }
#endif

#if MYNEWT_VAL(BLE_CHANNEL_SOUNDING)
    /* Non-fatal on purpose: a controller that predates Channel Sounding
     * rejects the bit, and the rest of the host is perfectly usable without
     * it.  Only CS itself needs it. */
    rc = ble_hs_startup_set_cs_host_feat_tx();
    if (rc != 0) {
        BLE_HS_LOG(WARN, "Failed to set CS host support feature bit rc=%d\n",
                   rc);
    }
#endif

    /* If flow control is enabled, configure the controller to use it.
     * Ignore return code (flow control failure is non-fatal).
     */
    ble_hs_flow_startup();

    return 0;
}
