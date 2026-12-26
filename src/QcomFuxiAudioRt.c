/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure-kernel SM8550 (fuxi) AudioReach / GPR / VCPM audio runtime implementation.
 */
#include "QcomFuxiAudioRt.h"

/* Freestanding shift-and-subtract 128-bit unsigned division (no compiler-rt recursion). */
qcom_u128 qcom_fuxi_udivti3(qcom_u128 n, qcom_u128 d) {
    if (d == 0u) return 0u;
    if ((n >> 64) == 0u && (d >> 64) == 0u) {
        return (qcom_u128)((uint64_t)n / (uint64_t)d);
    }
    qcom_u128 q = 0u;
    qcom_u128 r = 0u;
    for (int i = 127; i >= 0; --i) {
        r = (r << 1) | ((n >> i) & 1u);
        if (r >= d) {
            r -= d;
            q |= ((qcom_u128)1u) << i;
        }
    }
    return q;
}

#ifdef QCOM_FUXI_PROVIDE_UDIVTI3
qcom_u128 __udivti3(qcom_u128 n, qcom_u128 d);
qcom_u128 __udivti3(qcom_u128 n, qcom_u128 d) {
    return qcom_fuxi_udivti3(n, d);
}
#endif

/* ---- Freestanding lock-protected cross-thread command queue helpers ---- */
static void cmd_lock(QcomFuxiAudioRt *rt) {
    if (rt->transport.queue_lock) {
        rt->transport.queue_lock(rt->transport_ctx);
        return;
    }
    while (__atomic_exchange_n(&rt->cmd_spinlock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        while (__atomic_load_n(&rt->cmd_spinlock, __ATOMIC_RELAXED) != 0u) {
#if defined(__aarch64__)
            __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
            __asm__ volatile("pause" ::: "memory");
#endif
        }
    }
}

static void cmd_unlock(QcomFuxiAudioRt *rt) {
    if (rt->transport.queue_unlock) {
        rt->transport.queue_unlock(rt->transport_ctx);
        return;
    }
    __atomic_store_n(&rt->cmd_spinlock, 0u, __ATOMIC_RELEASE);
}

static void sync_atomic_mirrors(QcomFuxiAudioRt *rt) {
    __atomic_store_n(&rt->atomic_voice_phase, (uint32_t)rt->voice_phase, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->atomic_voice_route, (uint32_t)rt->voice_route, __ATOMIC_RELEASE);
    __atomic_store_n(&rt->atomic_mic_muted, rt->voice_mic_muted ? 1u : 0u, __ATOMIC_RELEASE);
}

static int enqueue_cmd(QcomFuxiAudioRt *rt, const QcomFuxiAudioCmd *cmd) {
    if (!rt || !cmd) return QCOM_FUXI_ERR_INVALID;
    cmd_lock(rt);
    if (rt->cmd_count >= QCOM_FUXI_CMD_QUEUE_CAP) {
        rt->cmd_dropped++;
        cmd_unlock(rt);
        return QCOM_FUXI_ERR_QUEUE_FULL;
    }
    const uint32_t tail = (rt->cmd_head + rt->cmd_count) % QCOM_FUXI_CMD_QUEUE_CAP;
    rt->cmd_ring[tail] = *cmd;
    rt->cmd_count++;
    cmd_unlock(rt);

    if (rt->transport.wake) {
        rt->transport.wake(rt->transport_ctx);
    }
    return 0;
}

/* ---- Minimal little-endian GPR packet writer (24-byte GPR header + APM payload) ---- */
typedef struct {
    uint8_t *buf;
    uint32_t len;
    uint32_t cap;
    bool overflow;
} GprWriter;

static void w_put32(GprWriter *w, uint32_t v) {
    if (w->len + 4u > w->cap) {
        w->overflow = true;
        return;
    }
    w->buf[w->len + 0u] = (uint8_t)(v & 0xFFu);
    w->buf[w->len + 1u] = (uint8_t)((v >> 8) & 0xFFu);
    w->buf[w->len + 2u] = (uint8_t)((v >> 16) & 0xFFu);
    w->buf[w->len + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    w->len += 4u;
}

static void w_patch32(GprWriter *w, uint32_t off, uint32_t v) {
    if (off + 4u <= w->len) {
        w->buf[off + 0u] = (uint8_t)(v & 0xFFu);
        w->buf[off + 1u] = (uint8_t)((v >> 8) & 0xFFu);
        w->buf[off + 2u] = (uint8_t)((v >> 16) & 0xFFu);
        w->buf[off + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    }
}

static void w_begin(GprWriter *w, uint8_t *out, uint32_t cap,
                    uint32_t src_port, uint32_t dst_port,
                    uint32_t token, uint32_t opcode) {
    w->buf = out;
    w->len = 0u;
    w->cap = (cap < QCOM_GPR_MAX_PACKET) ? cap : QCOM_GPR_MAX_PACKET;
    w->overflow = (!out || cap < QCOM_GPR_HEADER_BYTES);
    if (w->overflow) return;
    w_put32(w, 0u);
    w_put32(w, QCOM_GPR_DOMAIN_ADSP | (QCOM_GPR_DOMAIN_APPS << 8));
    w_put32(w, src_port);
    w_put32(w, dst_port);
    w_put32(w, token);
    w_put32(w, opcode);
}

static uint32_t w_finish(GprWriter *w) {
    if (w->overflow) return 0u;
    w_patch32(w, 0u, (0u & 0xFu) | ((QCOM_GPR_HEADER_BYTES / 4u) << 4) | (w->len << 8));
    return w->len;
}

static void w_apm_cmd_hdr(GprWriter *w, uint32_t payload_bytes) {
    w_put32(w, 0u); /* mem_map_handle = 0 (in-band) */
    w_put32(w, 0u); /* payload_address_lsw */
    w_put32(w, 0u); /* payload_address_msw */
    w_put32(w, payload_bytes);
}

static void w_apm_param_hdr(GprWriter *w, uint32_t iid, uint32_t pid, uint32_t param_size) {
    w_put32(w, iid);
    w_put32(w, pid);
    w_put32(w, param_size);
    w_put32(w, 0u); /* error_code */
}

uint32_t qcom_ar_build_graph_cmd(uint8_t *out, uint32_t cap, uint32_t src_port,
                                 uint32_t token, uint32_t opcode, uint32_t sg_id) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, opcode);
    /* APM command payload = 16-byte param hdr + 8-byte sg_list ({count=1, sg_id}) = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_APM_IID, QCOM_AR_PID_SG_LIST, 8u);
    w_put32(&w, 1u);
    w_put32(&w, sg_id);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_vsid_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                     uint32_t token, uint32_t vsid) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* 16-byte param hdr + 4-byte vsid + 4-byte 8B alignment pad = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_VSID, 4u);
    w_put32(&w, vsid);
    w_put32(&w, 0u);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_tx_channels_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                            uint32_t token, uint32_t vsid, uint32_t tx_channels) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* 16-byte param hdr + 8-byte body ({vsid, num_channels}) = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_VOICE_TX_CH, 8u);
    w_put32(&w, vsid);
    w_put32(&w, tx_channels ? tx_channels : 1u);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_cal_keys_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                         uint32_t token, uint32_t vsid, uint32_t volume_level) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* Match PAL SessionAlsaVoice::payloadCalKeys: only the three AP-side calibration keys
     * (vocoder class / sampling rate / network come from the modem side). */
    w_apm_cmd_hdr(&w, 48u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_CAL_KEYS, 32u);
    w_put32(&w, vsid);
    w_put32(&w, 3u);
    w_put32(&w, QCOM_VCPM_CAL_KEY_VOLUME_LEVEL);
    w_put32(&w, volume_level > 5u ? 5u : volume_level);
    w_put32(&w, QCOM_VCPM_CAL_KEY_VOL_BOOST);
    w_put32(&w, 0u);
    w_put32(&w, QCOM_VCPM_CAL_KEY_BWE);
    w_put32(&w, 0u);
    return w_finish(&w);
}

uint32_t qcom_ar_build_tdm_intf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                    uint32_t token, uint32_t sink_iid, uint32_t slot_mask) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* Exact 28-byte TDM-LPAIF-RX-SECONDARY config from Tutu_acdb_cal.acdb + 4-byte 8B pad = 48 bytes */
    w_apm_cmd_hdr(&w, 48u);
    w_apm_param_hdr(&w, sink_iid, QCOM_AR_PID_PCM_TDM_INTF_CFG, 28u);
    w_put32(&w, QCOM_TUTU_LPAIF_PRIMARY);
    w_put32(&w, QCOM_TUTU_TDM_INTF_SECONDARY);
    w_put32(&w, QCOM_TUTU_TDM_SYNC_MODE_SRC);
    w_put32(&w, slot_mask ? slot_mask : QCOM_TUTU_TDM_SLOT_MASK_HANDSET);
    w_put32(&w, QCOM_TUTU_TDM_SLOTS_AND_WIDTH);
    w_put32(&w, QCOM_TUTU_TDM_CTRL_DATA_OE);
    w_put32(&w, QCOM_TUTU_TDM_SYNC_DATA_DELAY);
    w_put32(&w, 0u); /* 8-byte alignment pad */
    return w_finish(&w);
}

uint32_t qcom_ar_build_codec_dma_intf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                          uint32_t token, uint32_t src_iid, uint32_t channel_mask) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* Exact 12-byte CODEC_DMA-LPAIF_RXTX-TX-3 config from Tutu_acdb_cal.acdb + 4-byte 8B pad = 32 bytes */
    w_apm_cmd_hdr(&w, 32u);
    w_apm_param_hdr(&w, src_iid, QCOM_AR_PID_CODEC_DMA_INTF_CFG, 12u);
    w_put32(&w, QCOM_TUTU_LPAIF_RXTX);
    w_put32(&w, QCOM_TUTU_CODEC_DMA_TX3);
    w_put32(&w, channel_mask ? channel_mask : QCOM_TUTU_CODEC_DMA_MASK_VOICE);
    w_put32(&w, 0u); /* 8-byte alignment pad */
    return w_finish(&w);
}

uint32_t qcom_ar_build_hw_ep_mf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                    uint32_t token, uint32_t hw_ep_iid,
                                    uint32_t sample_rate, uint32_t bit_width,
                                    uint32_t channels, uint32_t data_format) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* APM cmd payload = 16-byte param hdr + 12-byte param_id_hw_ep_mf_t + 4-byte 8B pad = 32 bytes.
     * Stock GSL/PAL re-programs HW_EP_MF_CFG per call/route (the ACDB non-persist cal value is only
     * the pre-call default and disagrees with the route's real layout: RX TDM 1ch vs 2ch, TX 2ch vs 1ch). */
    w_apm_cmd_hdr(&w, 32u);
    w_apm_param_hdr(&w, hw_ep_iid, QCOM_AR_PID_HW_EP_MF, 12u);
    w_put32(&w, sample_rate);
    w_put32(&w, (bit_width & 0xFFFFu) | ((channels & 0xFFFFu) << 16));
    w_put32(&w, data_format);
    w_put32(&w, 0u); /* 8-byte alignment pad */
    return w_finish(&w);
}

uint32_t qcom_ar_build_mfc_output_fmt_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                          uint32_t token, uint32_t mfc_iid,
                                          uint32_t sample_rate, uint32_t bit_width,
                                          uint32_t channels) {
    GprWriter w;
    const uint32_t ch = channels >= 2u ? 2u : 1u;
    const uint32_t body = 8u + 2u * ch; /* struct param_id_mfc_output_media_fmt_t + channel map */
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* APM cmd payload = 16-byte param hdr + 8-byte aligned body (10/12 bytes -> 16 bytes). */
    w_apm_cmd_hdr(&w, 16u + 16u);
    w_apm_param_hdr(&w, mfc_iid, QCOM_AR_PID_MFC_OUTPUT_MEDIA_FMT, body);
    w_put32(&w, sample_rate);
    w_put32(&w, (bit_width & 0xFFFFu) | ((ch & 0xFFFFu) << 16));
    /* PCM_CHANNEL_L=1, PCM_CHANNEL_R=2, PCM_CHANNEL_C=3 (media_fmt_api_basic.h). */
    w_put32(&w, ch == 2u ? (1u | (2u << 16)) : 3u);
    w_put32(&w, 0u); /* zero-pad channel map / payload to 8-byte alignment */
    return w_finish(&w);
}

static int send_pkt(QcomFuxiAudioRt *rt, const uint8_t *pkt, uint32_t len) {
    if (!len) return QCOM_FUXI_ERR_INVALID;
    if (!rt->transport.gpr_send) return 0;
    return rt->transport.gpr_send(rt->transport_ctx, pkt, len);
}

static int send_graph_cmd(QcomFuxiAudioRt *rt, uint32_t opcode, uint32_t sg_id) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_graph_cmd(pkt, sizeof(pkt), rt->gpr_src_port,
                                                 ++rt->gpr_token, opcode, sg_id);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_vsid(QcomFuxiAudioRt *rt, uint32_t vsid) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_vsid_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                     ++rt->gpr_token, vsid);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_tx_channels(QcomFuxiAudioRt *rt, uint32_t vsid, uint32_t tx_channels) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_tx_channels_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                            ++rt->gpr_token, vsid, tx_channels);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_cal_keys(QcomFuxiAudioRt *rt, uint32_t vsid, uint32_t volume_level) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_cal_keys_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                         ++rt->gpr_token, vsid, volume_level);
    return send_pkt(rt, pkt, len);
}

/* Complete Tutu ACDB v2 voice-call graph subgraph ID lists (matching the
 * graph payloads in package/FuxiVoiceGraphData.h and GSL graph management). */
static const uint32_t kRxHandsetGraphSgs[] = {
    0xB000016Au, 0xB0000045u, 0xB00001D9u, 0xB0000041u, 0xB0000040u,
};
static const uint32_t kRxSpeakerGraphSgs[] = {
    0xB0000002u, 0xB0000043u, 0xB0000042u, 0xB0000041u, 0xB0000040u,
};
static const uint32_t kTxHandsetGraphSgs[] = {
    0xB000003Fu, 0xB00000B1u, 0xB0000039u,
};
static const uint32_t kTxSpeakerGraphSgs[] = {
    0xB000003Fu, 0xB00000AFu, 0xB0000003u,
};

static uint32_t voice_graph_sel(QcomVoiceRoute route, bool tx) {
    if (tx) return route == QCOM_VOICE_ROUTE_SPEAKERPHONE
                      ? (uint32_t)QCOM_FUXI_GRAPH_TX_SPEAKER
                      : (uint32_t)QCOM_FUXI_GRAPH_TX_HANDSET;
    return route == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? (uint32_t)QCOM_FUXI_GRAPH_RX_SPEAKER
               : (uint32_t)QCOM_FUXI_GRAPH_RX_HANDSET;
}

static const uint32_t *voice_graph_sgs(QcomVoiceRoute route, bool tx, uint32_t *out_count) {
    if (tx) {
        if (route == QCOM_VOICE_ROUTE_SPEAKERPHONE) {
            *out_count = (uint32_t)(sizeof(kTxSpeakerGraphSgs) / sizeof(kTxSpeakerGraphSgs[0]));
            return kTxSpeakerGraphSgs;
        }
        *out_count = (uint32_t)(sizeof(kTxHandsetGraphSgs) / sizeof(kTxHandsetGraphSgs[0]));
        return kTxHandsetGraphSgs;
    }
    if (route == QCOM_VOICE_ROUTE_SPEAKERPHONE) {
        *out_count = (uint32_t)(sizeof(kRxSpeakerGraphSgs) / sizeof(kRxSpeakerGraphSgs[0]));
        return kRxSpeakerGraphSgs;
    }
    *out_count = (uint32_t)(sizeof(kRxHandsetGraphSgs) / sizeof(kRxHandsetGraphSgs[0]));
    return kRxHandsetGraphSgs;
}

static uint32_t build_graph_list_cmd(uint8_t *out, uint32_t cap, uint32_t src_port,
                                     uint32_t token, uint32_t opcode,
                                     const uint32_t *sg_ids, uint32_t count) {
    if (!out || !sg_ids || !count || count > 15u) return 0u;
    GprWriter w;
    const uint32_t body = 4u + 4u * count;
    const uint32_t aligned = (body + 7u) & ~7u;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, opcode);
    w_apm_cmd_hdr(&w, 16u + aligned);
    w_apm_param_hdr(&w, QCOM_AR_APM_IID, QCOM_AR_PID_SG_LIST, body);
    w_put32(&w, count);
    for (uint32_t i = 0u; i < count; ++i) w_put32(&w, sg_ids[i]);
    while (w.len < QCOM_GPR_HEADER_BYTES + 16u + 16u + aligned) w_put32(&w, 0u);
    return w_finish(&w);
}

static int send_graph_list_cmd(QcomFuxiAudioRt *rt, uint32_t opcode,
                               QcomVoiceRoute route, bool tx) {
    uint8_t pkt[128];
    uint32_t count = 0u;
    const uint32_t *sg_ids = voice_graph_sgs(route, tx, &count);
    const uint32_t len = build_graph_list_cmd(pkt, sizeof(pkt), rt->gpr_src_port,
                                              ++rt->gpr_token, opcode, sg_ids, count);
    return len ? send_pkt(rt, pkt, len) : QCOM_FUXI_ERR_INVALID;
}

typedef enum {
    VOICE_GRAPH_CMD_OPEN = 0,
    VOICE_GRAPH_CMD_CAL = 1,
    VOICE_GRAPH_CMD_CLOSE = 2,
} VoiceGraphCmd;

static int send_voice_graph_cmd(QcomFuxiAudioRt *rt, VoiceGraphCmd cmd,
                                QcomVoiceRoute route, bool tx) {
    const uint32_t graph = voice_graph_sel(route, tx);
    if (!rt->transport.voice_graph_open || !rt->transport.voice_graph_cal ||
        !rt->transport.voice_graph_close) {
        return QCOM_FUXI_ERR_INVALID;
    }
    const uint32_t token = ++rt->gpr_token;
    if (cmd == VOICE_GRAPH_CMD_OPEN)
        return rt->transport.voice_graph_open(rt->transport_ctx, token, graph);
    if (cmd == VOICE_GRAPH_CMD_CAL)
        return rt->transport.voice_graph_cal(rt->transport_ctx, token, graph);
    return rt->transport.voice_graph_close(rt->transport_ctx, token, graph);
}

static int send_voice_graph_persist(QcomFuxiAudioRt *rt, QcomVoiceRoute route,
                                    bool tx, uint32_t index) {
    if (!rt->transport.voice_graph_persist) return QCOM_FUXI_ERR_INVALID;
    return rt->transport.voice_graph_persist(rt->transport_ctx, ++rt->gpr_token,
                                             voice_graph_sel(route, tx), index);
}

static int send_voice_graph_persist_all(QcomFuxiAudioRt *rt, QcomVoiceRoute route, bool tx) {
    for (uint32_t i = 0u; i < QCOM_FUXI_VOICE_PERSIST_CAL_BLOBS; ++i) {
        const int rc = send_voice_graph_persist(rt, route, tx, i);
        if (rc != 0) return rc;
    }
    return 0;
}

static int send_tdm_intf_cfg(QcomFuxiAudioRt *rt, uint32_t sink_iid, uint32_t slot_mask) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_tdm_intf_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                    ++rt->gpr_token, sink_iid, slot_mask);
    return send_pkt(rt, pkt, len);
}

static int send_codec_dma_intf_cfg(QcomFuxiAudioRt *rt, uint32_t src_iid, uint32_t channel_mask) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_codec_dma_intf_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                          ++rt->gpr_token, src_iid, channel_mask);
    return send_pkt(rt, pkt, len);
}

static int send_hw_ep_mf_cfg(QcomFuxiAudioRt *rt, uint32_t hw_ep_iid, uint32_t sample_rate,
                             uint32_t bit_width, uint32_t channels, uint32_t data_format) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_hw_ep_mf_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                    ++rt->gpr_token, hw_ep_iid, sample_rate,
                                                    bit_width, channels, data_format);
    return send_pkt(rt, pkt, len);
}

/* Stock PAL voice start (ConfigSessionAlsaVoice voicePluginConfigSetConfigStart ->
 * build_rx_mfc_payload) programs the RX MFCs' output media format (48 kHz / 24-bit /
 * 1ch handset or 2ch speakerphone) for both the PER_STREAM_PER_DEVICE_MFC and the
 * TAG_DEVICE_PP_MFC modules; the ACDB default calibration leaves them unconfigured. */
static int send_mfc_output_fmt(QcomFuxiAudioRt *rt, uint32_t mfc_iid, uint32_t channels) {
    uint8_t pkt[96];
    const uint32_t len = qcom_ar_build_mfc_output_fmt_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                          ++rt->gpr_token, mfc_iid, 48000u, 24u,
                                                          channels);
    return send_pkt(rt, pkt, len);
}

static int set_mic_hw(QcomFuxiAudioRt *rt, bool enable, uint32_t mask) {
    const uint32_t target_mask = enable ? (mask ? mask : QCOM_FUXI_MIC_MASK_AMIC1) : 0u;
    if (rt->mic_hw_enabled == enable && rt->active_mic_mask == target_mask) {
        return 0;
    }
    if (rt->transport.mic_set_path) {
        const int rc = rt->transport.mic_set_path(rt->transport_ctx, enable, target_mask);
        if (rc != 0) return rc;
    }
    rt->mic_hw_enabled = enable;
    rt->active_mic_mask = target_mask;
    if (enable) {
        rt->mic_enable_count++;
    } else {
        rt->mic_disable_count++;
    }
    return 0;
}

static QcomCs35l41Route cs35_route_for_voice(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_CS35L41_ROUTE_SPEAKERPHONE
               : QCOM_CS35L41_ROUTE_EARPIECE_HANDSET;
}

static uint32_t mic_mask_for_voice_route(QcomVoiceRoute r) {
    /* Live XML VOICE_CALL uses dual-mic endfire capture on both routes
     * (handset-dmic-endfire / speaker-dmic-endfire, 2ch 16-bit). */
    (void)r;
    return QCOM_FUXI_MIC_MASK_ENDFIRE;
}

static uint32_t tx_channels_for_voice_route(QcomVoiceRoute r) {
    /* Stock PAL always programs 2 TX channels (VCPM TX_DEV_PP_CHANNEL_INFO=2). */
    (void)r;
    return QCOM_TUTU_VOICE_MIC_CHANNELS;
}

static uint32_t tdm_slot_mask_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_TDM_SLOT_MASK_SPEAKER
               : QCOM_TUTU_TDM_SLOT_MASK_HANDSET;
}

static uint32_t codec_dma_mask_for_voice_route(QcomVoiceRoute r) {
    /* Stock PAL programs CODEC_DMA active_channels_mask=0x0A on both handset and speaker. */
    (void)r;
    return QCOM_TUTU_CODEC_DMA_MASK_VOICE;
}

static uint32_t rx_dev_sg_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_SG_VOICE_RX_DEV_SPEAKER
               : QCOM_TUTU_SG_VOICE_RX_DEV_HANDSET;
}

static uint32_t rx_sink_iid_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_IID_TDM_SINK_SPEAKER
               : QCOM_TUTU_IID_TDM_SINK_HANDSET;
}

static uint32_t tx_dev_sg_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_SG_VOICE_TX_DEV_SPEAKER
               : QCOM_TUTU_SG_VOICE_TX_DEV_HANDSET;
}

static uint32_t tx_src_iid_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_IID_MIC_DMA_SPEAKER
               : QCOM_TUTU_IID_MIC_DMA_HANDSET;
}

static uint32_t rx_stream_mfc_iid_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_IID_RX_MFC_SPEAKER
               : QCOM_TUTU_IID_RX_MFC_HANDSET;
}

static uint32_t rx_dev_mfc_iid_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_TUTU_IID_RX_DEV_MFC_SPEAKER
               : QCOM_TUTU_IID_RX_DEV_MFC_HANDSET;
}

static uint32_t rx_output_channels_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE ? 2u : 1u;
}

static int ensure_amp_dai_mode(QcomFuxiAudioRt *rt, QcomCs35l41DaiMode mode) {
    if (!rt->amps || !rt->amps->initialized) return 0;
    if (rt->amps->dai_mode == mode) return 0;
    return qcom_cs35l41_set_dai_mode(rt->amps, mode);
}

static int sync_normal_pcm_route(QcomFuxiAudioRt *rt) {
    if (rt->voice_phase != VOICE_PHASE_IDLE) {
        /* Cellular voice call owns physical amp & mic routing while active. */
        return 0;
    }

    const bool want_rcv = (rt->active_ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u;
    const bool want_spk = (rt->active_ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u;
    const bool want_out = want_rcv || want_spk;
    const bool want_mic = (rt->active_ep_mask & QCOM_FUXI_EP_MIC) != 0u;

    int rc = 0;
    if (want_out) {
        const QcomCs35l41Route hw_route =
            want_rcv ? QCOM_CS35L41_ROUTE_EARPIECE_HANDSET : QCOM_CS35L41_ROUTE_SPEAKER_STEREO;
        rc = ensure_amp_dai_mode(rt, QCOM_CS35L41_DAI_I2S_16BIT_48K);
        if (rc != 0) return rc;
        if (!rt->external_pcm_graphs && !rt->pcm_play_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_open = true;
        }
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, hw_route);
            if (rc != 0) return rc;
        }
        if (!rt->external_pcm_graphs && !rt->pcm_play_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_started = true;
        }
    } else if (!rt->external_pcm_graphs && rt->pcm_play_started) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_PLAY);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_SPEAKER);
        if (rc != 0) return rc;
        rt->pcm_play_started = false;
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, QCOM_CS35L41_ROUTE_OFF);
            if (rc != 0) return rc;
        }
    }

    if (want_mic) {
        rc = set_mic_hw(rt, true, QCOM_FUXI_MIC_MASK_AMIC1);
        if (rc != 0) return rc;
        if (!rt->external_pcm_graphs && !rt->pcm_cap_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rt->pcm_cap_open = true;
        }
        if (!rt->external_pcm_graphs && !rt->pcm_cap_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rt->pcm_cap_started = true;
        }
    } else {
        if (!rt->external_pcm_graphs && rt->pcm_cap_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rt->pcm_cap_started = false;
        }
        rc = set_mic_hw(rt, false, 0u);
        if (rc != 0) return rc;
    }

    return 0;
}

static int teardown_voice_graphs(QcomFuxiAudioRt *rt) {
    int rc = 0;
    const QcomVoiceRoute tx_route = rt->voice_tx_open
        ? (QcomVoiceRoute)rt->voice_tx_route : rt->voice_route;
    const QcomVoiceRoute rx_route = rt->voice_rx_open
        ? (QcomVoiceRoute)rt->voice_rx_route : rt->voice_route;

    if (rt->voice_tx_started) {
        const int r = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_STOP, tx_route, true);
        if (r != 0 && rc == 0) rc = r;
        rt->voice_tx_started = false;
    }
    if (rt->voice_rx_started) {
        const int r = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_STOP, rx_route, false);
        if (r != 0 && rc == 0) rc = r;
        rt->voice_rx_started = false;
    }
    if (rt->voice_tx_open) {
        const int r = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_CLOSE, tx_route, true);
        if (r != 0 && rc == 0) rc = r;
        rt->voice_tx_open = false;
        rt->voice_tx_dev_sg = 0u;
        rt->voice_tx_src_iid = 0u;
        rt->voice_tx_route = 0u;
    }
    if (rt->voice_rx_open) {
        const int r = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_CLOSE, rx_route, false);
        if (r != 0 && rc == 0) rc = r;
        rt->voice_rx_open = false;
        rt->voice_rx_dev_sg = 0u;
        rt->voice_rx_sink_iid = 0u;
        rt->voice_rx_route = 0u;
    }
    const int r = set_mic_hw(rt, false, 0u);
    if (r != 0 && rc == 0) rc = r;
    return rc;
}

int qcom_fuxi_audio_rt_init(QcomFuxiAudioRt *rt, QcomCs35l41Controller *amps,
                            const QcomFuxiAudioTransportOps *transport, void *transport_ctx,
                            uint32_t gpr_src_port) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    if (transport && ((transport->queue_lock != NULL) != (transport->queue_unlock != NULL))) {
        return QCOM_FUXI_ERR_INVALID;
    }
    for (size_t i = 0; i < sizeof(*rt); ++i) ((uint8_t *)rt)[i] = 0u;
    rt->amps = amps;
    if (transport) rt->transport = *transport;
    rt->transport_ctx = transport_ctx;
    rt->gpr_src_port = gpr_src_port ? gpr_src_port : 0x2001u;
    rt->voice_sink_mode = QCOM_FUXI_VOICE_SINK_TDM;
    rt->voice_phase = VOICE_PHASE_IDLE;
    rt->voice_route = QCOM_VOICE_ROUTE_HANDSET;
    rt->voice_vsid = QCOM_VOICE_VSID_SIM1;
    qcom_voice_ringback_reset(&rt->ringback);
    sync_atomic_mirrors(rt);
    return 0;
}

int qcom_fuxi_audio_rt_set_voice_sink_mode(QcomFuxiAudioRt *rt, QcomFuxiVoiceSinkMode mode) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    if (mode != QCOM_FUXI_VOICE_SINK_TDM && mode != QCOM_FUXI_VOICE_SINK_MI2S) {
        return QCOM_FUXI_ERR_INVALID;
    }
    rt->voice_sink_mode = mode;
    return 0;
}

int qcom_fuxi_audio_rt_set_external_pcm_graphs(QcomFuxiAudioRt *rt, bool external) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    rt->external_pcm_graphs = external;
    return 0;
}

/* ---- Thread-safe producer APIs (queue commands for audio worker thread) ---- */
int qcom_fuxi_audio_post_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running) {
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_ENDPOINT_ACTIVE,
        .flag = running ? 1u : 0u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = ep_mask,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                     uint32_t sim_slot, QcomVoiceRoute route) {
    if (sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    if (route != QCOM_VOICE_ROUTE_HANDSET && route != QCOM_VOICE_ROUTE_SPEAKERPHONE) {
        return QCOM_FUXI_ERR_INVALID;
    }
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_PHASE,
        .flag = 0u,
        .phase = (uint8_t)phase,
        .route = (uint8_t)route,
        .u32_arg = sim_slot,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_local_ringback(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active) {
    if (sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_LOCAL_RINGBACK,
        .flag = active ? 1u : 0u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = sim_slot,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_early_media(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active) {
    if (sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_EARLY_MEDIA,
        .flag = active ? 1u : 0u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = sim_slot,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_call_grant(QcomFuxiAudioRt *rt, uint32_t sim_slot) {
    if (sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_CALL_GRANT,
        .flag = 1u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = sim_slot,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_call_end(QcomFuxiAudioRt *rt) {
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_CALL_END,
        .flag = 0u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = 0u,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route) {
    if (route != QCOM_VOICE_ROUTE_HANDSET && route != QCOM_VOICE_ROUTE_SPEAKERPHONE) {
        return QCOM_FUXI_ERR_INVALID;
    }
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_ROUTE,
        .flag = 0u,
        .phase = 0u,
        .route = (uint8_t)route,
        .u32_arg = 0u,
    };
    return enqueue_cmd(rt, &cmd);
}

int qcom_fuxi_audio_post_voice_mic_mute(QcomFuxiAudioRt *rt, bool muted) {
    const QcomFuxiAudioCmd cmd = {
        .kind = (uint8_t)QCOM_FUXI_CMD_VOICE_MIC_MUTE,
        .flag = muted ? 1u : 0u,
        .phase = 0u,
        .route = 0u,
        .u32_arg = 0u,
    };
    return enqueue_cmd(rt, &cmd);
}

uint32_t qcom_fuxi_audio_pending_commands(QcomFuxiAudioRt *rt) {
    if (!rt) return 0u;
    cmd_lock(rt);
    const uint32_t n = rt->cmd_count;
    cmd_unlock(rt);
    return n;
}

/* ---- Lock-free atomic state queries ---- */
QcomVoicePhase qcom_fuxi_audio_get_voice_phase(const QcomFuxiAudioRt *rt) {
    if (!rt) return VOICE_PHASE_IDLE;
    return (QcomVoicePhase)__atomic_load_n(&rt->atomic_voice_phase, __ATOMIC_ACQUIRE);
}

QcomVoiceRoute qcom_fuxi_audio_get_voice_route(const QcomFuxiAudioRt *rt) {
    if (!rt) return QCOM_VOICE_ROUTE_HANDSET;
    return (QcomVoiceRoute)__atomic_load_n(&rt->atomic_voice_route, __ATOMIC_ACQUIRE);
}

bool qcom_fuxi_audio_get_voice_mic_muted(const QcomFuxiAudioRt *rt) {
    if (!rt) return false;
    return __atomic_load_n(&rt->atomic_mic_muted, __ATOMIC_ACQUIRE) != 0u;
}

/* ---- Single-owner audio worker thread state machine ---- */
int qcom_fuxi_audio_on_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    if (running) {
        rt->active_ep_mask |= ep_mask;
    } else {
        rt->active_ep_mask &= ~ep_mask;
    }

    if (rt->voice_phase != VOICE_PHASE_IDLE) {
        /* While a cellular voice call is active, Speaker/Receiver endpoint transitions
         * drive live handset <-> speakerphone route switching without dropping the call. */
        const uint32_t out_changed = ep_mask & (QCOM_FUXI_EP_SPEAKER | QCOM_FUXI_EP_RECEIVER);
        if (out_changed != 0u) {
            const bool want_rcv = (rt->active_ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u;
            const bool want_spk = (rt->active_ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u;
            if (running && (ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u) {
                return qcom_fuxi_audio_voice_set_route(rt, QCOM_VOICE_ROUTE_HANDSET);
            }
            if (running && (ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u) {
                return qcom_fuxi_audio_voice_set_route(rt, QCOM_VOICE_ROUTE_SPEAKERPHONE);
            }
            if (!running) {
                if (want_rcv && !want_spk) {
                    return qcom_fuxi_audio_voice_set_route(rt, QCOM_VOICE_ROUTE_HANDSET);
                }
                if (want_spk && !want_rcv) {
                    return qcom_fuxi_audio_voice_set_route(rt, QCOM_VOICE_ROUTE_SPEAKERPHONE);
                }
            }
        }
        return 0;
    }

    return sync_normal_pcm_route(rt);
}

int qcom_fuxi_audio_on_local_ringback(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active) {
    if (!rt || sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    if (active) {
        /* Never downgrade an active early-media or duplex call to local ringback. */
        if (rt->voice_phase == VOICE_PHASE_EARLY_MEDIA || rt->voice_phase == VOICE_PHASE_DUPLEX) {
            return 0;
        }
        return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_LOCAL_RINGBACK, sim_slot,
                                               rt->voice_route);
    }
    /* Stale local_ringback(false) after EARLY_MEDIA/DUPLEX must never kill the call. */
    if (rt->voice_phase != VOICE_PHASE_LOCAL_RINGBACK) return 0;
    return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_IDLE, sim_slot, rt->voice_route);
}

int qcom_fuxi_audio_on_early_media(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active) {
    if (!rt || sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    if (active) {
        /* Never downgrade an already-connected duplex call on the same SIM slot. */
        if (rt->voice_phase == VOICE_PHASE_DUPLEX && rt->voice_sim_slot == sim_slot) {
            return 0;
        }
        return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_EARLY_MEDIA, sim_slot,
                                               rt->voice_route);
    }
    /* Stale early_media(false) after CALL_GRANT must never kill a duplex call. */
    if (rt->voice_phase != VOICE_PHASE_EARLY_MEDIA) return 0;
    return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_IDLE, sim_slot, rt->voice_route);
}

static QcomVoiceRoute active_voice_route(const QcomFuxiAudioRt *rt) {
    if (!rt) return QCOM_VOICE_ROUTE_HANDSET;
    const bool want_rcv = (rt->active_ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u;
    const bool want_spk = (rt->active_ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u;
    if (want_rcv && !want_spk) return QCOM_VOICE_ROUTE_HANDSET;
    if (want_spk && !want_rcv) return QCOM_VOICE_ROUTE_SPEAKERPHONE;
    return rt->voice_route;
}

int qcom_fuxi_audio_on_call_grant(QcomFuxiAudioRt *rt, uint32_t sim_slot) {
    if (!rt || sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_DUPLEX, sim_slot, active_voice_route(rt));
}

int qcom_fuxi_audio_on_call_end(QcomFuxiAudioRt *rt) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    return qcom_fuxi_audio_voice_set_phase(rt, VOICE_PHASE_IDLE, 0u, QCOM_VOICE_ROUTE_HANDSET);
}

int qcom_fuxi_audio_voice_set_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                    uint32_t sim_slot, QcomVoiceRoute route) {
    if (!rt || sim_slot > 1u) return QCOM_FUXI_ERR_INVALID;
    if (route != QCOM_VOICE_ROUTE_HANDSET && route != QCOM_VOICE_ROUTE_SPEAKERPHONE) {
        return QCOM_FUXI_ERR_INVALID;
    }

    const uint32_t vsid = qcom_fuxi_voice_vsid_for_sim(sim_slot);
    const QcomVoicePhase prev_phase = rt->voice_phase;
    const uint32_t prev_vsid = rt->voice_vsid;
    int rc = 0;
#define VOICE_PHASE_FAIL(v) do { \
        const int _voice_rc = (v); \
        if (_voice_rc != 0) { \
            if (rt->transport.pcm_quiesce) \
                (void)rt->transport.pcm_quiesce(rt->transport_ctx, true, true); \
            (void)teardown_voice_graphs(rt); \
            (void)ensure_amp_dai_mode(rt, QCOM_CS35L41_DAI_I2S_16BIT_48K); \
            rt->voice_phase = VOICE_PHASE_IDLE; \
            rt->voice_mic_muted = false; \
            qcom_voice_ringback_reset(&rt->ringback); \
            sync_atomic_mirrors(rt); \
            return _voice_rc; \
        } \
    } while (0)

    /* A VSID change or live route change while voice graphs are open must
     * cleanly stop/close the old ACDB graph before bringing up the new one. */
    const bool graphs_open = rt->voice_rx_open || rt->voice_tx_open;
    const bool route_changed =
        (rt->voice_rx_open && rt->voice_rx_route != (uint32_t)route) ||
        (rt->voice_tx_open && rt->voice_tx_route != (uint32_t)route);
    if (graphs_open && (vsid != prev_vsid ||
                        (phase != VOICE_PHASE_IDLE && route_changed))) {
        if (rt->transport.pcm_quiesce)
            (void)rt->transport.pcm_quiesce(rt->transport_ctx, true, true);
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
    }

    rt->voice_sim_slot = sim_slot;
    rt->voice_vsid = vsid;
    rt->voice_route = route;

    switch (phase) {
    case VOICE_PHASE_IDLE:
        if (graphs_open && rt->transport.pcm_quiesce)
            (void)rt->transport.pcm_quiesce(rt->transport_ctx, true, true);
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
        rt->voice_phase = VOICE_PHASE_IDLE;
        rt->voice_mic_muted = false;
        qcom_voice_ringback_reset(&rt->ringback);
        sync_atomic_mirrors(rt);
        if (rt->amps && (rt->active_ep_mask & (QCOM_FUXI_EP_SPEAKER | QCOM_FUXI_EP_RECEIVER)) == 0u) {
            rc = qcom_cs35l41_set_route(rt->amps, QCOM_CS35L41_ROUTE_OFF);
            if (rc != 0) return rc;
        }
        rc = ensure_amp_dai_mode(rt, QCOM_CS35L41_DAI_I2S_16BIT_48K);
        if (rc != 0) return rc;
        return sync_normal_pcm_route(rt);

    case VOICE_PHASE_LOCAL_RINGBACK:
        /* Local ringback plays via normal Secondary MI2S PCM path to earpiece (0x42 + GPIO 68 HIGH)
         * or speakerphone if selected, even if CoreAudio has not started Receiver IO. */
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
        if (rt->transport.pcm_quiesce) {
            rc = rt->transport.pcm_quiesce(rt->transport_ctx, false, true);
            if (rc != 0) return rc;
            rt->pcm_cap_started = false;
        } else if (!rt->external_pcm_graphs && rt->pcm_cap_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rt->pcm_cap_started = false;
        }
        if (prev_phase != VOICE_PHASE_LOCAL_RINGBACK) {
            qcom_voice_ringback_reset(&rt->ringback);
        }
        rt->voice_phase = VOICE_PHASE_LOCAL_RINGBACK;
        rt->voice_mic_muted = true;
        sync_atomic_mirrors(rt);
        rc = ensure_amp_dai_mode(rt, QCOM_CS35L41_DAI_I2S_16BIT_48K);
        if (rc != 0) return rc;
        if (!rt->external_pcm_graphs && !rt->pcm_play_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_open = true;
        }
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
            if (rc != 0) return rc;
        }
        if (!rt->external_pcm_graphs && !rt->pcm_play_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_started = true;
        }
        return 0;

    case VOICE_PHASE_EARLY_MEDIA:
    case VOICE_PHASE_DUPLEX: {
        const bool use_tdm = (rt->voice_sink_mode == QCOM_FUXI_VOICE_SINK_TDM);
        const QcomCs35l41DaiMode target_dai =
            use_tdm ? QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K : QCOM_CS35L41_DAI_I2S_16BIT_48K;

        /* Pause local PCM playback/capture before bringing up VCPM voice graphs. */
        if (rt->transport.pcm_quiesce) {
            rc = rt->transport.pcm_quiesce(rt->transport_ctx, true, true);
            VOICE_PHASE_FAIL(rc);
            rt->pcm_play_started = false;
            rt->pcm_cap_started = false;
        } else if (!rt->external_pcm_graphs) {
            if (rt->pcm_play_started) {
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_PLAY);
                VOICE_PHASE_FAIL(rc);
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_SPEAKER);
                VOICE_PHASE_FAIL(rc);
                rt->pcm_play_started = false;
            }
            if (rt->pcm_cap_started) {
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_CAPTURE);
                VOICE_PHASE_FAIL(rc);
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_MIC);
                VOICE_PHASE_FAIL(rc);
                rt->pcm_cap_started = false;
            }
        }

        /* Reprogram CS35L41 DAI format/PLL cleanly while amps are off if needed. */
        rc = ensure_amp_dai_mode(rt, target_dai);
        VOICE_PHASE_FAIL(rc);

        /* Open the complete ACDB RX graph (all 5 handset/speaker subgraphs) and
         * immediately push its non-persistent ACDB calibration payload. */
        const QcomVoiceRoute rx_route = route;
        bool rx_new = false;
        if (!rt->voice_rx_open) {
            rc = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_OPEN, rx_route, false);
            VOICE_PHASE_FAIL(rc);
            rt->voice_rx_open = true;
            rt->voice_rx_route = (uint32_t)rx_route;
            rt->voice_rx_dev_sg = rx_dev_sg_for_voice_route(rx_route);
            rt->voice_rx_sink_iid = rx_sink_iid_for_voice_route(rx_route);
            rx_new = true;
        }
        if (rx_new) {
            rc = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_CAL, rx_route, false);
            VOICE_PHASE_FAIL(rc);
            rc = send_voice_graph_persist_all(rt, rx_route, false);
            VOICE_PHASE_FAIL(rc);
        }

        const bool want_tx = (phase == VOICE_PHASE_DUPLEX);
        if (want_tx) {
            bool tx_new = false;
            if (!rt->voice_tx_open) {
                rc = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_OPEN, route, true);
                VOICE_PHASE_FAIL(rc);
                rt->voice_tx_open = true;
                rt->voice_tx_route = (uint32_t)route;
                rt->voice_tx_dev_sg = tx_dev_sg_for_voice_route(route);
                rt->voice_tx_src_iid = tx_src_iid_for_voice_route(route);
                tx_new = true;
            }
            if (tx_new) {
                rc = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_CAL, route, true);
                VOICE_PHASE_FAIL(rc);
                rc = send_voice_graph_persist_all(rt, route, true);
                VOICE_PHASE_FAIL(rc);
            }
        } else if (rt->voice_tx_open) {
            if (rt->voice_tx_started) {
                rc = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_STOP,
                                         (QcomVoiceRoute)rt->voice_tx_route, true);
                VOICE_PHASE_FAIL(rc);
                rt->voice_tx_started = false;
            }
            rc = send_voice_graph_cmd(rt, VOICE_GRAPH_CMD_CLOSE,
                                      (QcomVoiceRoute)rt->voice_tx_route, true);
            VOICE_PHASE_FAIL(rc);
            rt->voice_tx_open = false;
            rt->voice_tx_dev_sg = 0u;
            rt->voice_tx_src_iid = 0u;
            rt->voice_tx_route = 0u;
        }

        /* Bind VSID + TX channel count + calibration keys + TDM/CODEC_DMA interface cfg. */
        rc = send_vcpm_vsid(rt, vsid);
        VOICE_PHASE_FAIL(rc);
        rc = send_vcpm_tx_channels(rt, vsid, tx_channels_for_voice_route(route));
        VOICE_PHASE_FAIL(rc);
        /* PAL build_rx_mfc_payload: set output media format on both RX MFCs of this graph,
         * then the HW endpoint media format (stock GSL: 48 kHz/24-bit/1ch handset TDM sink,
         * 2ch speaker TDM sink; the ACDB non-persist cal value is only a stale default). */
        if (rx_new) {
            const uint32_t out_ch = rx_output_channels_for_voice_route(route);
            rc = send_mfc_output_fmt(rt, rx_stream_mfc_iid_for_voice_route(rx_route), out_ch);
            VOICE_PHASE_FAIL(rc);
            rc = send_mfc_output_fmt(rt, rx_dev_mfc_iid_for_voice_route(rx_route), out_ch);
            VOICE_PHASE_FAIL(rc);
            rc = send_hw_ep_mf_cfg(rt, rt->voice_rx_sink_iid, QCOM_TUTU_VOICE_RX_RATE,
                                   QCOM_TUTU_VOICE_RX_BITS, out_ch,
                                   QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            VOICE_PHASE_FAIL(rc);
        }
        rc = send_vcpm_cal_keys(rt, vsid, 3u /* default voice volume level */);
        VOICE_PHASE_FAIL(rc);
        if (use_tdm) {
            rc = send_tdm_intf_cfg(rt, rt->voice_rx_sink_iid, tdm_slot_mask_for_voice_route(route));
            VOICE_PHASE_FAIL(rc);
        }
        if (want_tx) {
            /* Stock voice TX: CODEC_DMA HW endpoint 48 kHz/16-bit/2ch (dual-mic endfire). */
            rc = send_hw_ep_mf_cfg(rt, rt->voice_tx_src_iid, QCOM_TUTU_VOICE_TX_RATE,
                                   QCOM_TUTU_VOICE_TX_BITS, QCOM_TUTU_VOICE_MIC_CHANNELS,
                                   QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            VOICE_PHASE_FAIL(rc);
            rc = send_codec_dma_intf_cfg(rt, rt->voice_tx_src_iid,
                                         codec_dma_mask_for_voice_route(route));
            VOICE_PHASE_FAIL(rc);
        }

        if (!rt->voice_rx_started) {
            rc = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, rx_route, false);
            VOICE_PHASE_FAIL(rc);
            rc = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_START, rx_route, false);
            VOICE_PHASE_FAIL(rc);
            rt->voice_rx_started = true;
        }

        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
            VOICE_PHASE_FAIL(rc);
        }

        if (want_tx) {
            /* Preserve user mute state if already in DUPLEX on the same graph. */
            if (prev_phase != VOICE_PHASE_DUPLEX) {
                rt->voice_mic_muted = false;
            }
            rc = set_mic_hw(rt, !rt->voice_mic_muted,
                            rt->voice_mic_muted ? 0u : mic_mask_for_voice_route(route));
            VOICE_PHASE_FAIL(rc);
            if (!rt->voice_tx_started) {
                rc = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, route, true);
                VOICE_PHASE_FAIL(rc);
                rc = send_graph_list_cmd(rt, QCOM_AR_OP_GRAPH_START, route, true);
                VOICE_PHASE_FAIL(rc);
                rt->voice_tx_started = true;
            }
        } else {
            rt->voice_mic_muted = true;
            rc = set_mic_hw(rt, false, 0u);
            VOICE_PHASE_FAIL(rc);
        }

        rt->voice_phase = phase;
        sync_atomic_mirrors(rt);
        return 0;
    }
    default:
        return QCOM_FUXI_ERR_INVALID;
    }
}

#undef VOICE_PHASE_FAIL

int qcom_fuxi_audio_voice_set_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    if (route != QCOM_VOICE_ROUTE_HANDSET && route != QCOM_VOICE_ROUTE_SPEAKERPHONE) {
        return QCOM_FUXI_ERR_INVALID;
    }

    if (rt->voice_phase == VOICE_PHASE_IDLE) {
        rt->voice_route = route;
        sync_atomic_mirrors(rt);
        return 0;
    }
    if (rt->voice_route == route) {
        return 0;
    }

    rt->voice_route = route;
    sync_atomic_mirrors(rt);

    if (rt->voice_phase == VOICE_PHASE_LOCAL_RINGBACK) {
        if (rt->amps) {
            const int rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
            if (rc != 0) return rc;
        }
        return 0;
    }

    /* Live early-media / duplex handset <-> speakerphone switch: the ACDB RX/TX
     * device and post-processing subgraphs differ per route, so stop/close the
     * old complete graph pair and reopen the new route's ACDB graphs. */
    return qcom_fuxi_audio_voice_set_phase(rt, rt->voice_phase, rt->voice_sim_slot, route);
}

int qcom_fuxi_audio_voice_set_mic_mute(QcomFuxiAudioRt *rt, bool muted) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    rt->voice_mic_muted = muted;
    sync_atomic_mirrors(rt);
    if (rt->voice_phase != VOICE_PHASE_DUPLEX) return 0;
    return set_mic_hw(rt, !muted, muted ? 0u : mic_mask_for_voice_route(rt->voice_route));
}

static bool has_pending_voice_upgrade_locked(const QcomFuxiAudioRt *rt, uint32_t sim_slot) {
    for (uint32_t i = 0u; i < rt->cmd_count; ++i) {
        const QcomFuxiAudioCmd *c = &rt->cmd_ring[(rt->cmd_head + i) % QCOM_FUXI_CMD_QUEUE_CAP];
        if (c->kind == QCOM_FUXI_CMD_VOICE_CALL_END) return false;
        if (c->kind == QCOM_FUXI_CMD_VOICE_CALL_GRANT && c->u32_arg == sim_slot) return true;
        if (c->kind == QCOM_FUXI_CMD_VOICE_EARLY_MEDIA && c->flag != 0u && c->u32_arg == sim_slot) {
            return true;
        }
    }
    return false;
}

static int exec_cmd(QcomFuxiAudioRt *rt, const QcomFuxiAudioCmd *cmd) {
    switch ((QcomFuxiAudioCmdKind)cmd->kind) {
    case QCOM_FUXI_CMD_ENDPOINT_ACTIVE:
        return qcom_fuxi_audio_on_endpoint_active(rt, cmd->u32_arg, cmd->flag != 0u);
    case QCOM_FUXI_CMD_VOICE_PHASE:
        return qcom_fuxi_audio_voice_set_phase(rt, (QcomVoicePhase)cmd->phase, cmd->u32_arg,
                                               (QcomVoiceRoute)cmd->route);
    case QCOM_FUXI_CMD_VOICE_LOCAL_RINGBACK:
        return qcom_fuxi_audio_on_local_ringback(rt, cmd->u32_arg, cmd->flag != 0u);
    case QCOM_FUXI_CMD_VOICE_EARLY_MEDIA:
        return qcom_fuxi_audio_on_early_media(rt, cmd->u32_arg, cmd->flag != 0u);
    case QCOM_FUXI_CMD_VOICE_CALL_GRANT:
        return qcom_fuxi_audio_on_call_grant(rt, cmd->u32_arg);
    case QCOM_FUXI_CMD_VOICE_CALL_END:
        return qcom_fuxi_audio_on_call_end(rt);
    case QCOM_FUXI_CMD_VOICE_ROUTE:
        return qcom_fuxi_audio_voice_set_route(rt, (QcomVoiceRoute)cmd->route);
    case QCOM_FUXI_CMD_VOICE_MIC_MUTE:
        return qcom_fuxi_audio_voice_set_mic_mute(rt, cmd->flag != 0u);
    default:
        return QCOM_FUXI_ERR_INVALID;
    }
}

int qcom_fuxi_audio_drain_commands(QcomFuxiAudioRt *rt, unsigned *out_processed) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    unsigned processed = 0u;
    int first_err = 0;

    for (unsigned iter = 0u; iter < QCOM_FUXI_CMD_QUEUE_CAP * 2u; ++iter) {
        QcomFuxiAudioCmd cmd;
        bool has_cmd = false;
        bool skip = false;

        cmd_lock(rt);
        if (rt->cmd_count > 0u) {
            cmd = rt->cmd_ring[rt->cmd_head];
            rt->cmd_head = (rt->cmd_head + 1u) % QCOM_FUXI_CMD_QUEUE_CAP;
            rt->cmd_count--;
            has_cmd = true;
            /* Glitch-free coalescing: skip transient early_media(false) / local_ringback(false)
             * when an immediate upgrade (CALL_GRANT / EARLY_MEDIA(true)) is already queued. */
            if ((cmd.kind == QCOM_FUXI_CMD_VOICE_EARLY_MEDIA ||
                 cmd.kind == QCOM_FUXI_CMD_VOICE_LOCAL_RINGBACK) &&
                cmd.flag == 0u && has_pending_voice_upgrade_locked(rt, cmd.u32_arg)) {
                skip = true;
            }
        }
        cmd_unlock(rt);

        if (!has_cmd) break;
        processed++;
        if (skip) continue;

        const int rc = exec_cmd(rt, &cmd);
        if (rc != 0 && first_err == 0) first_err = rc;
    }

    if (out_processed) *out_processed = processed;
    return first_err;
}

void qcom_fuxi_audio_get_plan(const QcomFuxiAudioRt *rt, QcomFuxiAudioPlan *out_plan) {
    if (!out_plan) return;
    for (size_t i = 0; i < sizeof(*out_plan); ++i) ((uint8_t *)out_plan)[i] = 0u;
    if (!rt) return;

    out_plan->voice_phase = rt->voice_phase;
    out_plan->voice_route = rt->voice_route;

    switch (rt->voice_phase) {
    case VOICE_PHASE_LOCAL_RINGBACK:
        /* Auto-enable receiver (or speakerphone) PCM output for 450 Hz ringback
         * even when ioa2->receiver_running == 0! */
        out_plan->want_pcm_output = true;
        out_plan->pcm_output_route = cs35_route_for_voice(rt->voice_route);
        out_plan->local_ringback_active = true;
        out_plan->want_pcm_input = false;
        out_plan->want_mic_hw = false;
        out_plan->mic_hw_mask = 0u;
        out_plan->voice_vcpm_active = false;
        break;

    case VOICE_PHASE_EARLY_MEDIA:
        out_plan->want_pcm_output = false;
        out_plan->pcm_output_route = QCOM_CS35L41_ROUTE_OFF;
        out_plan->local_ringback_active = false;
        out_plan->want_pcm_input = false;
        out_plan->want_mic_hw = false;
        out_plan->mic_hw_mask = 0u;
        out_plan->voice_vcpm_active = true;
        break;

    case VOICE_PHASE_DUPLEX:
        out_plan->want_pcm_output = false;
        out_plan->pcm_output_route = QCOM_CS35L41_ROUTE_OFF;
        out_plan->local_ringback_active = false;
        out_plan->want_pcm_input = false;
        out_plan->want_mic_hw = !rt->voice_mic_muted;
        out_plan->mic_hw_mask = rt->voice_mic_muted ? 0u : mic_mask_for_voice_route(rt->voice_route);
        out_plan->voice_vcpm_active = true;
        break;

    case VOICE_PHASE_IDLE:
    default: {
        const bool want_rcv = (rt->active_ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u;
        const bool want_spk = (rt->active_ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u;
        const bool want_mic = (rt->active_ep_mask & QCOM_FUXI_EP_MIC) != 0u;
        out_plan->want_pcm_output = want_rcv || want_spk;
        out_plan->pcm_output_route = want_rcv ? QCOM_CS35L41_ROUTE_EARPIECE_HANDSET
                                     : want_spk ? QCOM_CS35L41_ROUTE_SPEAKER_STEREO
                                                : QCOM_CS35L41_ROUTE_OFF;
        out_plan->local_ringback_active = false;
        out_plan->want_pcm_input = want_mic;
        out_plan->want_mic_hw = want_mic;
        out_plan->mic_hw_mask = want_mic ? QCOM_FUXI_MIC_MASK_AMIC1 : 0u;
        out_plan->voice_vcpm_active = false;
        break;
    }
    }
}

int qcom_fuxi_audio_step(QcomFuxiAudioRt *rt, bool speaker_running, bool receiver_running,
                         bool mic_running, QcomFuxiAudioPlan *out_plan) {
    if (!rt) return QCOM_FUXI_ERR_INVALID;
    int rc = qcom_fuxi_audio_drain_commands(rt, NULL);

    const uint32_t polled = (speaker_running ? QCOM_FUXI_EP_SPEAKER : 0u) |
                            (receiver_running ? QCOM_FUXI_EP_RECEIVER : 0u) |
                            (mic_running ? QCOM_FUXI_EP_MIC : 0u);
    const uint32_t changed = polled ^ rt->last_polled_ep_mask;
    rt->last_polled_ep_mask = polled;

    if (changed != 0u) {
        /* Apply additions before removals so Speaker <-> Receiver handoffs never
         * transiently drop active_ep_mask to 0 and glitch amps off/on. */
        const uint32_t added = changed & polled & ~rt->active_ep_mask;
        const uint32_t removed = changed & ~polled & rt->active_ep_mask;
        if (added != 0u) {
            const int r = qcom_fuxi_audio_on_endpoint_active(rt, added, true);
            if (r != 0 && rc == 0) rc = r;
        }
        if (removed != 0u) {
            const int r = qcom_fuxi_audio_on_endpoint_active(rt, removed, false);
            if (r != 0 && rc == 0) rc = r;
        }
    }

    if (out_plan) {
        qcom_fuxi_audio_get_plan(rt, out_plan);
    }
    return rc;
}

void qcom_fuxi_audio_render_period(QcomFuxiAudioRt *rt, const int16_t *ring_src,
                                   uint32_t ring_channels, uint32_t ring_frames,
                                   uint64_t read_pos, uint32_t vol_q15,
                                   int16_t *dst_stereo, uint32_t period_frames) {
    if (!rt || !dst_stereo || period_frames == 0u) return;

    if (rt->voice_phase == VOICE_PHASE_LOCAL_RINGBACK) {
        qcom_voice_ringback_fill_i16(&rt->ringback, dst_stereo, period_frames, 2u);
        return;
    }

    if (!ring_src || ring_frames == 0u || (ring_frames & (ring_frames - 1u)) != 0u ||
        ring_channels == 0u || vol_q15 == 0u) {
        for (uint32_t i = 0u; i < period_frames * 2u; ++i) dst_stereo[i] = 0;
        return;
    }

    const uint32_t mask = ring_frames - 1u;
    const uint32_t gain = vol_q15 > 32768u ? 32768u : vol_q15;
    for (uint32_t f = 0u; f < period_frames; ++f) {
        const uint32_t idx = (uint32_t)((read_pos + f) & mask);
        const int32_t l = ring_src[idx * ring_channels];
        const int32_t r = (ring_channels >= 2u) ? ring_src[idx * ring_channels + 1u] : l;
        dst_stereo[f * 2u + 0u] = (int16_t)((l * (int32_t)gain) >> 15);
        dst_stereo[f * 2u + 1u] = (int16_t)((r * (int32_t)gain) >> 15);
    }
}
