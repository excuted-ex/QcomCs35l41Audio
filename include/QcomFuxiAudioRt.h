/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure-kernel SM8550 (fuxi) AudioReach / GPR / VCPM audio runtime.
 * Coordinates:
 *   - Normal PCM playback (Speaker & Receiver via NativeIOA2Audio shared ring)
 *   - Normal microphone capture (WCD9385 AMIC1/ADC1 -> SWRM_TX2_CH1 via CODEC_DMA_TX3)
 *   - Cellular voice call VCPM routing (IDLE / LOCAL_RINGBACK / EARLY_MEDIA / DUPLEX)
 *     with dual-SIM VSID binding (0x11c05000 / 0x11dc5000), WCD9385 mic auto-enable/mute,
 *     local ringback receiver auto-enable, live mid-call handset <-> speakerphone switching,
 *     and a lock-protected cross-thread command queue (modem/IOAudio2 -> fuxi-audio worker).
 *
 * All fuxi/Tutu SubGraph IDs, Module IDs, IIDs, and TDM/CODEC_DMA calibration parameters
 * are verified directly from stock Xiaomi 13 odm/etc/acdbdata/Tutu/Tutu_acdb_cal.acdb,
 * odm/etc/audio/sku_kalama/resourcemanager_kalama_mtp.xml, and live DTBO/DT.
 */
#ifndef QCOM_FUXI_AUDIO_RT_H
#define QCOM_FUXI_AUDIO_RT_H

#include "QcomCs35l41.h"
#include "QcomVoiceRingback.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GPR & AudioReach APM/VCPM constants (SM8550 Kalama / fuxi) */
#define QCOM_GPR_HEADER_BYTES               24u
#define QCOM_GPR_MAX_PACKET                 512u
#define QCOM_GPR_DOMAIN_MODEM               1u
#define QCOM_GPR_DOMAIN_ADSP                2u
#define QCOM_GPR_DOMAIN_APPS                3u

#define QCOM_AR_APM_IID                     1u
#define QCOM_AR_PRM_IID                     2u
#define QCOM_AR_VCPM_IID                    4u

#define QCOM_AR_OP_GRAPH_OPEN               0x01001000u
#define QCOM_AR_OP_GRAPH_PREPARE            0x01001001u
#define QCOM_AR_OP_GRAPH_START              0x01001002u
#define QCOM_AR_OP_GRAPH_STOP               0x01001003u
#define QCOM_AR_OP_GRAPH_CLOSE              0x01001004u
#define QCOM_AR_OP_SET_CFG                  0x01001006u
#define QCOM_AR_OP_REGISTER_CFG             0x01001008u
#define QCOM_AR_OP_MEM_MAP                  0x03001002u
#define QCOM_AR_OP_MEM_UNMAP                0x03001004u
#define QCOM_AR_OP_WRITE                    0x04001000u
#define QCOM_AR_OP_READ                     0x04001002u

/* AudioReach SPF module IDs */
#define QCOM_AR_MOD_VOC_ENC                 0x07001008u
#define QCOM_AR_MOD_VOC_DEC                 0x07001009u
#define QCOM_AR_MOD_I2S_SINK                0x0700100Au
#define QCOM_AR_MOD_PCM_TDM_SINK            0x0700100Eu
#define QCOM_AR_MOD_MFC                     0x07001015u
#define QCOM_AR_MOD_CODEC_DMA_SOURCE        0x07001024u
#define QCOM_AR_MOD_VPRX                    0x07001087u

/* AudioReach APM/HW interface calibration parameter IDs */
#define QCOM_AR_PID_SG_LIST                 0x08001005u
#define QCOM_AR_PID_HW_EP_MF                0x08001017u
#define QCOM_AR_PID_FRAME_SIZE_FACTOR       0x08001018u
#define QCOM_AR_PID_I2S_INTF_CFG            0x08001019u
#define QCOM_AR_PID_MFC_OUTPUT_MEDIA_FMT    0x08001024u
#define QCOM_AR_PID_PCM_TDM_INTF_CFG        0x0800101Bu
#define QCOM_AR_PID_CODEC_DMA_INTF_CFG      0x08001063u

/* AudioReach VCPM voice call APM SET_CFG parameter IDs (spf/api/vcpm/vcpm_api.h) */
#define QCOM_VCPM_PID_VSID                  0x080011BCu
#define QCOM_VCPM_PID_VOICE_TX_CH           0x08001310u
#define QCOM_VCPM_PID_CAL_KEYS              0x0800116Bu
#define QCOM_VCPM_CAL_KEY_VOCODER_CLASS     0x08001164u
#define QCOM_VCPM_CAL_KEY_SAMPLING_RATE     0x08001165u
#define QCOM_VCPM_CAL_KEY_VOLUME_LEVEL      0x08001166u
#define QCOM_VCPM_CAL_KEY_BWE               0x08001167u
#define QCOM_VCPM_CAL_KEY_NETWORK           0x080011B5u
#define QCOM_VCPM_CAL_KEY_VOL_BOOST         0x080011B6u
#define QCOM_VCPM_VAL_VOCODER_AMR           0x08001168u
#define QCOM_VCPM_VAL_VOCODER_EVRC          0x08001169u
#define QCOM_VCPM_VAL_VOCODER_EVS           0x0800116Au
#define QCOM_VCPM_VAL_IP_NETWORK_LTE        0x080011BAu
#define QCOM_VCPM_VAL_SR_NB                 0x00001F40u
#define QCOM_VCPM_VAL_SR_WB                 0x00003E80u
#define QCOM_VCPM_VAL_SR_SWB                0x00007D00u
#define QCOM_VCPM_VAL_SR_FB                 0x0000BB80u

/* Dual-SIM Qualcomm Voice System IDs (VOICEMMODE1 / VOICEMMODE2) */
#define QCOM_VOICE_VSID_SIM1                0x11C05000u
#define QCOM_VOICE_VSID_SIM2                0x11DC5000u

/* Xiaomi 13 (fuxi / Tutu) stock TDM-LPAIF-RX-SECONDARY & CODEC_DMA-LPAIF_RXTX-TX-3 config
 * (from odm/etc/acdbdata/Tutu/Tutu_acdb_cal.acdb MTDE/MTDO/POOL & resourcemanager_kalama_mtp.xml) */
#define QCOM_TUTU_LPAIF_PRIMARY             0u          /* LPAIF */
#define QCOM_TUTU_LPAIF_RXTX                1u          /* LPAIF_RXTX */
#define QCOM_TUTU_TDM_INTF_SECONDARY        1u          /* TDM-LPAIF-RX-SECONDARY (GPIO 121..124) */
#define QCOM_TUTU_TDM_SYNC_MODE_SRC         0x00010001u /* short sync, internal sync */
#define QCOM_TUTU_TDM_SLOT_MASK_HANDSET     0x00000001u /* slot 0 -> Top CS35L41 (0x42) */
#define QCOM_TUTU_TDM_SLOT_MASK_SPEAKER     0x00000003u /* slots 0+1 -> Top (0x42) + Bottom (0x40) */
#define QCOM_TUTU_TDM_SLOTS_AND_WIDTH       0x00200004u /* 4 slots/frame, 32-bit slot width */
#define QCOM_TUTU_TDM_CTRL_DATA_OE          1u
#define QCOM_TUTU_TDM_SYNC_DATA_DELAY       1u          /* 1-bit DSP_A delay */
#define QCOM_TUTU_CODEC_DMA_TX3             4u          /* CODEC_DMA-LPAIF_RXTX-TX-3 */
#define QCOM_TUTU_VOICE_MIC_CHANNELS        2u          /* live XML VOICE_CALL dual-mic (handset/speaker-dmic-endfire, 16-bit) */
#define QCOM_TUTU_CODEC_DMA_MASK_VOICE      0x0000000Au /* live stock PAL voice call active_channels_mask (2-ch endfire) */
#define QCOM_TUTU_HW_EP_FMT_FIXED_POINT     1u          /* DATA_FORMAT_FIXED_POINT */
#define QCOM_TUTU_VOICE_RX_RATE             48000u
#define QCOM_TUTU_VOICE_RX_BITS             24u
#define QCOM_TUTU_VOICE_TX_RATE             48000u
#define QCOM_TUTU_VOICE_TX_BITS             16u

/* Xiaomi 13 (Tutu) verified ACDB AudioReach voice topology IDs (from Tutu_acdb_cal.acdb)
 * Handset (PAL_DEVICE_OUT_HANDSET 0xA2000004 / PAL_DEVICE_IN_HANDSET_MIC 0xA3000004) */
#define QCOM_TUTU_SG_VOICE_TX_DEV_HANDSET   0xB0000039u
#define QCOM_TUTU_SG_VOICE_TX_PP_HANDSET    0xB00000B1u
#define QCOM_TUTU_SG_VOICE_RX_PP_HANDSET    0xB0000045u
#define QCOM_TUTU_SG_VOICE_RX_DEV_PP_HANDSET 0xB00001D9u
#define QCOM_TUTU_SG_VOICE_RX_DEV_HANDSET   0xB000016Au

/* Speakerphone (PAL_DEVICE_OUT_SPEAKER 0xA2000001 / PAL_DEVICE_IN_SPEAKER_MIC 0xA3000001) */
#define QCOM_TUTU_SG_VOICE_TX_DEV_SPEAKER   0xB0000003u
#define QCOM_TUTU_SG_VOICE_TX_PP_SPEAKER    0xB00000AFu
#define QCOM_TUTU_SG_VOICE_RX_PP_SPEAKER    0xB0000043u
#define QCOM_TUTU_SG_VOICE_RX_DEV_PP_SPEAKER 0xB0000042u
#define QCOM_TUTU_SG_VOICE_RX_DEV_SPEAKER   0xB0000002u

/* Shared voice stream subgraphs */
#define QCOM_TUTU_SG_VOICE_TX_STRM          0xB000003Fu
#define QCOM_TUTU_SG_VOICE_RX_STRM          0xB0000040u
#define QCOM_TUTU_SG_VOICE_RX_STRM_PP       0xB0000041u

/* Verified module Instance IDs (IIDs) */
#define QCOM_TUTU_IID_MIC_DMA_HANDSET       0x43AFu     /* CODEC_DMA_SOURCE (0x07001024) in 0xB0000039 */
#define QCOM_TUTU_IID_MIC_DMA_SPEAKER       0x43ADu     /* CODEC_DMA_SOURCE (0x07001024) in 0xB0000003 */
#define QCOM_TUTU_IID_VOC_ENC               0x41AEu     /* VOC_ENC (0x07001008) in 0xB000003F */
#define QCOM_TUTU_IID_VOC_DEC               0x41B3u     /* VOC_DEC (0x07001009) in 0xB0000040 */
#define QCOM_TUTU_IID_RX_MFC_HANDSET        0x465Bu     /* PER_STREAM_PER_DEVICE_MFC (0x07001015) in 0xB0000045 */
#define QCOM_TUTU_IID_RX_MFC_SPEAKER        0x448Du     /* PER_STREAM_PER_DEVICE_MFC (0x07001015) in 0xB0000043 */
#define QCOM_TUTU_IID_RX_DEV_MFC_HANDSET    0x4411u     /* TAG_DEVICE_PP_MFC (0x07001015) in 0xB00001D9 */
#define QCOM_TUTU_IID_RX_DEV_MFC_SPEAKER    0x41C5u     /* TAG_DEVICE_PP_MFC (0x07001015) in 0xB0000042 */
#define QCOM_TUTU_IID_TDM_SINK_HANDSET      0x4120u     /* PCM_TDM_SINK (0x0700100E) in 0xB000016A */
#define QCOM_TUTU_IID_TDM_SINK_SPEAKER      0x4433u     /* PCM_TDM_SINK (0x0700100E) in 0xB0000002 */

/* Backwards-compatible default aliases (handset voice path) */
#define QCOM_TUTU_SG_VOICE_TX_DEV           QCOM_TUTU_SG_VOICE_TX_DEV_HANDSET
#define QCOM_TUTU_SG_VOICE_TX_PP            QCOM_TUTU_SG_VOICE_TX_PP_HANDSET
#define QCOM_TUTU_SG_VOICE_RX_PP            QCOM_TUTU_SG_VOICE_RX_PP_HANDSET
#define QCOM_TUTU_SG_VOICE_RX_DEV           QCOM_TUTU_SG_VOICE_RX_DEV_HANDSET
#define QCOM_TUTU_IID_MIC_DMA               QCOM_TUTU_IID_MIC_DMA_HANDSET
#define QCOM_TUTU_IID_RX_MFC                QCOM_TUTU_IID_RX_MFC_HANDSET
#define QCOM_TUTU_IID_TDM_SINK              QCOM_TUTU_IID_TDM_SINK_HANDSET

/* Normal PCM AudioReach subgraph IDs (aligned with Sm8550AudioReach) */
#define QCOM_AR_SG_PLAY                     0x4001u
#define QCOM_AR_SG_SPEAKER                  0x4005u
#define QCOM_AR_SG_CAPTURE                  0x4003u
#define QCOM_AR_SG_MIC                      0x4007u

/* WCD9385 / TX Macro microphone channel masks (CODEC_DMA-LPAIF_RXTX-TX-3) */
#define QCOM_FUXI_MIC_MASK_AMIC1            (1u << 0)                /* Handset AMIC1 / SWRM_TX2_CH1 */
#define QCOM_FUXI_MIC_MASK_ENDFIRE          ((1u << 1) | (1u << 3))  /* DEC1 (AMIC1) + DEC3 (AMIC5) */

/* Endpoint mask bits matching NativeIOA2Audio.h */
#define QCOM_FUXI_EP_SPEAKER                (1u << 0)
#define QCOM_FUXI_EP_RECEIVER               (1u << 1)
#define QCOM_FUXI_EP_MIC                    (1u << 2)

/* Number of persistent VCPM CAL_TABLE slots per voice graph (board glue skips empty slots). */
#define QCOM_FUXI_VOICE_PERSIST_CAL_BLOBS   3u

/* Bounded cross-thread command ring capacity */
#define QCOM_FUXI_CMD_QUEUE_CAP             32u

/* Error codes */
#define QCOM_FUXI_ERR_INVALID               (-1)
#define QCOM_FUXI_ERR_QUEUE_FULL            (-2)

/* Cellular voice call phases (wired to QcomSdx70Baseband call state) */
typedef enum {
    VOICE_PHASE_IDLE = 0,
    VOICE_PHASE_LOCAL_RINGBACK = 1,
    VOICE_PHASE_EARLY_MEDIA = 2,
    VOICE_PHASE_DUPLEX = 3,
} QcomVoicePhase;

typedef enum {
    QCOM_VOICE_ROUTE_HANDSET = 0,
    QCOM_VOICE_ROUTE_SPEAKERPHONE = 1,
} QcomVoiceRoute;

typedef enum {
    /* Stock Xiaomi 13 Tutu ACDB: TDM-LPAIF-RX-SECONDARY (0x0700100E, 4x32b 24b 48kHz, 6.144 MHz) */
    QCOM_FUXI_VOICE_SINK_TDM = 0,
    /* Secondary MI2S fallback: 2x16b 48kHz (1.536 MHz, keeps CS35L41 in I2S mode) */
    QCOM_FUXI_VOICE_SINK_MI2S = 1,
} QcomFuxiVoiceSinkMode;

/* Complete Tutu ACDB v2 voice-call graphs (payload order matches FuxiVoiceGraphData.h):
 *   0 = RX handset, 1 = RX speakerphone, 2 = TX handset, 3 = TX speakerphone.
 * Each GRAPH_OPEN carries the full ACDB subgraph/container/module/connection set;
 * GRAPH_PREPARE/START/STOP use the graph's complete SUB_GRAPH_LIST. */
typedef enum {
    QCOM_FUXI_GRAPH_RX_HANDSET = 0,
    QCOM_FUXI_GRAPH_RX_SPEAKER = 1,
    QCOM_FUXI_GRAPH_TX_HANDSET = 2,
    QCOM_FUXI_GRAPH_TX_SPEAKER = 3,
} QcomFuxiVoiceGraph;

typedef enum {
    QCOM_FUXI_CMD_NONE = 0,
    QCOM_FUXI_CMD_ENDPOINT_ACTIVE = 1,
    QCOM_FUXI_CMD_VOICE_PHASE = 2,
    QCOM_FUXI_CMD_VOICE_LOCAL_RINGBACK = 3,
    QCOM_FUXI_CMD_VOICE_EARLY_MEDIA = 4,
    QCOM_FUXI_CMD_VOICE_CALL_GRANT = 5,
    QCOM_FUXI_CMD_VOICE_CALL_END = 6,
    QCOM_FUXI_CMD_VOICE_ROUTE = 7,
    QCOM_FUXI_CMD_VOICE_MIC_MUTE = 8,
} QcomFuxiAudioCmdKind;

typedef struct {
    uint8_t kind;           /* QcomFuxiAudioCmdKind */
    uint8_t flag;           /* running / active / muted */
    uint8_t phase;          /* QcomVoicePhase */
    uint8_t route;          /* QcomVoiceRoute */
    uint32_t u32_arg;       /* ep_mask or sim_slot */
} QcomFuxiAudioCmd;

/* Per-tick arbitration plan returned by qcom_fuxi_audio_step() / qcom_fuxi_audio_get_plan()
 * so board glue (e.g. AudioProbe.cpp serve()) stays minimal and race-free. */
typedef struct {
    /* True when the board's normal PCM output DMA loop should run:
     *   - VOICE_PHASE_IDLE with speaker_running || receiver_running
     *   - VOICE_PHASE_LOCAL_RINGBACK (ALWAYS true, even if ioa2->receiver_running == 0!)
     * False during VOICE_PHASE_EARLY_MEDIA / VOICE_PHASE_DUPLEX (ADSP VCPM owns RX). */
    bool want_pcm_output;
    QcomCs35l41Route pcm_output_route;
    bool local_ringback_active;

    /* True ONLY in VOICE_PHASE_IDLE when mic_running != 0. */
    bool want_pcm_input;

    /* True when WCD9385 hardware microphone path must be enabled/unmuted
     * (VOICE_PHASE_DUPLEX && !voice_mic_muted, OR VOICE_PHASE_IDLE && mic_running). */
    bool want_mic_hw;
    uint32_t mic_hw_mask;

    /* True while ADSP VCPM owns hardware voice RX/TX (EARLY_MEDIA or DUPLEX). */
    bool voice_vcpm_active;

    QcomVoicePhase voice_phase;
    QcomVoiceRoute voice_route;
} QcomFuxiAudioPlan;

typedef struct {
    /* Sends an encoded GPR packet over GLINK "adsp_apps". Returns 0 on success. */
    int (*gpr_send)(void *ctx, const uint8_t *pkt, uint32_t len);
    /* Optional WCD9385 / TX-macro microphone path enable/mute hook. */
    int (*mic_set_path)(void *ctx, bool enabled, uint32_t channel_mask);
    /* Optional wakeup hook called outside the queue lock by post_*() (e.g. wakeLoop()). */
    void (*wake)(void *ctx);
    /* Optional quiesce hook invoked on the audio thread right before VCPM takes over
     * Secondary LPAIF / CODEC_DMA TX3 (for boards managing PCM graphs externally). */
    int (*pcm_quiesce)(void *ctx, bool stop_play, bool stop_cap);
    /* Required for cellular voice calls: send the prebuilt out-of-band
     * GRAPH_OPEN / APM_SET_CFG calibration / GRAPH_CLOSE command for one of the
     * four ACDB voice graphs (graph is a QcomFuxiVoiceGraph selector). Each
     * returns 0 when the GPR command was accepted for transmission. */
    int (*voice_graph_open)(void *ctx, uint32_t token, uint32_t graph);
    int (*voice_graph_cal)(void *ctx, uint32_t token, uint32_t graph);
    int (*voice_graph_close)(void *ctx, uint32_t token, uint32_t graph);
    /* Register one persistent VCPM CAL_TABLE blob (index 0..PERSIST_CAL_BLOBS-1)
     * for the graph via APM_CMD_REGISTER_CFG; empty slots are skipped by board glue. */
    int (*voice_graph_persist)(void *ctx, uint32_t token, uint32_t graph, uint32_t index);
    /* Optional lock/unlock hooks guarding the cross-thread command queue.
     * Both must be set together, or both NULL to use the built-in C11 atomic spinlock. */
    void (*queue_lock)(void *ctx);
    void (*queue_unlock)(void *ctx);
} QcomFuxiAudioTransportOps;

typedef struct {
    QcomCs35l41Controller *amps;
    QcomFuxiAudioTransportOps transport;
    void *transport_ctx;
    uint32_t gpr_src_port;
    uint32_t gpr_token;

    /* Runtime policy flags */
    QcomFuxiVoiceSinkMode voice_sink_mode;
    bool external_pcm_graphs;

    /* Normal PCM state (driven by NativeIOA2Audio endpoint callbacks / step()) */
    uint32_t active_ep_mask;
    uint32_t last_polled_ep_mask;
    bool pcm_play_open;
    bool pcm_play_started;
    bool pcm_cap_open;
    bool pcm_cap_started;

    /* Cellular voice call VCPM state (owned exclusively by the audio worker thread) */
    QcomVoicePhase voice_phase;
    QcomVoiceRoute voice_route;
    uint32_t voice_sim_slot;          /* 0 = SIM1 (0x11c05000), 1 = SIM2 (0x11dc5000) */
    uint32_t voice_vsid;
    uint32_t voice_rx_dev_sg;         /* currently open RX device SG (0xB000016A or 0xB0000002) */
    uint32_t voice_rx_sink_iid;       /* currently open TDM_SINK IID (0x4120 or 0x4433) */
    uint32_t voice_tx_dev_sg;         /* currently open TX device SG (0xB0000039 or 0xB0000003) */
    uint32_t voice_tx_src_iid;        /* currently open CODEC_DMA IID (0x43AF or 0x43AD) */
    uint32_t voice_rx_route;          /* QcomVoiceRoute used by the open RX graph */
    uint32_t voice_tx_route;          /* QcomVoiceRoute used by the open TX graph */
    bool voice_rx_open;
    bool voice_rx_started;
    bool voice_tx_open;
    bool voice_tx_started;
    bool voice_mic_muted;

    /* Deduplicated WCD9385 hardware mic state */
    bool mic_hw_enabled;
    uint32_t active_mic_mask;
    uint32_t mic_enable_count;
    uint32_t mic_disable_count;

    QcomVoiceRingback ringback;

    /* Lock-protected cross-thread command queue (producers -> audio worker thread) */
    volatile uint32_t cmd_spinlock;
    uint32_t cmd_head;
    uint32_t cmd_count;
    uint32_t cmd_dropped;
    QcomFuxiAudioCmd cmd_ring[QCOM_FUXI_CMD_QUEUE_CAP];

    /* Atomic telemetry mirrors safe to read from any thread */
    volatile uint32_t atomic_voice_phase;
    volatile uint32_t atomic_voice_route;
    volatile uint32_t atomic_mic_muted;
} QcomFuxiAudioRt;

/* Freestanding 128-bit unsigned division (matches kernel-no-compiler-rt need). */
typedef unsigned __int128 qcom_u128;
qcom_u128 qcom_fuxi_udivti3(qcom_u128 n, qcom_u128 d);

/* Resolves SIM slot (0 or 1) to Qualcomm Voice System ID (0x11c05000 or 0x11dc5000). */
static inline uint32_t qcom_fuxi_voice_vsid_for_sim(uint32_t sim_slot) {
    return sim_slot == 0u ? QCOM_VOICE_VSID_SIM1 : QCOM_VOICE_VSID_SIM2;
}

/* AudioReach VCPM, TDM/CODEC_DMA & graph GPR packet encoders (freestanding, zero heap) */
uint32_t qcom_ar_build_graph_cmd(uint8_t *out, uint32_t cap, uint32_t src_port,
                                 uint32_t token, uint32_t opcode, uint32_t sg_id);
uint32_t qcom_ar_build_vcpm_vsid_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                     uint32_t token, uint32_t vsid);
uint32_t qcom_ar_build_vcpm_tx_channels_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                            uint32_t token, uint32_t vsid, uint32_t tx_channels);
uint32_t qcom_ar_build_vcpm_cal_keys_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                         uint32_t token, uint32_t vsid, uint32_t volume_level);
uint32_t qcom_ar_build_tdm_intf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                    uint32_t token, uint32_t sink_iid, uint32_t slot_mask);
uint32_t qcom_ar_build_codec_dma_intf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                          uint32_t token, uint32_t src_iid, uint32_t channel_mask);
uint32_t qcom_ar_build_hw_ep_mf_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                    uint32_t token, uint32_t hw_ep_iid,
                                    uint32_t sample_rate, uint32_t bit_width,
                                    uint32_t channels, uint32_t data_format);
uint32_t qcom_ar_build_mfc_output_fmt_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                          uint32_t token, uint32_t mfc_iid,
                                          uint32_t sample_rate, uint32_t bit_width,
                                          uint32_t channels);

/* Runtime lifecycle & configuration */
int qcom_fuxi_audio_rt_init(QcomFuxiAudioRt *rt, QcomCs35l41Controller *amps,
                            const QcomFuxiAudioTransportOps *transport, void *transport_ctx,
                            uint32_t gpr_src_port);
int qcom_fuxi_audio_rt_set_voice_sink_mode(QcomFuxiAudioRt *rt, QcomFuxiVoiceSinkMode mode);
int qcom_fuxi_audio_rt_set_external_pcm_graphs(QcomFuxiAudioRt *rt, bool external);

/* Thread-safe producer APIs (safe from modem thread, NativeIOA2Audio callbacks, UI threads).
 * Enqueue command under queue lock and invoke optional transport.wake() outside the lock. */
int qcom_fuxi_audio_post_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running);
int qcom_fuxi_audio_post_voice_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                     uint32_t sim_slot, QcomVoiceRoute route);
int qcom_fuxi_audio_post_voice_local_ringback(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active);
int qcom_fuxi_audio_post_voice_early_media(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active);
int qcom_fuxi_audio_post_voice_call_grant(QcomFuxiAudioRt *rt, uint32_t sim_slot);
int qcom_fuxi_audio_post_voice_call_end(QcomFuxiAudioRt *rt);
int qcom_fuxi_audio_post_voice_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route);
int qcom_fuxi_audio_post_voice_mic_mute(QcomFuxiAudioRt *rt, bool muted);
uint32_t qcom_fuxi_audio_pending_commands(QcomFuxiAudioRt *rt);

/* Audio worker thread APIs (must run ONLY on the single audio owner thread, e.g. fuxi-audio) */
int qcom_fuxi_audio_drain_commands(QcomFuxiAudioRt *rt, unsigned *out_processed);
int qcom_fuxi_audio_step(QcomFuxiAudioRt *rt, bool speaker_running, bool receiver_running,
                         bool mic_running, QcomFuxiAudioPlan *out_plan);
void qcom_fuxi_audio_get_plan(const QcomFuxiAudioRt *rt, QcomFuxiAudioPlan *out_plan);

/* Synchronous state-machine handlers (single-owner audio thread / direct unit tests) */
int qcom_fuxi_audio_on_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running);
int qcom_fuxi_audio_on_local_ringback(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active);
int qcom_fuxi_audio_on_early_media(QcomFuxiAudioRt *rt, uint32_t sim_slot, bool active);
int qcom_fuxi_audio_on_call_grant(QcomFuxiAudioRt *rt, uint32_t sim_slot);
int qcom_fuxi_audio_on_call_end(QcomFuxiAudioRt *rt);
int qcom_fuxi_audio_voice_set_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                    uint32_t sim_slot, QcomVoiceRoute route);
int qcom_fuxi_audio_voice_set_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route);
int qcom_fuxi_audio_voice_set_mic_mute(QcomFuxiAudioRt *rt, bool muted);

/* Lock-free atomic state queries (safe from any thread) */
QcomVoicePhase qcom_fuxi_audio_get_voice_phase(const QcomFuxiAudioRt *rt);
QcomVoiceRoute qcom_fuxi_audio_get_voice_route(const QcomFuxiAudioRt *rt);
bool qcom_fuxi_audio_get_voice_mic_muted(const QcomFuxiAudioRt *rt);

/* Renders one 48 kHz stereo PCM period: local ringback if active, else scaled ring copy. */
void qcom_fuxi_audio_render_period(QcomFuxiAudioRt *rt, const int16_t *ring_src,
                                   uint32_t ring_channels, uint32_t ring_frames,
                                   uint64_t read_pos, uint32_t vol_q15,
                                   int16_t *dst_stereo, uint32_t period_frames);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_FUXI_AUDIO_RT_H */
