/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Comprehensive C11 host unit tests for QcomCs35l41Audio:
 *  - CS35L41 register programming, boost (1000 nH / 15 uF / 4000 mA), PLL, slot mapping
 *  - CS35L41 DAI mode switching (MI2S 1.536 MHz 16-bit <-> stock fuxi TDM 6.144 MHz 4x32-bit 24-bit)
 *  - TLMM GPIO 68 handset (HIGH) vs speaker/speakerphone (LOW) route transitions
 *  - Earpiece gain (13, 0x42 only, 0x40 off) vs speaker/speakerphone gain (18, 0x42 + 0x40)
 *  - Verified Xiaomi 13 Tutu ACDB voice SGs/IIDs (handset 0xB000016A/0x4120, speaker 0xB0000002/0x4433,
 *    handset mic 0xB0000039/0x43AF, speaker mic 0xB0000003/0x43AD) + TDM/CODEC_DMA SET_CFG
 *  - Normal NativeIOA2Audio endpoint callbacks (Speaker, Receiver, Mic)
 *  - Cellular voice call phases (LOCAL_RINGBACK -> EARLY_MEDIA -> DUPLEX -> IDLE)
 *  - VOICE_PHASE_LOCAL_RINGBACK receiver auto-enable even when ioa2->receiver_running == 0
 *  - WCD9385 mic_set_path auto-enable/mute even when ioa2->mic_running == 0
 *  - Stale baseband event immunity & burst early_media(false)+call_grant coalescing
 *  - Mid-call handset <-> speakerphone switching by rebuilding the complete ACDB route graph pair
 *  - Real pthread multi-threaded stress test of lock-protected command queue (single-owner HW invariant)
 *  - Local 48 kHz 450 Hz ringback tone cadence, amplitude bounds, and __udivti3 math
 */
#include "QcomCs35l41.h"
#include "QcomFuxiAudioRt.h"
#include "QcomVoiceRingback.h"

#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint32_t reg;
    uint32_t val;
} RegEntry;

typedef struct {
    RegEntry regs[128];
    unsigned count;
} MockAmpRegs;

typedef struct {
    MockAmpRegs amp[2];
    bool gpio_level[256];
    uint32_t gpio_transitions[256];
    uint32_t delay_total_ms;
    uint32_t i2c_xfers;
    bool inject_bad_devid;
    bool check_owner_thread;
    pthread_t owner_thread;
} MockHw;

static uint32_t mock_reg_get(const MockAmpRegs *a, uint32_t reg) {
    for (unsigned i = 0u; i < a->count; ++i) {
        if (a->regs[i].reg == reg) return a->regs[i].val;
    }
    return 0u;
}

static void mock_reg_set(MockAmpRegs *a, uint32_t reg, uint32_t val) {
    for (unsigned i = 0u; i < a->count; ++i) {
        if (a->regs[i].reg == reg) {
            a->regs[i].val = val;
            return;
        }
    }
    assert(a->count < 128u);
    a->regs[a->count].reg = reg;
    a->regs[a->count].val = val;
    a->count++;
}

static void mock_hw_init(MockHw *hw) {
    memset(hw, 0, sizeof(*hw));
    for (unsigned i = 0u; i < 2u; ++i) {
        mock_reg_set(&hw->amp[i], CS35L41_REG_DEVID, CS35L41_CHIP_ID);
        mock_reg_set(&hw->amp[i], CS35L41_REG_REVID, 0x000000B2u);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS1, CS35L41_IRQ1_PUP_DONE);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS3, CS35L41_IRQ3_PLL_LOCK);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS4, CS35L41_OTP_BOOT_DONE);
    }
}

static int mock_i2c_xfer(void *ctx, uint8_t addr, const uint8_t *tx, uint32_t tx_len,
                         uint8_t *rx, uint32_t rx_len) {
    MockHw *hw = (MockHw *)ctx;
    if (hw->check_owner_thread) {
        assert(pthread_equal(pthread_self(), hw->owner_thread));
    }
    hw->i2c_xfers++;
    unsigned idx = 0u;
    if (addr == QCOM_CS35L41_ADDR_TOP) {
        idx = QCOM_CS35L41_AMP_TOP;
    } else if (addr == QCOM_CS35L41_ADDR_BOTTOM) {
        idx = QCOM_CS35L41_AMP_BOTTOM;
    } else {
        return -1;
    }

    assert(tx_len == 4u || tx_len == 8u);
    const uint32_t reg = qcom_cs35l41_be32_decode(tx);

    if (rx_len == 4u) {
        assert(tx_len == 4u && rx != NULL);
        uint32_t val = mock_reg_get(&hw->amp[idx], reg);
        if (reg == CS35L41_REG_DEVID && hw->inject_bad_devid) val = 0xDEADBEEFu;
        rx[0] = (uint8_t)(val >> 24);
        rx[1] = (uint8_t)(val >> 16);
        rx[2] = (uint8_t)(val >> 8);
        rx[3] = (uint8_t)val;
        return 0;
    }

    assert(tx_len == 8u && rx_len == 0u);
    const uint32_t val = qcom_cs35l41_be32_decode(tx + 4);
    mock_reg_set(&hw->amp[idx], reg, val);
    return 0;
}

static int mock_gpio_set(void *ctx, uint32_t gpio, bool high) {
    MockHw *hw = (MockHw *)ctx;
    if (hw->check_owner_thread) {
        assert(pthread_equal(pthread_self(), hw->owner_thread));
    }
    assert(gpio < 256u);
    hw->gpio_level[gpio] = high;
    hw->gpio_transitions[gpio]++;
    return 0;
}

static void mock_delay_ms(void *ctx, uint32_t ms) {
    MockHw *hw = (MockHw *)ctx;
    hw->delay_total_ms += ms;
}

/* Captured GPR packets & mic/quiesce/lock state */
typedef struct {
    uint32_t opcode;
    uint32_t len;
    uint32_t iid;
    uint32_t pid;
    uint32_t arg0;
    uint32_t arg1;
    uint32_t arg2;
    uint32_t arg3;
    uint32_t arg4;
    uint32_t raw[32];
} CapturedGpr;

typedef struct {
    CapturedGpr pkts[256];
    unsigned count;
    bool ring_capture;
    bool mic_enabled;
    uint32_t mic_mask;
    unsigned mic_calls;
    unsigned wake_calls;
    unsigned quiesce_calls;
    bool last_quiesce_play;
    bool last_quiesce_cap;
    unsigned graph_open_calls;
    unsigned graph_cal_calls;
    unsigned graph_close_calls;
    unsigned graph_persist_calls;
    uint32_t graph_open_last;
    uint32_t graph_cal_last;
    uint32_t graph_close_last;
    uint32_t graph_persist_last;
    uint32_t graph_persist_index_last;
    uint32_t graph_events[2048];
    unsigned graph_event_count;
    unsigned lock_calls;
    unsigned unlock_calls;
    bool lock_held;
    bool check_owner_thread;
    pthread_t owner_thread;
    pthread_mutex_t mtx;
} MockTransport;

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int mock_gpr_send(void *ctx, const uint8_t *pkt, uint32_t len) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    assert(len >= QCOM_GPR_HEADER_BYTES && len <= 128u && (len & 3u) == 0u);
    unsigned idx = t->count;
    if (t->ring_capture) {
        idx = t->count % 256u;
        t->count++;
    } else {
        assert(t->count < 256u);
        t->count++;
    }
    CapturedGpr *c = &t->pkts[idx];
    memset(c, 0, sizeof(*c));
    c->len = len;
    c->opcode = le32(pkt + 20u);
    for (uint32_t i = 0u; i < len / 4u && i < 32u; ++i) {
        c->raw[i] = le32(pkt + i * 4u);
    }
    /* APM in-band header starts at offset 24 (16 bytes), then param header at offset 40 */
    if (len >= 64u) {
        c->iid = le32(pkt + 40u);
        c->pid = le32(pkt + 44u);
        c->arg0 = le32(pkt + 56u);
        c->arg1 = le32(pkt + 60u);
    }
    if (len >= 68u) {
        c->arg2 = le32(pkt + 64u);
    }
    if (len >= 72u) {
        c->arg3 = le32(pkt + 68u);
    }
    if (len >= 76u) {
        c->arg4 = le32(pkt + 72u);
    }
    return 0;
}

static int mock_mic_set(void *ctx, bool enabled, uint32_t mask) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    t->mic_enabled = enabled;
    t->mic_mask = mask;
    t->mic_calls++;
    return 0;
}

static void mock_wake(void *ctx) {
    MockTransport *t = (MockTransport *)ctx;
    /* wake() MUST be invoked outside queue_lock to avoid lock-order inversion! */
    assert(!t->lock_held);
    __atomic_fetch_add(&t->wake_calls, 1u, __ATOMIC_RELAXED);
}

static int mock_pcm_quiesce(void *ctx, bool stop_play, bool stop_cap) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    t->quiesce_calls++;
    t->last_quiesce_play = stop_play;
    t->last_quiesce_cap = stop_cap;
    return 0;
}

static void mock_graph_event(MockTransport *t, uint32_t kind, uint32_t graph) {
    t->graph_events[t->graph_event_count++ % 2048u] = (kind << 4) | graph;
}

static int mock_voice_graph_open(void *ctx, uint32_t token, uint32_t graph) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    assert(token != 0u && graph < 4u);
    t->graph_open_calls++;
    t->graph_open_last = graph;
    mock_graph_event(t, 1u, graph);
    return 0;
}

static int mock_voice_graph_cal(void *ctx, uint32_t token, uint32_t graph) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    assert(token != 0u && graph < 4u);
    t->graph_cal_calls++;
    t->graph_cal_last = graph;
    mock_graph_event(t, 2u, graph);
    return 0;
}

static int mock_voice_graph_close(void *ctx, uint32_t token, uint32_t graph) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    assert(token != 0u && graph < 4u);
    t->graph_close_calls++;
    t->graph_close_last = graph;
    mock_graph_event(t, 3u, graph);
    return 0;
}

static int mock_voice_graph_persist(void *ctx, uint32_t token, uint32_t graph, uint32_t index) {
    MockTransport *t = (MockTransport *)ctx;
    if (t->check_owner_thread) {
        assert(pthread_equal(pthread_self(), t->owner_thread));
    }
    assert(token != 0u && graph < 4u && index < QCOM_FUXI_VOICE_PERSIST_CAL_BLOBS);
    t->graph_persist_calls++;
    t->graph_persist_last = graph;
    t->graph_persist_index_last = index;
    mock_graph_event(t, 4u, graph);
    return 0;
}

static bool mock_saw_sg_list(const MockTransport *t, uint32_t opcode, uint32_t count,
                             const uint32_t *sg_ids) {
    for (unsigned i = 0u; i < t->count && i < 256u; ++i) {
        const CapturedGpr *c = &t->pkts[i];
        if (c->opcode != opcode || c->pid != QCOM_AR_PID_SG_LIST || c->raw[14] != count) continue;
        bool match = true;
        for (uint32_t j = 0u; j < count; ++j) {
            if (c->raw[15u + j] != sg_ids[j]) { match = false; break; }
        }
        if (match) return true;
    }
    return false;
}

static void mock_queue_lock(void *ctx) {
    MockTransport *t = (MockTransport *)ctx;
    pthread_mutex_lock(&t->mtx);
    assert(!t->lock_held);
    t->lock_held = true;
    t->lock_calls++;
}

static void mock_queue_unlock(void *ctx) {
    MockTransport *t = (MockTransport *)ctx;
    assert(t->lock_held);
    t->lock_held = false;
    t->unlock_calls++;
    pthread_mutex_unlock(&t->mtx);
}

static void test_cs35l41_init_routes_and_dai(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;

    /* Bad DEVID must be rejected */
    hw.inject_bad_devid = true;
    assert(qcom_cs35l41_init(&ctrl, &ops, &hw) == -2);
    hw.inject_bad_devid = false;

    /* Clean init */
    mock_hw_init(&hw);
    assert(qcom_cs35l41_init(&ctrl, &ops, &hw) == 0);
    assert(ctrl.initialized);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(!ctrl.rcv_gpio_high);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(hw.gpio_level[QCOM_CS35L41_RST_GPIO_TOP]);
    assert(hw.gpio_level[QCOM_CS35L41_RST_GPIO_BOTTOM]);
    assert(ctrl.devid[0] == CS35L41_CHIP_ID && ctrl.devid[1] == CS35L41_CHIP_ID);

    /* Verify boost (1000 nH / 15 uF / 4000 mA), PLL 1.536 MHz, slot mapping, ASPRX1 on both amps */
    for (unsigned i = 0u; i < 2u; ++i) {
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_COEFF) & 0xFFFFu) == 0x2424u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_SLOPE_LBST) & 0xFF03u) == (0x75u << 8));
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_PEAK_CUR) & 0x7Fu) == 0x40u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_DAC_PCM1_SRC) & 0x7Fu) == CS35L41_DAC_SRC_ASPRX1);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FRAME_RX_SLOT) & 0x3Fu) == qcom_cs35l41_slot(i));
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FORMAT) >> 24) == 16u);
        assert(((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FORMAT) >> 8) & 0x7u) == 2u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_RX_WL) & 0x3Fu) == 16u);
        assert(((mock_reg_get(&hw.amp[i], CS35L41_REG_PLL_CLK_CTRL) >> 5) & 0x3Fu) == CS35L41_PLL_CLK_1P536MHZ);
        assert(mock_reg_get(&hw.amp[i], CS35L41_REG_TST_FS_MON0) == CS35L41_FS_MON_1P536MHZ);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_PWR_CTRL2) & 1u) == 0u);
    }

    /* Route: SPEAKER_STEREO -> GPIO 68 LOW, 0x42 + 0x40 powered at gain 18 */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_SPEAKER_STEREO) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP] && ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert(ctrl.amp_gain[QCOM_CS35L41_AMP_TOP] == CS35L41_GAIN_SPEAKER);
    assert(ctrl.amp_gain[QCOM_CS35L41_AMP_BOTTOM] == CS35L41_GAIN_SPEAKER);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert(((mock_reg_get(&hw.amp[1], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);
    assert((mock_reg_get(&hw.amp[1], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);

    /* Idempotent route call performs zero extra I2C/GPIO writes */
    const uint32_t xfers_before = hw.i2c_xfers;
    const uint32_t gpio_before = hw.gpio_transitions[QCOM_CS35L41_RCV_SWITCH_GPIO];
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_SPEAKER_STEREO) == 0);
    assert(hw.i2c_xfers == xfers_before);
    assert(hw.gpio_transitions[QCOM_CS35L41_RCV_SWITCH_GPIO] == gpio_before);

    /* Route: EARPIECE_HANDSET -> 0x40 Bottom OFF, GPIO 68 HIGH, 0x42 Top ON at gain 13 & ASP */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_EARPIECE_HANDSET) == 0);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.rcv_gpio_high);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP]);
    assert(!ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert((mock_reg_get(&hw.amp[1], CS35L41_REG_PWR_CTRL2) & 1u) == 0u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_DAC_PCM1_SRC) & 0x7Fu) == CS35L41_DAC_SRC_ASPRX1);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 13u);

    /* Switch DAI mode to stock Xiaomi 13 Secondary TDM (4x32b, 24b WL, DSP_A, 6.144 MHz PLL 0x28) */
    assert(qcom_cs35l41_set_dai_mode(&ctrl, QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K) == 0);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(!ctrl.amp_powered[0] && !ctrl.amp_powered[1]);
    for (unsigned i = 0u; i < 2u; ++i) {
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FORMAT) >> 24) == 32u);
        assert(((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FORMAT) >> 8) & 0x7u) == 0u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_RX_WL) & 0x3Fu) == 24u);
        assert(((mock_reg_get(&hw.amp[i], CS35L41_REG_PLL_CLK_CTRL) >> 5) & 0x3Fu) == CS35L41_PLL_CLK_6P144MHZ);
        assert(mock_reg_get(&hw.amp[i], CS35L41_REG_TST_FS_MON0) == CS35L41_FS_MON_6P144MHZ);
    }

    /* Route: SPEAKERPHONE on TDM -> GPIO 68 LOW, both 0x42 + 0x40 ON at gain 18 */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_SPEAKERPHONE) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP] && ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert(((mock_reg_get(&hw.amp[1], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);

    /* Status check */
    uint32_t irq1 = 0u, irq3 = 0u;
    assert(qcom_cs35l41_read_status(&ctrl, QCOM_CS35L41_AMP_TOP, &irq1, &irq3) == 0);
    assert((irq3 & CS35L41_IRQ3_PLL_LOCK) != 0u);

    /* Switch DAI mode back to I2S 16-bit 1.536 MHz */
    assert(qcom_cs35l41_set_dai_mode(&ctrl, QCOM_CS35L41_DAI_I2S_16BIT_48K) == 0);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(!ctrl.amp_powered[0] && !ctrl.amp_powered[1]);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_PLL_CLK_CTRL) >> 5) & 0x3Fu) == CS35L41_PLL_CLK_1P536MHZ);
}

static const uint32_t kTestRxHandsetSgs[5] = {
    0xB000016Au, 0xB0000045u, 0xB00001D9u, 0xB0000041u, 0xB0000040u,
};
static const uint32_t kTestRxSpeakerSgs[5] = {
    0xB0000002u, 0xB0000043u, 0xB0000042u, 0xB0000041u, 0xB0000040u,
};
static const uint32_t kTestTxHandsetSgs[3] = {
    0xB000003Fu, 0xB00000B1u, 0xB0000039u,
};
static const uint32_t kTestTxSpeakerSgs[3] = {
    0xB000003Fu, 0xB00000AFu, 0xB0000003u,
};

static void test_normal_pcm_and_voice_vcpm(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps bus_ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;
    assert(qcom_cs35l41_init(&ctrl, &bus_ops, &hw) == 0);

    MockTransport tr;
    memset(&tr, 0, sizeof(tr));
    const QcomFuxiAudioTransportOps tr_ops = {
        mock_gpr_send, mock_mic_set, NULL, NULL,
        mock_voice_graph_open, mock_voice_graph_cal, mock_voice_graph_close,
        mock_voice_graph_persist, NULL, NULL
    };
    QcomFuxiAudioRt rt;
    assert(qcom_fuxi_audio_rt_init(&rt, &ctrl, &tr_ops, &tr, 0x2001u) == 0);

    /* 1. NativeIOA2Audio Receiver endpoint active -> earpiece (GPIO 68 HIGH, 0x42 gain 13) */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_RECEIVER, true) == 0);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(rt.pcm_play_open && rt.pcm_play_started);

    /* 2. NativeIOA2Audio Mic endpoint active -> AMIC1 enabled */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_MIC, true) == 0);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_AMIC1);
    assert(rt.pcm_cap_open && rt.pcm_cap_started);

    /* Stop Receiver + Mic -> amps & mic off */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_RECEIVER, false) == 0);
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_MIC, false) == 0);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(!tr.mic_enabled);

    /* 3. Cellular Voice Call: LOCAL_RINGBACK on SIM 1 -> earpiece (0x42 + GPIO 68 HIGH) + ringback audio */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_LOCAL_RINGBACK, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_phase == VOICE_PHASE_LOCAL_RINGBACK);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(rt.voice_mic_muted);

    /* Render local ringback period and verify non-zero tone within safe earpiece bounds */
    int16_t period[480 * 2];
    qcom_fuxi_audio_render_period(&rt, NULL, 1u, 4096u, 0u, 32768u, period, 480u);
    qcom_fuxi_audio_render_period(&rt, NULL, 1u, 4096u, 0u, 32768u, period, 480u);
    int32_t peak = 0;
    for (unsigned i = 0u; i < 480u; ++i) {
        assert(period[i * 2u] == period[i * 2u + 1u]);
        int32_t a = period[i * 2u] < 0 ? -period[i * 2u] : period[i * 2u];
        if (a > peak) peak = a;
    }
    assert(peak > 1000 && peak <= (int32_t)QCOM_RINGBACK_PEAK_I16);

    /* 4. EARLY_MEDIA on SIM 1 -> RX-only VCPM graph (verified Handset SG 0xB000016A / TDM_SINK 0x4120) */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_EARLY_MEDIA, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_rx_open && rt.voice_rx_started);
    assert(rt.voice_rx_dev_sg == QCOM_TUTU_SG_VOICE_RX_DEV_HANDSET);
    assert(rt.voice_rx_sink_iid == QCOM_TUTU_IID_TDM_SINK_HANDSET);
    assert(!rt.voice_tx_open && !rt.voice_tx_started);
    assert(rt.voice_mic_muted && !tr.mic_enabled);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K);

    /* Complete ACDB handset RX graph OPEN + non-persist cal + 5-SG prepare/start,
     * then VCPM SET_CFG (VSID/TX_CH/CAL_KEYS) + TDM_INTF_CFG on 0x4120. */
    assert(tr.graph_open_calls == 1u && tr.graph_open_last == QCOM_FUXI_GRAPH_RX_HANDSET);
    assert(tr.graph_cal_calls == 1u && tr.graph_cal_last == QCOM_FUXI_GRAPH_RX_HANDSET);
    assert(tr.graph_persist_calls == 3u && tr.graph_persist_last == QCOM_FUXI_GRAPH_RX_HANDSET &&
           tr.graph_persist_index_last == 2u);
    assert(tr.graph_close_calls == 0u);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 5u, kTestRxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 5u, kTestRxHandsetSgs));
    bool saw_vsid = false, saw_tx_ch = false, saw_cal_keys = false, saw_tdm_cfg = false;
    bool saw_mfc_stream = false, saw_mfc_dev = false, saw_hwep_rx = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG && tr.pkts[i].iid == QCOM_AR_VCPM_IID) {
            if (tr.pkts[i].pid == QCOM_VCPM_PID_VSID) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1);
                saw_vsid = true;
            } else if (tr.pkts[i].pid == QCOM_VCPM_PID_VOICE_TX_CH) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 2u);
                saw_tx_ch = true;
            } else if (tr.pkts[i].pid == QCOM_VCPM_PID_CAL_KEYS) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 3u);
                saw_cal_keys = true;
            }
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].pid == QCOM_AR_PID_MFC_OUTPUT_MEDIA_FMT) {
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (24u | (1u << 16)));
            assert(tr.pkts[i].arg2 == 3u); /* PCM_CHANNEL_C */
            if (tr.pkts[i].iid == QCOM_TUTU_IID_RX_MFC_HANDSET) saw_mfc_stream = true;
            if (tr.pkts[i].iid == QCOM_TUTU_IID_RX_DEV_MFC_HANDSET) saw_mfc_dev = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].iid == QCOM_TUTU_IID_TDM_SINK_HANDSET &&
                   tr.pkts[i].pid == QCOM_AR_PID_PCM_TDM_INTF_CFG) {
            assert(tr.pkts[i].arg0 == QCOM_TUTU_LPAIF_PRIMARY);
            assert(tr.pkts[i].arg1 == QCOM_TUTU_TDM_INTF_SECONDARY);
            assert(tr.pkts[i].arg2 == QCOM_TUTU_TDM_SYNC_MODE_SRC);
            assert(tr.pkts[i].arg3 == QCOM_TUTU_TDM_SLOT_MASK_HANDSET);
            assert(tr.pkts[i].arg4 == QCOM_TUTU_TDM_SLOTS_AND_WIDTH);
            saw_tdm_cfg = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].iid == QCOM_TUTU_IID_TDM_SINK_HANDSET &&
                   tr.pkts[i].pid == QCOM_AR_PID_HW_EP_MF) {
            /* Stock PAL/GSL dynamic HW endpoint MF: 48 kHz/24-bit/1ch fixed point on handset RX */
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (24u | (1u << 16)));
            assert(tr.pkts[i].arg2 == QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            saw_hwep_rx = true;
        }
    }
    assert(saw_vsid && saw_tx_ch && saw_cal_keys && saw_tdm_cfg && saw_mfc_stream && saw_mfc_dev && saw_hwep_rx);

    /* 5. DUPLEX on SIM 1 (handset) -> RX + TX running, WCD9385 AMIC1 auto-enabled even with EP_MIC=0 */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_DUPLEX, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_rx_started && rt.voice_tx_started);
    assert(rt.voice_tx_dev_sg == QCOM_TUTU_SG_VOICE_TX_DEV_HANDSET);
    assert(rt.voice_tx_src_iid == QCOM_TUTU_IID_MIC_DMA_HANDSET);
    assert(!rt.voice_mic_muted && tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    bool saw_dma_cfg = false, saw_hwep_tx = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
            tr.pkts[i].iid == QCOM_TUTU_IID_MIC_DMA_HANDSET &&
            tr.pkts[i].pid == QCOM_AR_PID_CODEC_DMA_INTF_CFG) {
            assert(tr.pkts[i].arg0 == QCOM_TUTU_LPAIF_RXTX);
            assert(tr.pkts[i].arg1 == QCOM_TUTU_CODEC_DMA_TX3);
            assert(tr.pkts[i].arg2 == QCOM_TUTU_CODEC_DMA_MASK_VOICE);
            saw_dma_cfg = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].iid == QCOM_TUTU_IID_MIC_DMA_HANDSET &&
                   tr.pkts[i].pid == QCOM_AR_PID_HW_EP_MF) {
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (16u | (2u << 16)));
            assert(tr.pkts[i].arg2 == QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            saw_hwep_tx = true;
        }
    }
    assert(saw_dma_cfg && saw_hwep_tx);
    assert(tr.graph_open_calls == 2u && tr.graph_open_last == QCOM_FUXI_GRAPH_TX_HANDSET);
    assert(tr.graph_cal_calls == 2u && tr.graph_cal_last == QCOM_FUXI_GRAPH_TX_HANDSET);
    assert(tr.graph_persist_calls == 6u && tr.graph_persist_last == QCOM_FUXI_GRAPH_TX_HANDSET &&
           tr.graph_persist_index_last == 2u);
    assert(tr.graph_close_calls == 0u);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 3u, kTestTxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 3u, kTestTxHandsetSgs));

    /* 6. Mid-call switch: handset -> speakerphone -> handset rebuilds the complete
     * ACDB route graph pair (stop/close old route, open/cal/prepare/start new route). */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_route(&rt, QCOM_VOICE_ROUTE_SPEAKERPHONE) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[0] && ctrl.amp_powered[1]);
    assert(ctrl.amp_gain[0] == CS35L41_GAIN_SPEAKER && ctrl.amp_gain[1] == CS35L41_GAIN_SPEAKER);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    assert(rt.voice_rx_started && rt.voice_tx_started);
    assert(tr.graph_close_calls == 2u && tr.graph_close_last == QCOM_FUXI_GRAPH_RX_HANDSET);
    assert(tr.graph_open_calls == 4u && tr.graph_open_last == QCOM_FUXI_GRAPH_TX_SPEAKER);
    assert(tr.graph_cal_calls == 4u && tr.graph_cal_last == QCOM_FUXI_GRAPH_TX_SPEAKER);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 3u, kTestTxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 5u, kTestRxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 5u, kTestRxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 5u, kTestRxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 3u, kTestTxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 3u, kTestTxSpeakerSgs));
    bool saw_tx_ch2 = false, saw_tdm_spk = false, saw_dma_2ch = false;
    bool saw_mfc_stream_spk = false, saw_mfc_dev_spk = false;
    bool saw_hwep_rx_spk = false, saw_hwep_tx_spk = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].pid == QCOM_VCPM_PID_VOICE_TX_CH) {
            assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 2u);
            saw_tx_ch2 = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].pid == QCOM_AR_PID_MFC_OUTPUT_MEDIA_FMT) {
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (24u | (2u << 16)));
            assert(tr.pkts[i].arg2 == (1u | (2u << 16))); /* PCM_CHANNEL_L, R */
            if (tr.pkts[i].iid == QCOM_TUTU_IID_RX_MFC_SPEAKER) saw_mfc_stream_spk = true;
            if (tr.pkts[i].iid == QCOM_TUTU_IID_RX_DEV_MFC_SPEAKER) saw_mfc_dev_spk = true;
        } else if (tr.pkts[i].pid == QCOM_AR_PID_PCM_TDM_INTF_CFG) {
            assert(tr.pkts[i].arg3 == QCOM_TUTU_TDM_SLOT_MASK_SPEAKER);
            saw_tdm_spk = true;
        } else if (tr.pkts[i].pid == QCOM_AR_PID_CODEC_DMA_INTF_CFG) {
            assert(tr.pkts[i].arg2 == QCOM_TUTU_CODEC_DMA_MASK_VOICE);
            saw_dma_2ch = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].iid == QCOM_TUTU_IID_TDM_SINK_SPEAKER &&
                   tr.pkts[i].pid == QCOM_AR_PID_HW_EP_MF) {
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (24u | (2u << 16)));
            assert(tr.pkts[i].arg2 == QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            saw_hwep_rx_spk = true;
        } else if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG &&
                   tr.pkts[i].iid == QCOM_TUTU_IID_MIC_DMA_SPEAKER &&
                   tr.pkts[i].pid == QCOM_AR_PID_HW_EP_MF) {
            assert(tr.pkts[i].arg0 == 48000u);
            assert(tr.pkts[i].arg1 == (16u | (2u << 16)));
            assert(tr.pkts[i].arg2 == QCOM_TUTU_HW_EP_FMT_FIXED_POINT);
            saw_hwep_tx_spk = true;
        }
    }
    assert(saw_tx_ch2 && saw_tdm_spk && saw_dma_2ch && saw_mfc_stream_spk && saw_mfc_dev_spk &&
           saw_hwep_rx_spk && saw_hwep_tx_spk);

    /* Switch back live to handset */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_route(&rt, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[0] && !ctrl.amp_powered[1]);
    assert(ctrl.amp_gain[0] == CS35L41_GAIN_HANDSET);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    assert(tr.graph_close_calls == 4u && tr.graph_close_last == QCOM_FUXI_GRAPH_RX_SPEAKER);
    assert(tr.graph_open_calls == 6u && tr.graph_open_last == QCOM_FUXI_GRAPH_TX_HANDSET);
    assert(tr.graph_cal_calls == 6u && tr.graph_cal_last == QCOM_FUXI_GRAPH_TX_HANDSET);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 3u, kTestTxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 5u, kTestRxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 5u, kTestRxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 5u, kTestRxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 3u, kTestTxHandsetSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 3u, kTestTxHandsetSgs));

    /* Mic mute toggle + route switch while muted keeps mic muted until unmuted */
    assert(qcom_fuxi_audio_voice_set_mic_mute(&rt, true) == 0);
    assert(!tr.mic_enabled);
    assert(qcom_fuxi_audio_voice_set_route(&rt, QCOM_VOICE_ROUTE_SPEAKERPHONE) == 0);
    assert(!tr.mic_enabled);
    assert(qcom_fuxi_audio_voice_set_mic_mute(&rt, false) == 0);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);

    /* 7. Switch to SIM 2 (VSID 0x11dc5000) directly in SPEAKERPHONE -> tears down the
     * SIM 1 graph pair and opens the speakerphone ACDB RX/TX graphs for SIM 2. */
    tr.count = 0u;
    const unsigned close_before_sim2 = tr.graph_close_calls;
    const unsigned open_before_sim2 = tr.graph_open_calls;
    const unsigned cal_before_sim2 = tr.graph_cal_calls;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_DUPLEX, 1u, QCOM_VOICE_ROUTE_SPEAKERPHONE) == 0);
    assert(rt.voice_vsid == QCOM_VOICE_VSID_SIM2);
    assert(rt.voice_rx_dev_sg == QCOM_TUTU_SG_VOICE_RX_DEV_SPEAKER);
    assert(rt.voice_rx_sink_iid == QCOM_TUTU_IID_TDM_SINK_SPEAKER);
    assert(rt.voice_tx_dev_sg == QCOM_TUTU_SG_VOICE_TX_DEV_SPEAKER);
    assert(rt.voice_tx_src_iid == QCOM_TUTU_IID_MIC_DMA_SPEAKER);
    assert(tr.graph_close_calls == close_before_sim2 + 2u);
    assert(tr.graph_open_calls == open_before_sim2 + 2u &&
           tr.graph_open_last == QCOM_FUXI_GRAPH_TX_SPEAKER);
    assert(tr.graph_cal_calls == cal_before_sim2 + 2u &&
           tr.graph_cal_last == QCOM_FUXI_GRAPH_TX_SPEAKER);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 5u, kTestRxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 5u, kTestRxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_PREPARE, 3u, kTestTxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_START, 3u, kTestTxSpeakerSgs));
    bool saw_sim2_vsid = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].pid == QCOM_VCPM_PID_VSID && tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM2) {
            saw_sim2_vsid = true;
        }
    }
    assert(saw_sim2_vsid);

    /* 8. End call -> VOICE_PHASE_IDLE stops/closes both speakerphone graphs, restores I2S & amps OFF */
    tr.count = 0u;
    const unsigned close_before_end = tr.graph_close_calls;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_IDLE, 1u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(!rt.voice_rx_open && !rt.voice_tx_open);
    assert(!tr.mic_enabled);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(tr.graph_close_calls == close_before_end + 2u &&
           tr.graph_close_last == QCOM_FUXI_GRAPH_RX_SPEAKER);
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 3u, kTestTxSpeakerSgs));
    assert(mock_saw_sg_list(&tr, QCOM_AR_OP_GRAPH_STOP, 5u, kTestRxSpeakerSgs));
}

static void test_ringback_auto_enable_and_step_arbitration(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps bus_ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;
    assert(qcom_cs35l41_init(&ctrl, &bus_ops, &hw) == 0);

    MockTransport tr;
    memset(&tr, 0, sizeof(tr));
    pthread_mutex_init(&tr.mtx, NULL);
    const QcomFuxiAudioTransportOps tr_ops = {
        mock_gpr_send, mock_mic_set, mock_wake, mock_pcm_quiesce,
        mock_voice_graph_open, mock_voice_graph_cal, mock_voice_graph_close,
        mock_voice_graph_persist, mock_queue_lock, mock_queue_unlock
    };
    QcomFuxiAudioRt rt;
    assert(qcom_fuxi_audio_rt_init(&rt, &ctrl, &tr_ops, &tr, 0x2001u) == 0);
    assert(qcom_fuxi_audio_rt_set_external_pcm_graphs(&rt, true) == 0);

    QcomFuxiAudioPlan plan;

    /* 1. Outgoing call enters LOCAL_RINGBACK while ioa2->receiver_running == 0 & speaker_running == 0! */
    assert(qcom_fuxi_audio_post_voice_local_ringback(&rt, 0u, true) == 0);
    assert(tr.wake_calls == 1u);
    assert(qcom_fuxi_audio_pending_commands(&rt) == 1u);
    assert(qcom_fuxi_audio_step(&rt, false, false, false, &plan) == 0);
    assert(qcom_fuxi_audio_pending_commands(&rt) == 0u);
    assert(plan.want_pcm_output); /* Auto-enabled receiver output for local ringback! */
    assert(plan.pcm_output_route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(plan.local_ringback_active);
    assert(!plan.want_pcm_input);
    assert(!plan.want_mic_hw);
    assert(!plan.voice_vcpm_active);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(tr.quiesce_calls == 1u && !tr.last_quiesce_play && tr.last_quiesce_cap);
    assert(tr.count == 0u); /* external_pcm_graphs=true: zero spurious PCM graph GPR packets! */

    /* Ringback renders cleanly even with ring_src == NULL */
    int16_t pcm[480 * 2];
    qcom_fuxi_audio_render_period(&rt, NULL, 0u, 0u, 0u, 0u, pcm, 480u);
    qcom_fuxi_audio_render_period(&rt, NULL, 0u, 0u, 0u, 0u, pcm, 480u);
    int32_t peak = 0;
    for (unsigned i = 0u; i < 480u; ++i) {
        int32_t a = pcm[i * 2u] < 0 ? -pcm[i * 2u] : pcm[i * 2u];
        if (a > peak) peak = a;
    }
    assert(peak > 1000);

    /* 2. Mid-ringback user switches to Speakerphone via IOAudio2 Speaker endpoint becoming active */
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.want_pcm_output && plan.local_ringback_active);
    assert(plan.pcm_output_route == QCOM_CS35L41_ROUTE_SPEAKERPHONE);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_SPEAKERPHONE);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[0] && ctrl.amp_powered[1]);

    /* 3. EARLY_MEDIA arrives + stale local_ringback(false) arrives right after -> stays EARLY_MEDIA! */
    assert(qcom_fuxi_audio_post_voice_early_media(&rt, 0u, true) == 0);
    assert(qcom_fuxi_audio_post_voice_local_ringback(&rt, 0u, false) == 0);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(tr.quiesce_calls == 2u && tr.last_quiesce_play && tr.last_quiesce_cap);
    assert(plan.voice_phase == VOICE_PHASE_EARLY_MEDIA);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_SPEAKERPHONE);
    assert(plan.voice_vcpm_active);
    assert(!plan.want_pcm_output); /* Stops PCM DMA loop so VCPM owns Secondary LPAIF! */
    assert(!plan.want_mic_hw);
    assert(!tr.mic_enabled);

    /* 4. Burst early_media(false) immediately followed by call_grant -> coalesced (NO RX teardown!) */
    tr.count = 0u;
    assert(qcom_fuxi_audio_post_voice_early_media(&rt, 0u, false) == 0);
    assert(qcom_fuxi_audio_post_voice_call_grant(&rt, 0u) == 0);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_phase == VOICE_PHASE_DUPLEX);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_SPEAKERPHONE);
    assert(plan.want_mic_hw && plan.mic_hw_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE); /* Auto-enabled with mic_running=false! */
    for (unsigned i = 0u; i < tr.count; ++i) {
        assert(tr.pkts[i].opcode != QCOM_AR_OP_GRAPH_CLOSE);
        assert(tr.pkts[i].opcode != QCOM_AR_OP_GRAPH_STOP);
    }

    /* 5. Stale early_media(false) & local_ringback(true) during DUPLEX are safely ignored */
    assert(qcom_fuxi_audio_post_voice_early_media(&rt, 0u, false) == 0);
    assert(qcom_fuxi_audio_post_voice_local_ringback(&rt, 0u, true) == 0);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_phase == VOICE_PHASE_DUPLEX);

    /* 6. Explicit post_voice_route(HANDSET) is NOT overwritten when polled (spk=true, rcv=false) stays unchanged */
    assert(qcom_fuxi_audio_post_voice_route(&rt, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_HANDSET);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    /* Polling unchanged (true, false, false) again keeps HANDSET */
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_HANDSET);

    /* 7. CoreAudio flips from Speaker -> Receiver -> Speaker live during DUPLEX */
    assert(qcom_fuxi_audio_step(&rt, false, true, false, &plan) == 0);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_HANDSET);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_route == QCOM_VOICE_ROUTE_SPEAKERPHONE);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);

    /* 8. Call ends while Speaker endpoint is still active -> seamlessly returns to normal PCM speaker */
    assert(qcom_fuxi_audio_post_voice_call_end(&rt) == 0);
    assert(qcom_fuxi_audio_step(&rt, true, false, false, &plan) == 0);
    assert(plan.voice_phase == VOICE_PHASE_IDLE);
    assert(!plan.voice_vcpm_active);
    assert(plan.want_pcm_output && plan.pcm_output_route == QCOM_CS35L41_ROUTE_SPEAKER_STEREO);
    assert(!plan.want_mic_hw && !tr.mic_enabled);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_SPEAKER_STEREO);

    /* 9. Secondary MI2S fallback mode keeps CS35L41 in I2S 16-bit and emits no TDM interface cfg */
    assert(qcom_fuxi_audio_rt_set_voice_sink_mode(&rt, QCOM_FUXI_VOICE_SINK_MI2S) == 0);
    tr.count = 0u;
    assert(qcom_fuxi_audio_post_voice_call_grant(&rt, 0u) == 0);
    assert(qcom_fuxi_audio_step(&rt, false, false, false, &plan) == 0);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    for (unsigned i = 0u; i < tr.count; ++i) {
        assert(tr.pkts[i].pid != QCOM_AR_PID_PCM_TDM_INTF_CFG);
    }
    assert(qcom_fuxi_audio_post_voice_call_end(&rt) == 0);
    assert(qcom_fuxi_audio_step(&rt, false, false, false, &plan) == 0);
    assert(tr.lock_calls == tr.unlock_calls && tr.lock_calls > 0u);
    pthread_mutex_destroy(&tr.mtx);
}

static void test_cmd_queue_bounds_and_validation(void) {
    QcomFuxiAudioRt rt;
    /* Mismatched queue_lock without queue_unlock must fail */
    const QcomFuxiAudioTransportOps bad_ops = {
        NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, mock_queue_lock, NULL
    };
    assert(qcom_fuxi_audio_rt_init(&rt, NULL, &bad_ops, NULL, 0x2001u) == QCOM_FUXI_ERR_INVALID);

    assert(qcom_fuxi_audio_rt_init(&rt, NULL, NULL, NULL, 0x2001u) == 0);
    /* Fill all 32 queue slots */
    for (uint32_t i = 0u; i < QCOM_FUXI_CMD_QUEUE_CAP; ++i) {
        assert(qcom_fuxi_audio_post_voice_mic_mute(&rt, (i & 1u) != 0u) == 0);
    }
    assert(qcom_fuxi_audio_pending_commands(&rt) == QCOM_FUXI_CMD_QUEUE_CAP);
    /* 33rd enqueue must return QCOM_FUXI_ERR_QUEUE_FULL and bump cmd_dropped */
    assert(qcom_fuxi_audio_post_voice_mic_mute(&rt, true) == QCOM_FUXI_ERR_QUEUE_FULL);
    assert(rt.cmd_dropped == 1u);

    unsigned processed = 0u;
    assert(qcom_fuxi_audio_drain_commands(&rt, &processed) == 0);
    assert(processed == QCOM_FUXI_CMD_QUEUE_CAP);
    assert(qcom_fuxi_audio_pending_commands(&rt) == 0u);
    assert(qcom_fuxi_audio_post_voice_call_end(&rt) == 0);
}

typedef struct {
    QcomFuxiAudioRt *rt;
    volatile uint32_t stop_consumer;
    volatile uint32_t modem_posted;
    volatile uint32_t ui_posted;
    volatile uint32_t consumer_steps;
} StressCtx;

static void post_retry(int (*fn)(QcomFuxiAudioRt *, uint32_t, bool),
                       QcomFuxiAudioRt *rt, uint32_t arg, bool b) {
    while (fn(rt, arg, b) == QCOM_FUXI_ERR_QUEUE_FULL) {
        sched_yield();
    }
}

static void *modem_producer_thread(void *arg) {
    StressCtx *s = (StressCtx *)arg;
    for (unsigned i = 0u; i < 60u; ++i) {
        const uint32_t sub = i & 1u;
        post_retry(qcom_fuxi_audio_post_voice_local_ringback, s->rt, sub, true);
        post_retry(qcom_fuxi_audio_post_voice_early_media, s->rt, sub, true);
        post_retry(qcom_fuxi_audio_post_voice_local_ringback, s->rt, sub, false);
        post_retry(qcom_fuxi_audio_post_voice_early_media, s->rt, sub, false);
        while (qcom_fuxi_audio_post_voice_call_grant(s->rt, sub) == QCOM_FUXI_ERR_QUEUE_FULL) {
            sched_yield();
        }
        /* Lock-free atomic reads from modem thread must always see valid enum values */
        const QcomVoicePhase ph = qcom_fuxi_audio_get_voice_phase(s->rt);
        assert(ph <= VOICE_PHASE_DUPLEX);
        while (qcom_fuxi_audio_post_voice_call_end(s->rt) == QCOM_FUXI_ERR_QUEUE_FULL) {
            sched_yield();
        }
        __atomic_fetch_add(&s->modem_posted, 6u, __ATOMIC_RELAXED);
        if ((i & 3u) == 0u) sched_yield();
    }
    return NULL;
}

static void *ui_producer_thread(void *arg) {
    StressCtx *s = (StressCtx *)arg;
    for (unsigned i = 0u; i < 120u; ++i) {
        const QcomVoiceRoute route = (i & 1u) ? QCOM_VOICE_ROUTE_SPEAKERPHONE : QCOM_VOICE_ROUTE_HANDSET;
        while (qcom_fuxi_audio_post_voice_route(s->rt, route) == QCOM_FUXI_ERR_QUEUE_FULL) {
            sched_yield();
        }
        while (qcom_fuxi_audio_post_voice_mic_mute(s->rt, (i & 2u) != 0u) == QCOM_FUXI_ERR_QUEUE_FULL) {
            sched_yield();
        }
        post_retry(qcom_fuxi_audio_post_endpoint_active, s->rt,
                   (i & 1u) ? QCOM_FUXI_EP_SPEAKER : QCOM_FUXI_EP_RECEIVER, (i & 4u) != 0u);
        const QcomVoiceRoute r = qcom_fuxi_audio_get_voice_route(s->rt);
        assert(r == QCOM_VOICE_ROUTE_HANDSET || r == QCOM_VOICE_ROUTE_SPEAKERPHONE);
        (void)qcom_fuxi_audio_get_voice_mic_muted(s->rt);
        __atomic_fetch_add(&s->ui_posted, 3u, __ATOMIC_RELAXED);
        if ((i & 3u) == 0u) sched_yield();
    }
    return NULL;
}

static void test_multithreaded_command_queue_stress(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps bus_ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;
    assert(qcom_cs35l41_init(&ctrl, &bus_ops, &hw) == 0);

    MockTransport tr;
    memset(&tr, 0, sizeof(tr));
    tr.ring_capture = true;

    /* Enforce strict single-owner hardware thread invariant on ALL HW callbacks! */
    hw.owner_thread = pthread_self();
    hw.check_owner_thread = true;
    tr.owner_thread = pthread_self();
    tr.check_owner_thread = true;

    /* Exercise built-in freestanding C11 atomic spinlock (queue_lock/unlock == NULL) */
    const QcomFuxiAudioTransportOps tr_ops = {
        mock_gpr_send, mock_mic_set, mock_wake, mock_pcm_quiesce,
        mock_voice_graph_open, mock_voice_graph_cal, mock_voice_graph_close,
        mock_voice_graph_persist, NULL, NULL
    };
    QcomFuxiAudioRt rt;
    assert(qcom_fuxi_audio_rt_init(&rt, &ctrl, &tr_ops, &tr, 0x2001u) == 0);
    assert(qcom_fuxi_audio_rt_set_external_pcm_graphs(&rt, true) == 0);

    StressCtx s;
    memset(&s, 0, sizeof(s));
    s.rt = &rt;

    pthread_t t_modem, t_ui;
    assert(pthread_create(&t_modem, NULL, modem_producer_thread, &s) == 0);
    assert(pthread_create(&t_ui, NULL, ui_producer_thread, &s) == 0);

    int16_t pcm[480 * 2];
    QcomFuxiAudioPlan plan;
    while (__atomic_load_n(&s.modem_posted, __ATOMIC_RELAXED) < 360u ||
           __atomic_load_n(&s.ui_posted, __ATOMIC_RELAXED) < 360u ||
           qcom_fuxi_audio_pending_commands(&rt) > 0u) {
        assert(qcom_fuxi_audio_step(&rt, false, false, false, &plan) == 0);
        if (plan.want_pcm_output) {
            qcom_fuxi_audio_render_period(&rt, NULL, 2u, 4096u, 0u, 32768u, pcm, 480u);
        }
        s.consumer_steps++;
        sched_yield();
    }

    assert(pthread_join(t_modem, NULL) == 0);
    assert(pthread_join(t_ui, NULL) == 0);

    /* Final drain & deterministic cleanup to IDLE */
    assert(qcom_fuxi_audio_post_endpoint_active(&rt, QCOM_FUXI_EP_SPEAKER | QCOM_FUXI_EP_RECEIVER | QCOM_FUXI_EP_MIC, false) == 0);
    assert(qcom_fuxi_audio_post_voice_call_end(&rt) == 0);
    assert(qcom_fuxi_audio_step(&rt, false, false, false, &plan) == 0);
    assert(plan.voice_phase == VOICE_PHASE_IDLE);
    assert(!plan.want_pcm_output && !plan.want_pcm_input && !plan.want_mic_hw && !plan.voice_vcpm_active);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(ctrl.dai_mode == QCOM_CS35L41_DAI_I2S_16BIT_48K);
    assert(!tr.mic_enabled);
    assert(tr.wake_calls >= 720u);
    assert(rt.mic_enable_count > 0u && rt.mic_disable_count > 0u);
}

static void test_ringback_and_udivti3(void) {
    QcomVoiceRingback rb;
    qcom_voice_ringback_reset(&rb);

    int32_t max_on = 0;
    for (uint32_t f = 0u; f < QCOM_RINGBACK_ON_FRAMES; ++f) {
        const int16_t s = qcom_voice_ringback_next_i16(&rb);
        const int32_t a = s < 0 ? -(int32_t)s : (int32_t)s;
        if (a > max_on) max_on = a;
        if (f == 0u) assert(s == 0);
    }
    assert(max_on >= 1700 && max_on <= (int32_t)QCOM_RINGBACK_PEAK_I16);

    /* Silence window (4.0 s) must be exact zero */
    for (uint32_t f = QCOM_RINGBACK_ON_FRAMES; f < QCOM_RINGBACK_CYCLE_FRAMES; ++f) {
        assert(qcom_voice_ringback_next_i16(&rb) == 0);
    }
    /* Wraps back to frame 0 */
    assert(rb.frame == 0u);

    /* Test freestanding 128-bit unsigned division */
    assert(qcom_fuxi_udivti3(0u, 0u) == 0u);
    assert(qcom_fuxi_udivti3(1000000u, 250u) == 4000u);
    const qcom_u128 big = ((qcom_u128)1u << 80) + 123456789u;
    assert(qcom_fuxi_udivti3(big, (qcom_u128)1u << 40) == ((qcom_u128)1u << 40));
}

int main(void) {
    test_cs35l41_init_routes_and_dai();
    test_normal_pcm_and_voice_vcpm();
    test_ringback_auto_enable_and_step_arbitration();
    test_cmd_queue_bounds_and_validation();
    test_multithreaded_command_queue_stress();
    test_ringback_and_udivti3();
    printf("test_cs35l41_audio: ALL PASSED\n");
    return 0;
}
