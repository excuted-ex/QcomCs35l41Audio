# QcomCs35l41Audio

Pure-kernel SM8550 (`fuxi`) dual Cirrus Logic CS35L41 amplifier and AudioReach/GPR/VCPM audio runtime library (zero userspace CoreAudio HAL plugins).

## Verified Xiaomi 13 (`fuxi` / `Tutu`) Hardware & Routing

Verified directly from stock Xiaomi 13 live DTBO/DT, `odm/etc/audio/sku_kalama/{mixer_paths_overlay_static,resourcemanager_kalama_mtp}.xml`, and `odm/etc/acdbdata/Tutu/Tutu_acdb_cal.acdb`:

- **Amps**: Dual CS35L41 on QUP2 SE0 I2C (`0x00880000`, SDA GPIO 0, SCL GPIO 1), Secondary LPAIF (`GPIO 121..124`, `tdm1_{clk,din,ws,dout}` -> `i2s1_{sck,data0,ws,data1}`), boost `1000 nH / 15 uF / 4000 mA`.
  - `0x42` ("T", Top / Left / Receiver): RST GPIO 182, IRQ GPIO 98, slot 0.
  - `0x40` ("B", Bottom / Right): RST GPIO 183, IRQ GPIO 99, slot 1.
  - DAI modes: Secondary MI2S (`16-bit`, `1.536 MHz`, PLL `0x1B`, FS_MON `52/84`) for normal PCM/ringback, and stock Secondary TDM (`4x32-bit`, `24-bit WL`, DSP_A, `6.144 MHz`, PLL `0x28`, FS_MON `16/24`) for VCPM cellular voice.
- **Routes (`QcomCs35l41Route`)**:
  - `EARPIECE_HANDSET`: `TLMM GPIO 68` (`rcv_gpio_high`) HIGH, `0x40` off, `0x42` enabled (`DAC_PCM1_SRC = ASPRX1`, `AMP PCM Gain = 13`).
  - `SPEAKER_STEREO` / `SPEAKERPHONE`: `TLMM GPIO 68` (`rcv_gpio_low`) LOW, `0x42` + `0x40` enabled (`AMP PCM Gain = 18`).
- **Voice Call VCPM & Arbitration (`QcomFuxiAudioRt`)**:
  - **Verified `Tutu_acdb_cal.acdb` voice anchors**:
    - Handset RX Dev `0xB000016A` (`PCM_TDM_SINK 0x0700100E`, IID `0x4120`, slot mask `0x1`), RX PP `0xB0000045` (`MFC 0x465B`); Handset Mic TX Dev `0xB0000039` (`CODEC_DMA_SOURCE 0x07001024`, IID `0x43AF`).
    - Speakerphone RX Dev `0xB0000002` (`PCM_TDM_SINK 0x0700100E`, IID `0x4433`, slot mask `0x3`), RX PP `0xB0000043` (`MFC 0x448D`); Speaker Mic TX Dev `0xB0000003` (`CODEC_DMA_SOURCE 0x07001024`, IID `0x43AD`).
    - Shared streams: RX `0xB0000040` (`VOC_DEC 0x41B3`), TX `0xB000003F` (`VOC_ENC 0x41AE`).
  - **Thread-safe command queue (`qcom_fuxi_audio_post_*` -> `qcom_fuxi_audio_step`)**: Modem and `NativeIOA2Audio` callback threads enqueue transitions under a freestanding spinlock (or board `queue_lock`/`queue_unlock`) and wake the single audio worker thread (`wake`), preventing races on I2C, GPR, and WCD9385 mic state.
  - **Complete ACDB v2 voice graphs**: each route opens its full stock Tutu ACDB graph (RX handset/speaker 5 subgraphs, TX handset/speaker 3 subgraphs) via the board transport's out-of-band `GRAPH_OPEN` callback, followed by the matching ACDB non-persistent calibration (`APM_SET_CFG`), the per-subgraph persistent VCPM `CAL_TABLE` registrations (`APM_REGISTER_CFG`), VCPM VSID/TX-channel/calibration-keys + TDM/CODEC_DMA interface configs, and full-graph `SUB_GRAPH_LIST` prepare/start/stop (with full close payload including connections). The board payloads live in `package/FuxiVoiceGraphData.h` (main repo); the library stays payload-agnostic.
  - **Voice state machine**:
    - `VOICE_PHASE_LOCAL_RINGBACK`: 48 kHz 450 Hz integer ringback (`QcomVoiceRingback.h`), auto-enabling receiver PCM output (`plan.want_pcm_output = true`) even when CoreAudio `receiver_running == 0`.
    - `VOICE_PHASE_EARLY_MEDIA`: RX-only complete ACDB voice graph (WCD9385 mic muted); stale `local_ringback(false)` / `early_media(false)` events cannot tear down upgraded calls.
    - `VOICE_PHASE_DUPLEX`: Dual-SIM VSID (`0x11c05000` / `0x11dc5000`) via APM `SET_CFG` (`0x080011bc`, `0x08001310`, `0x0800116b`, `0x0800101b`, `0x08001063`), valid VCPM calibration keys (EVS/SWB/volume/BWE/LTE/vol-boost), automatic WCD9385 `mic_set_path` enable/mute (even when `mic_running == 0`), and mid-call `handset` ↔ `speakerphone` switching by stopping/closing the old route's full graph pair and opening the new route's ACDB graphs.

## Verification

```bash
./scripts/run_host_tests.sh
python3 tools/extract_acdb_voice.py --verify-tutu <Tutu_acdb_cal.acdb>
```
