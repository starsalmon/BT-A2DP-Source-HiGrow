#include <Arduino.h>
#include <math.h>

#include "esp_log.h"
#include "driver/i2s.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"

#include "BluetoothA2DPSource.h"
#include "BluetoothA2DPCommon.h"
#include "BluetoothA2DPSink.h"
#include "options.h"
#include "driver/gpio.h"
#include "esp_avrc_api.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_bt.h"
#include "esp_heap_caps.h"
#include <Preferences.h>

static constexpr int kSampleRateHz = A2DP_SAMPLE_RATE_HZ;

// -------- Control UART (ProS3 <-> HiGrow) --------
// A simple line-based command protocol so the ProS3 can control BT connect/sleep.
// Default pins are chosen to work with your stated availability:
// - TX can be any output-capable pin (default 13)
// - RX can be an input-only pin (default 39)
static constexpr size_t kPcmRingBytes = (size_t)PCM_RING_BYTES;

// fix13: the library's inquiry filter silently drops results that (a) lack the rendering/audio/
// telephony service bits in their Class of Device or (b) carry no EIR name, before our name
// callback is ever called. Log every result and match on name (EIR, else BDNAME property)
// regardless of CoD; CONNECT may also be given a MAC (aa:bb:cc:dd:ee:ff).
static bool parseMac(const char *s, uint8_t out[6]) {
  unsigned v[6];
  if (!s || sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) out[i] = (uint8_t)v[i];
  return true;
}
static bool hgNameMatch(const char *seen, const char *want);
class HgA2DPSource : public BluetoothA2DPSource {
 public:
  const char *targetName = "";
 protected:
  void filter_inquiry_scan_result(esp_bt_gap_cb_param_t *param) override {
    uint32_t cod = 0;
    int rssi = -129;
    uint8_t *eir = nullptr;
    char name[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = "";
    for (int i = 0; i < param->disc_res.num_prop; i++) {
      esp_bt_gap_dev_prop_t *pr = param->disc_res.prop + i;
      if (pr->type == ESP_BT_GAP_DEV_PROP_COD) cod = *(uint32_t *)pr->val;
      else if (pr->type == ESP_BT_GAP_DEV_PROP_RSSI) rssi = *(int8_t *)pr->val;
      else if (pr->type == ESP_BT_GAP_DEV_PROP_EIR) eir = (uint8_t *)pr->val;
      else if (pr->type == ESP_BT_GAP_DEV_PROP_BDNAME && pr->len > 0) {
        int n = pr->len < (int)sizeof(name) - 1 ? pr->len : (int)sizeof(name) - 1;
        memcpy(name, pr->val, n);
        name[n] = 0;
      }
    }
    if (eir) {
      uint8_t eirName[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = {0};
      if (get_name_from_eir(eir, eirName, nullptr) && eirName[0]) strncpy(name, (char *)eirName, sizeof(name) - 1);
    }
    const uint8_t *b = param->disc_res.bda;
    uint8_t mac[6];
    const bool macMatch = parseMac(targetName, mac) && memcmp(mac, b, 6) == 0;
    const bool match = macMatch || hgNameMatch(name, targetName);
    Serial.printf("[BT] found: %02x:%02x:%02x:%02x:%02x:%02x cod=0x%06x rssi=%d eir=%d name='%s'%s\n",
                  b[0], b[1], b[2], b[3], b[4], b[5], (unsigned)cod, rssi, eir ? 1 : 0, name,
                  match ? " [MATCH]" : "");
    if (!match || s_a2d_state == APP_AV_STATE_DISCOVERED) return;
    strncpy((char *)s_peer_bdname, name[0] ? name : targetName, ESP_BT_GAP_MAX_BDNAME_LEN);
    s_peer_bdname[ESP_BT_GAP_MAX_BDNAME_LEN] = 0;
    s_a2d_state = APP_AV_STATE_DISCOVERED;
    memcpy(peer_bd_addr, b, ESP_BD_ADDR_LEN);
    set_last_connection(peer_bd_addr);
    Serial.println("[BT] target found, cancelling discovery -> connect");
    esp_bt_gap_cancel_discovery();
  }
};
HgA2DPSource a2dp_source;
BluetoothA2DPSink a2dp_sink;

static const char *kTag = "BT_TX";

enum class BridgeOpMode : uint8_t { TX = 0, RX = 1 };
static BridgeOpMode s_opMode = BridgeOpMode::TX;
static bool s_rxSinkStarted = false;
static volatile uint32_t s_rxI2sWriteBytes = 0;
static uint32_t s_rxI2sSampleRateHz = 44100;
static volatile uint32_t s_rxI2sDropBytes = 0;  // fix9: PCM dropped instead of blocking the BT task
static bool s_i2sSlaveRxInstalled = false;
static char s_rxLocalName[64] = A2DP_RX_LOCAL_NAME;
static volatile uint8_t s_swVol = 127;  // 0..127 (AVRCP / UART VOL)
static char s_metaTitle[96] = "";
static char s_metaArtist[96] = "";
// fix11: album + track length (AVRCP attr 0x04 / 0x40) and play position / status.
static char s_metaAlbum[96] = "";
static volatile uint32_t s_trackLenMs = 0;     // 0 = unknown (some apps don't send it)
static volatile uint32_t s_posMs = 0;          // last reported play position
static volatile uint32_t s_posAtMs = 0;        // millis() when s_posMs was reported
static volatile int8_t s_playing = -1;         // -1 unknown, 0 paused/stopped, 1 playing
static volatile bool s_posDirty = false;       // POS changed since last UART POS line

static char s_sinkName[64] = A2DP_SINK_NAME;
static bool s_btStarted = false;
static char s_btStartedName[64] = "";  // fix12: target the running stack was started for
static uint32_t s_lastUseMs = 0;
static volatile bool s_shuttingDown = false;

#if USE_I2S_INPUT
static void i2s_reader_task(void *arg);
#endif

static void btStopGraceful(bool releaseMemory);
static void btStart(const char *name);

// fix10: internal DRAM heap stats (free / all-time min free / largest contiguous block).
// The BT host mallocs every inbound ACL packet; when that fails it asserts (hci_hal_h4.c:639).
static constexpr uint32_t kHeapCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
static void logHeap(const char *where) {
  Serial.printf("[HEAP] %s free=%u min=%u largest=%u\n", where,
                (unsigned)heap_caps_get_free_size(kHeapCaps),
                (unsigned)heap_caps_get_minimum_free_size(kHeapCaps),
                (unsigned)heap_caps_get_largest_free_block(kHeapCaps));
}

#if CTRL_UART_ENABLE
static HardwareSerial s_ctrlSerial(1);
static String s_ctrlLine;
#endif

static TaskHandle_t s_i2sTask = nullptr;
static volatile bool s_i2sTaskStopped = true;
#if USE_I2S_INPUT
static volatile bool s_i2sReaderStopRequested = false;
#endif

static void ctrlPrintln(const char *line) {
#if CTRL_UART_ENABLE
  if (line) s_ctrlSerial.println(line);
#endif
}

static void i2sSharedPinsSafeInput() {
  const int pins[] = {I2S_BCK_PIN, I2S_WS_PIN, I2S_DATA_OUT_PIN};
  for (int p : pins) {
    gpio_reset_pin((gpio_num_t)p);
    pinMode(p, INPUT);
    gpio_pullup_dis((gpio_num_t)p);
    gpio_pulldown_dis((gpio_num_t)p);
  }
}

static void sanitizeMetaField(char *dst, size_t dstLen) {
  if (!dst || dstLen == 0) return;
  for (size_t i = 0; dst[i] && i < dstLen; i++) {
    if (dst[i] == '\r' || dst[i] == '\n') dst[i] = ' ';
  }
}

// fix13: remote (phone) name in RX mode -> "PEER name=<name>" (new line type; older radios ignore it).
static char s_peerName[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = "";
static void publishPeerUart() {
#if CTRL_UART_ENABLE
  s_ctrlSerial.printf("PEER name=%s\n", s_peerName);
#endif
}

static void publishMetaUart() {
#if CTRL_UART_ENABLE
  if (s_metaTitle[0]) {
    Serial.printf("[RX] META title=%s\n", s_metaTitle);
    s_ctrlSerial.printf("META title=%s\n", s_metaTitle);
  }
  if (s_metaArtist[0]) {
    Serial.printf("[RX] META artist=%s\n", s_metaArtist);
    s_ctrlSerial.printf("META artist=%s\n", s_metaArtist);
  }
  if (s_metaAlbum[0]) {
    s_ctrlSerial.printf("META album=%s\n", s_metaAlbum);
  }
#endif
}

// fix11: elapsed position now (extrapolated while playing), clamped to the track length.
static uint32_t posNowMs() {
  uint32_t p = s_posMs;
  if (s_playing == 1 && s_posAtMs) p += (uint32_t)(millis() - s_posAtMs);
  if (s_trackLenMs && p > s_trackLenMs) p = s_trackLenMs;
  return p;
}

// fix11: "POS <elapsed_ms> <total_ms> <playing 0/1>" (total 0 = unknown length).
static void publishPosUart() {
#if CTRL_UART_ENABLE
  s_ctrlSerial.printf("POS %u %u %d\n", (unsigned)posNowMs(), (unsigned)s_trackLenMs,
                      (s_playing == 1) ? 1 : 0);
#endif
  s_posDirty = false;
}

static void clearTrackExtras() {
  s_metaAlbum[0] = '\0';
  s_trackLenMs = 0;
  s_posMs = 0;
  s_posAtMs = 0;
  s_playing = -1;
  s_posDirty = false;
}

static void setMetaTitle(const char *t) {
  if (!t) return;
  strlcpy(s_metaTitle, t, sizeof(s_metaTitle));
  sanitizeMetaField(s_metaTitle, sizeof(s_metaTitle));
  publishMetaUart();
}

static void setMetaArtist(const char *a) {
  if (!a) return;
  strlcpy(s_metaArtist, a, sizeof(s_metaArtist));
  sanitizeMetaField(s_metaArtist, sizeof(s_metaArtist));
  publishMetaUart();
}

// fix11: album / length only go out when they change (STATUS replay covers late joiners), so
// the 15 s metadata refresh doesn't add UART lines or ProS3 redraws.
static void setMetaAlbum(const char *a) {
  if (!a) return;
  char tmp[sizeof(s_metaAlbum)];
  strlcpy(tmp, a, sizeof(tmp));
  sanitizeMetaField(tmp, sizeof(tmp));
  if (strcmp(tmp, s_metaAlbum) == 0) return;
  strlcpy(s_metaAlbum, tmp, sizeof(s_metaAlbum));
  Serial.printf("[RX] META album=%s\n", s_metaAlbum);
#if CTRL_UART_ENABLE
  s_ctrlSerial.printf("META album=%s\n", s_metaAlbum);
#endif
}

static void setTrackLen(const char *msText) {
  if (!msText) return;
  const uint32_t ms = (uint32_t)strtoul(msText, nullptr, 10);
  if (ms == s_trackLenMs) return;
  s_trackLenMs = ms;
  Serial.printf("[RX] track length=%u ms\n", (unsigned)ms);
  s_posDirty = true;
}

static void requestAvrcMetadata() {
  if (!s_rxSinkStarted) return;
  // fix9: only with AVRCP connected, and at most once per 3 s (was: every STATUS poll + audio
  // start + track change + 15 s poll, all with the same transaction label, often in a burst).
  if (!a2dp_sink.is_avrc_connected()) return;
  static uint32_t s_lastMetaReqMs = 0;
  const uint32_t nowMs = millis();
  if (s_lastMetaReqMs != 0 && (uint32_t)(nowMs - s_lastMetaReqMs) < 3000UL) return;
  s_lastMetaReqMs = nowMs | 1u;
  const uint8_t mask = ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST | ESP_AVRC_MD_ATTR_ALBUM |
                       ESP_AVRC_MD_ATTR_PLAYING_TIME;  // fix11: + album, length
  const esp_err_t err =
      esp_avrc_ct_send_metadata_cmd(APP_RC_CT_TL_GET_META_DATA, mask);
  Serial.printf("[RX] META request mask=0x%02x err=%d\n", (unsigned)mask, (int)err);
}

#if USE_I2S_INPUT
static bool ringAlloc();
static void ringFree();
#endif

static void i2sSlaveRxStop() {
#if USE_I2S_INPUT
  if (s_i2sTask != nullptr || s_i2sSlaveRxInstalled) {
    s_i2sReaderStopRequested = true;
    if (s_i2sSlaveRxInstalled) {
      i2s_stop(I2S_NUM_0);
    }
    const uint32_t t0 = millis();
    while (s_i2sTask != nullptr && (millis() - t0) < 2000) {
      delay(10);
    }
    s_i2sReaderStopRequested = false;
    if (s_i2sTask != nullptr) {
      Serial.println("[I2S] reader task stop timeout; forcing delete");
      vTaskDelete(s_i2sTask);
      s_i2sTask = nullptr;
      s_i2sTaskStopped = true;
    }
  }
  if (s_i2sSlaveRxInstalled) {
    i2s_driver_uninstall(I2S_NUM_0);
    s_i2sSlaveRxInstalled = false;
  }
  ringFree();  // fix10: reader task is gone; give the 64 KB back for RX / BT
#endif
  i2sSharedPinsSafeInput();
}

static bool i2sSlaveRxStart() {
#if !USE_I2S_INPUT
  return false;
#else
  if (s_i2sSlaveRxInstalled && s_i2sTask != nullptr) return true;
  if (s_i2sSlaveRxInstalled) {
    i2s_driver_uninstall(I2S_NUM_0);
    s_i2sSlaveRxInstalled = false;
  }
  if (!ringAlloc()) return false;  // fix10: TX PCM ring lives on the heap only while in TX

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_RX);
  cfg.sample_rate = kSampleRateHz;
  cfg.bits_per_sample = (I2S_IN_BITS == 32) ? I2S_BITS_PER_SAMPLE_32BIT : I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0;

  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) {
    ringFree();
    return false;
  }

  i2s_pin_config_t pins = {};
  pins.bck_io_num = I2S_BCK_PIN;
  pins.ws_io_num = I2S_WS_PIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = I2S_DATA_IN_PIN;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    ringFree();
    return false;
  }

  s_i2sSlaveRxInstalled = true;
  s_i2sTaskStopped = false;
  xTaskCreatePinnedToCore(i2s_reader_task, "i2s_reader", 4096, nullptr, 2, &s_i2sTask, 1);
  return true;
#endif
}

static bool s_i2sMasterTxInstalled = false;

static bool i2sMasterTxStart(uint32_t sampleRateHz) {
  if (s_i2sMasterTxInstalled) return true;

  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = (int)sampleRateHz;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;

  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) return false;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = I2S_BCK_PIN;
  pins.ws_io_num = I2S_WS_PIN;
  pins.data_out_num = I2S_DATA_OUT_PIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }
  i2s_zero_dma_buffer(I2S_NUM_0);
  i2s_start(I2S_NUM_0);
  s_i2sMasterTxInstalled = true;
  return true;
}

static void i2sMasterTxStop() {
  if (!s_i2sMasterTxInstalled) return;
  i2s_stop(I2S_NUM_0);
  delay(20);
  i2s_driver_uninstall(I2S_NUM_0);
  s_i2sMasterTxInstalled = false;
  i2sSharedPinsSafeInput();
}

static void applySwVolume(int16_t *lr, size_t nSamples) {
  if (s_swVol >= 127) return;
  if (s_swVol == 0) {
    memset(lr, 0, nSamples * sizeof(int16_t));
    return;
  }
  for (size_t i = 0; i < nSamples; i++) {
    int32_t v = ((int32_t)lr[i] * (int32_t)s_swVol) / 127;
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    lr[i] = (int16_t)v;
  }
}

static void rxStreamToI2s(const uint8_t *data, uint32_t len) {
  if (!data || len < 4 || !s_rxSinkStarted || !s_i2sMasterTxInstalled) return;
  const size_t frames = len / 4;
  static int32_t slotBuf[512 * 2];
  const size_t maxFrames = sizeof(slotBuf) / (2 * sizeof(int32_t));
  // fix9: this runs in the Bluedroid A2DP data callback (BT stack task). Never block it
  // indefinitely: a stalled/slow I2S (or the phone's start-of-stream burst) used to park the
  // BT task in i2s_write(portMAX_DELAY), starving AVDTP/L2CAP signalling -> phone drops the
  // link right as audio starts while the HiGrow still believes it is connected.
  const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(40);
  size_t off = 0;
  while (off < frames) {
    const size_t chunk = min(frames - off, maxFrames);
    int16_t tmp[512 * 2];
    memcpy(tmp, data + off * 4, chunk * 4);
    applySwVolume(tmp, chunk * 2);
    for (size_t i = 0; i < chunk * 2; i++) {
#if I2S_32BIT_USE_MSB16
      slotBuf[i] = ((int32_t)tmp[i]) << 16;
#else
      slotBuf[i] = (int32_t)(uint16_t)tmp[i];
#endif
    }
    size_t written = 0;
    const TickType_t nowT = xTaskGetTickCount();
    const TickType_t wait = (nowT < deadline) ? (deadline - nowT) : 0;
    i2s_write(I2S_NUM_0, slotBuf, chunk * 8, &written, wait);
    s_rxI2sWriteBytes += written;
    if (written < chunk * 8) { s_rxI2sDropBytes += (frames - off) * 4; break; }  // drop, don't stall BT
    off += chunk;
  }
}

static void rxSinkStop() {
  if (!s_rxSinkStarted) return;
  s_rxSinkStarted = false;
  Serial.println("[RX] sink stop");
  // fix8: end(false). end(true) calls esp_bt_controller_mem_release(CLASSIC_BT) and sets
  // is_start_disabled, so any later sink/source start in this awake session silently failed
  // (HiGrow reported "rx bt=1" but was unconnectable until a reset).
  a2dp_sink.end(false);
  delay(50);
  i2sMasterTxStop();
}

static bool rxSinkAlive() {
  return s_rxSinkStarted && esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED;
}

static bool rxSinkStart(const char *name) {
  if (!name || !name[0]) name = s_rxLocalName;
  // fix8: MODE RX while the sink is already running (same name) must not restart it
  // (that drops the phone). Just confirm.
  if (s_opMode == BridgeOpMode::RX && rxSinkAlive() && strcmp(name, s_rxLocalName) == 0) {
    Serial.println("[RX] sink already running; MODE RX is a no-op");
    return true;
  }
  strlcpy(s_rxLocalName, name, sizeof(s_rxLocalName));

  rxSinkStop();
  btStopGraceful(false);   // fix8: keep BT memory so the sink can start
  i2sSlaveRxStop();

  s_rxI2sWriteBytes = 0;
  s_metaTitle[0] = s_metaArtist[0] = '\0';
  clearTrackExtras();
  if (!i2sMasterTxStart(44100)) {
    Serial.println("[RX] I2S master TX install failed");
    return false;
  }
  Serial.printf("[RX] I2S master TX bck=%d ws=%d dout=%d sr=%u 32bit_slots\n",
                I2S_BCK_PIN, I2S_WS_PIN, I2S_DATA_OUT_PIN, (unsigned)s_rxI2sSampleRateHz);

  a2dp_sink.set_avrc_metadata_attribute_mask(ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST |
                                             ESP_AVRC_MD_ATTR_ALBUM | ESP_AVRC_MD_ATTR_PLAYING_TIME);
  a2dp_sink.set_stream_reader(rxStreamToI2s, false);
  a2dp_sink.set_peer_name_callback([](char *name) {
    strncpy(s_peerName, name ? name : "", sizeof(s_peerName) - 1);
    s_peerName[sizeof(s_peerName) - 1] = '\0';
    for (char *c = s_peerName; *c; c++) if (*c == '\r' || *c == '\n') *c = ' ';
    Serial.printf("[RX] peer name='%s'\n", s_peerName);
    publishPeerUart();
  });
  a2dp_sink.set_on_connection_state_changed(
      [](esp_a2d_connection_state_t state, void *) {
        Serial.printf("[RX] A2DP conn %s\n", (state == ESP_A2D_CONNECTION_STATE_CONNECTED) ? "CONNECTED"
                          : (state == ESP_A2D_CONNECTION_STATE_CONNECTING) ? "CONNECTING"
                          : (state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) ? "DISCONNECTING"
                          : "DISCONNECTED");
        if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
          // fix8: drop -> forget stale metadata and be connectable/discoverable again.
          s_metaTitle[0] = s_metaArtist[0] = '\0';
  clearTrackExtras();
          // fix9: no esp_bt_gap_set_scan_mode() here; the library already sets connectable on
          // DISCONNECTED (and handles its reconnect attempts), and forcing it raced that logic.
#if CTRL_UART_ENABLE
          s_ctrlSerial.println("META title=");
          s_ctrlSerial.println("META artist=");
          s_ctrlSerial.println("META album=");
          s_ctrlSerial.println("POS 0 0 0");
#endif
          s_peerName[0] = '\0';
          publishPeerUart();
        }
      },
      nullptr);
  a2dp_sink.set_on_audio_state_changed(
      [](esp_a2d_audio_state_t state, void *) {
        Serial.printf("[RX] A2DP audio %s\n",
                      (state == ESP_A2D_AUDIO_STATE_STARTED) ? "STARTED" : "STOPPED");
        if (state == ESP_A2D_AUDIO_STATE_STARTED) {
          requestAvrcMetadata();
        }
        // fix11: stream state as a fallback for play status (AVRCP status overrides it).
        const int8_t pl = (state == ESP_A2D_AUDIO_STATE_STARTED) ? 1 : 0;
        if (pl != s_playing) {
          s_posMs = posNowMs();
          s_posAtMs = millis();
          s_playing = pl;
          s_posDirty = true;
        }
      },
      nullptr);
  a2dp_sink.set_avrc_connection_state_callback([](bool connected) {
    Serial.printf("[RX] AVRC %s\n", connected ? "CONNECTED" : "DISCONNECTED");
    if (connected) requestAvrcMetadata();
  });
  a2dp_sink.set_avrc_rn_track_change_callback([](uint8_t *) {
    s_posMs = 0;                 // fix11: new track starts at 0; length comes with the metadata
    s_posAtMs = millis();
    s_posDirty = true;
    requestAvrcMetadata();
  });
  // fix11: AVRCP play status (playing / paused / stopped) and 1 s play-position notifications.
  // Both are registered by the library once the phone reports the capability; they are tiny
  // AVRCP packets (no heap growth), and the UART POS line is rate-limited in loop().
  a2dp_sink.set_avrc_rn_playstatus_callback([](esp_avrc_playback_stat_t st) {
    const int8_t pl = (st == ESP_AVRC_PLAYBACK_PLAYING) ? 1 : 0;
    s_posMs = posNowMs();
    s_posAtMs = millis();
    s_playing = pl;
    s_posDirty = true;
    Serial.printf("[RX] play status=%d\n", (int)st);
  });
  a2dp_sink.set_avrc_rn_play_pos_callback(
      [](uint32_t pos) {
        if (pos == 0xFFFFFFFFu) return;  // "no track selected"
        s_posMs = pos;
        s_posAtMs = millis();
        s_posDirty = true;
      },
      1);
  a2dp_sink.set_sample_rate_callback([](uint16_t rate) {
    s_rxI2sSampleRateHz = rate;
    // fix9: actually retune the I2S clock. Before, a 48 kHz SBC stream was played out at
    // 44.1 kHz, so data arrived ~9% faster than I2S drained it and the BT task backed up.
    if (s_i2sMasterTxInstalled) i2s_set_sample_rates(I2S_NUM_0, rate);
    Serial.printf("[RX] sample_rate=%u Hz\n", (unsigned)rate);
  });
  a2dp_sink.set_avrc_metadata_callback([](uint8_t id, const uint8_t *text) {
    if (!text || !text[0]) return;
    Serial.printf("[RX] AVRC metadata attr=0x%02x text='%s'\n", (unsigned)id, (const char *)text);
    if (id == ESP_AVRC_MD_ATTR_TITLE || id == 0x01) setMetaTitle((const char *)text);
    else if (id == ESP_AVRC_MD_ATTR_ARTIST || id == 0x02) setMetaArtist((const char *)text);
    else if (id == ESP_AVRC_MD_ATTR_ALBUM) setMetaAlbum((const char *)text);
    else if (id == ESP_AVRC_MD_ATTR_PLAYING_TIME) setTrackLen((const char *)text);
  });
  a2dp_sink.set_on_volumechange([](int v) {
    if (v < 0) v = 0;
    if (v > 127) v = 127;
    s_swVol = (uint8_t)v;
#if CTRL_UART_ENABLE
    s_ctrlSerial.printf("VOL %u\n", (unsigned)s_swVol);
#endif
  });
  a2dp_sink.set_volume(s_swVol);
  actual_bluetooth_a2dp_common = &a2dp_sink;  // fix14: see btStart()
  a2dp_sink.start(s_rxLocalName);
  if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
    Serial.println("[RX] sink start FAILED (BT stack not enabled) -> restarting HiGrow");
    s_ctrlSerial.println("ERR bt_dead restarting");
    delay(100);
    esp_restart();
  }
  s_rxSinkStarted = true;
  s_opMode = BridgeOpMode::RX;
  s_lastUseMs = millis();
  Serial.printf("[RX] sink started name='%s' vol=%u\n", s_rxLocalName, (unsigned)s_swVol);
  logHeap("rx_sink_started");
  return true;
}

static bool enterTxBridgeMode() {
  rxSinkStop();
  s_metaTitle[0] = s_metaArtist[0] = '\0';
  clearTrackExtras();
  s_opMode = BridgeOpMode::TX;
  if (!i2sSlaveRxStart()) {
    Serial.println("[TX] I2S slave RX restart failed");
    return false;
  }
  ctrlPrintln("OK MODE_TX");
  ctrlPrintln("BUS_HIGROW_RELEASED");
  return true;
}

// The ProS3 can switch stream sample rates (podcasts are often 48kHz).
// A2DP (SBC) output in this project is fixed to kSampleRateHz, so when the input
// rate differs we resample into the PCM ring buffer to avoid pitch shift/clicks.
static volatile uint32_t s_inPcmHz = (uint32_t)kSampleRateHz;

#if USE_I2S_INPUT
// Forward declaration: ring_write is defined below, but used by the resampler helper.
static void ring_write(const uint8_t *data, size_t len);

static uint32_t s_rs_inHz = 0;
static uint32_t s_rs_phase_q16 = 0;  // Q16.16 position in input frames (index 0 is prev sample)
static uint32_t s_rs_step_q16 = 0;   // Q16.16 input-frames per output-frame
static int16_t s_rs_prevL = 0;
static int16_t s_rs_prevR = 0;
static bool s_rs_hasPrev = false;

static inline void resamplerReset(uint32_t inHz) {
  s_rs_inHz = inHz;
  s_rs_phase_q16 = 0;
  s_rs_step_q16 = (uint32_t)(((uint64_t)inHz << 16) / (uint64_t)kSampleRateHz);
  s_rs_prevL = 0;
  s_rs_prevR = 0;
  s_rs_hasPrev = false;
}

static inline void ring_write_pcm_44k1(int16_t* interleavedLR, size_t frames, uint32_t inHz) {
  if (!interleavedLR || frames == 0) return;
  // Only handle the two rates we care about today.
  if (inHz != 44100u && inHz != 48000u) inHz = 44100u;

  // Fast path: already at the encoder rate.
  if (inHz == (uint32_t)kSampleRateHz) {
    ring_write(reinterpret_cast<const uint8_t*>(interleavedLR), frames * 4);
    return;
  }

  // Downsample 48k -> 44.1k with simple linear interpolation.
  if (s_rs_inHz != inHz || s_rs_step_q16 == 0) {
    resamplerReset(inHz);
  }

  // Initialize prev sample on first block so interpolation has a stable starting point.
  if (!s_rs_hasPrev) {
    s_rs_prevL = interleavedLR[0];
    s_rs_prevR = interleavedLR[1];
    s_rs_hasPrev = true;
  }

  const uint32_t maxPhase = (uint32_t)frames << 16; // idx in [0..frames-1] valid, idx+1 in [1..frames]
  size_t outFrames = 0;

  // Output buffer (int16 interleaved L/R). Sized for the largest chunk we read (4096 bytes => 1024 frames).
  static int16_t s_out[2048];

  while (s_rs_phase_q16 < maxPhase && (outFrames + 1) < frames && (outFrames * 2 + 1) < (sizeof(s_out) / sizeof(s_out[0]))) {
    const uint32_t idx = (s_rs_phase_q16 >> 16);
    const uint32_t frac = (s_rs_phase_q16 & 0xFFFFu);

    int16_t l0 = 0, r0 = 0, l1 = 0, r1 = 0;
    if (idx == 0) {
      l0 = s_rs_prevL;
      r0 = s_rs_prevR;
      l1 = interleavedLR[0];
      r1 = interleavedLR[1];
    } else {
      const size_t i0 = (size_t)(idx - 1) * 2;
      const size_t i1 = (size_t)(idx) * 2;
      l0 = interleavedLR[i0 + 0];
      r0 = interleavedLR[i0 + 1];
      l1 = interleavedLR[i1 + 0];
      r1 = interleavedLR[i1 + 1];
    }

    const int32_t dl = (int32_t)l1 - (int32_t)l0;
    const int32_t dr = (int32_t)r1 - (int32_t)r0;
    const int32_t lo = (int32_t)l0 + (int32_t)((dl * (int32_t)frac) >> 16);
    const int32_t ro = (int32_t)r0 + (int32_t)((dr * (int32_t)frac) >> 16);

    s_out[outFrames * 2 + 0] = (int16_t)lo;
    s_out[outFrames * 2 + 1] = (int16_t)ro;
    outFrames++;

    s_rs_phase_q16 += s_rs_step_q16;
  }

  // Carry phase forward to the next block and keep the last input frame as "prev".
  s_rs_phase_q16 = (s_rs_phase_q16 >= maxPhase) ? (s_rs_phase_q16 - maxPhase) : 0u;
  s_rs_prevL = interleavedLR[(frames - 1) * 2 + 0];
  s_rs_prevR = interleavedLR[(frames - 1) * 2 + 1];
  s_rs_hasPrev = true;

  ring_write(reinterpret_cast<const uint8_t*>(s_out), outFrames * 4);
}
#endif

static bool hgNameMatch(const char *seen, const char *want) {
  if (!seen || !want) return false;
  while (*want == ' ') want++;
  while (*seen == ' ') seen++;
  size_t n = strlen(want);
  while (n && want[n - 1] == ' ') n--;
  if (!n) return false;
  return strncasecmp(seen, want, n) == 0;
}

static bool namePrefixMatchI(const char *ssid, const char *want) {
  if (!ssid || !ssid[0] || !want || !want[0]) return false;
  for (size_t i = 0; want[i]; i++) {
    const char a = (char)tolower((unsigned char)ssid[i]);
    const char b = (char)tolower((unsigned char)want[i]);
    if (a != b) return false;
  }
  return true;
}

// Default behavior: do NOT auto-connect on boot. Wait for UART command.
#ifndef AUTO_CONNECT_ON_BOOT
#define AUTO_CONNECT_ON_BOOT 0
#endif

// Auto-sleep if idle (no BT started, no UART activity) for this long.
#ifndef AUTO_SLEEP_IDLE_MS
#define AUTO_SLEEP_IDLE_MS 30000UL
#endif

static void logBoth(const char *msg) {
  Serial.println(msg);
#if CTRL_UART_ENABLE
  s_ctrlSerial.println(msg);
#endif
}

static void btStopGraceful(bool releaseMemory) {
  if (!s_btStarted) return;
  Serial.println("[BT] stopping...");
  // Best-effort disconnect. Some speakers will still show "connected" until their own timeout
  // if we hard-power-off without a clean disconnect.
  if (a2dp_source.is_connected()) {  // fix13: set_connected(false) on a never-connected link crashed in btc_av
    a2dp_source.set_connected(false);
    delay(250);
  }
  a2dp_source.end(releaseMemory);
  s_btStarted = false;
  s_btStartedName[0] = '\0';
  Serial.println("[BT] stopped");
  s_lastUseMs = millis();
}

// fix12: TX connect reliability.
// - The radio re-sends CONNECT about every 60 s while conn=0. Restarting the stack each time aborted any
//   inquiry/pairing in progress, so a repeat CONNECT for the same name while BT is running is a no-op.
// - First BT start in TX: release the 64 KB PCM ring (stop I2S slave RX) *before* Bluedroid/A2DP
//   init, then re-take it. fix10 took the ring at boot, ahead of BT init, carving the largest
//   internal block out from under the BT stack.
// - Auto-reconnect to the last sink (fast path); the saved peer is cleared when the target name changes.
static void btPrepareTarget(const char *name) {
  Preferences prefs;
  if (prefs.begin("hgtx", false)) {
    String last = prefs.getString("name", "");
    if (!last.equalsIgnoreCase(name)) {
      Serial.printf("[BT] target changed '%s' -> '%s': clearing saved peer\n", last.c_str(), name);
      a2dp_source.clean_last_connection();
      prefs.putString("name", name);
    }
    prefs.end();
  } else {
    Serial.println("[BT] prefs open failed: clearing saved peer");
    a2dp_source.clean_last_connection();
  }
  a2dp_source.targetName = s_sinkName;
  a2dp_source.set_auto_reconnect(true);
}

static void btStart(const char *name) {
  if (!name || !name[0]) return;
  if (s_btStarted) {
    if (strcasecmp(s_btStartedName, name) == 0) {
      Serial.printf("[BT] already running for '%s' (conn=%d), not restarting\n", name,
                    (int)a2dp_source.is_connected());
      s_lastUseMs = millis();
      return;
    }
    // Different target: clean restart to re-scan from scratch.
    btStopGraceful(false);
    delay(150);
  }
  btPrepareTarget(name);
  const bool txI2s = (s_opMode == BridgeOpMode::TX) && s_i2sSlaveRxInstalled;
  if (txI2s) i2sSlaveRxStop();  // frees the PCM ring so BT init gets the big block
  logHeap("bt_pre_start");
  Serial.printf("[BT] starting, target='%s'\n", name);
  // fix14 ROOT CAUSE: the library's app task dispatches via the global actual_bluetooth_a2dp_common,
  // which each A2DP object's constructor overwrites. a2dp_sink is constructed after a2dp_source,
  // so the source's BtAppT ran the *sink's* handler (queue null -> "app_task_queue is null" forever):
  // STACK_UP never ran, discovery never started, TX could never connect. Point it at the active object.
  actual_bluetooth_a2dp_common = &a2dp_source;
  a2dp_source.start(name);
  s_btStarted = true;
  strncpy(s_btStartedName, name, sizeof(s_btStartedName) - 1);
  s_btStartedName[sizeof(s_btStartedName) - 1] = '\0';
  Serial.printf("[BT] bluedroid status=%d (2=enabled)\n", (int)esp_bluedroid_get_status());
  logHeap("bt_post_start");
  if (txI2s && !i2sSlaveRxStart()) Serial.println("[TX] I2S slave RX restart after BT start FAILED");
  s_lastUseMs = millis();
}

static void enterDeepSleep() {
#if WAKE_LEVEL == 0
  // Active-low wake line (April: Feather GPIO7 -> Node GPIO0). If it is low right now (nodeflash /
  // bench), EXT0 would wake us immediately: do not sleep, retry on the next idle timeout.
  pinMode(WAKE_PIN, INPUT);
  if (digitalRead(WAKE_PIN) == LOW) {
    delay(20);
    if (digitalRead(WAKE_PIN) == LOW) {
      Serial.printf("[SLEEP] GPIO%d is low; staying awake\n", WAKE_PIN);
      s_lastUseMs = millis();
      return;
    }
  }
#endif
  Serial.println("[SLEEP] preparing deep sleep");
  s_shuttingDown = true;
  rxSinkStop();
  btStopGraceful(true);
  i2sSlaveRxStop();
  i2sMasterTxStop();
  i2sSharedPinsSafeInput();   // shared I2S nets must not stay driven while we sleep

  // Configure ext0 wake on WAKE_PIN (RTC GPIO).
  const gpio_num_t wakeGpio = (gpio_num_t)WAKE_PIN;
  rtc_gpio_deinit(wakeGpio);
#if defined(COMPANION_BOARD_NODEMCU32S)
  rtc_gpio_init(wakeGpio);
  rtc_gpio_set_direction(wakeGpio, RTC_GPIO_MODE_INPUT_ONLY);
#else
  pinMode(WAKE_PIN, INPUT);
#endif
#if WAKE_LEVEL == 0
  // Active low: RTC pull-up keeps it high (April also has the board's external 10k boot pull-up).
  rtc_gpio_pulldown_dis(wakeGpio);
  rtc_gpio_pullup_en(wakeGpio);
#else
  // Active high: keep it from floating.
  rtc_gpio_pulldown_en(wakeGpio);
  rtc_gpio_pullup_dis(wakeGpio);
#endif
  esp_sleep_enable_ext0_wakeup(wakeGpio, WAKE_LEVEL);

  Serial.printf("[SLEEP] deep sleep, wake on GPIO%d=%d\n", WAKE_PIN, WAKE_LEVEL);
  Serial.flush();
#if CTRL_UART_ENABLE
  s_ctrlSerial.flush();       // let "OK sleep" out before the UART goes away
#endif
  delay(50);
  esp_deep_sleep_start();
}

#if USE_I2S_INPUT
// fix10: the TX PCM ring (PCM_RING_BYTES, 64 KB) used to be a static array, i.e. 64 KB of DRAM
// held permanently, also in RX mode where the A2DP sink + Bluedroid need that heap. It is now
// malloc'd when TX (I2S slave RX) starts and freed when it stops. See ringAlloc()/ringFree().
static uint8_t *s_ring = nullptr;
static size_t s_ringCap = 0;
static size_t s_ring_r = 0;
static size_t s_ring_w = 0;
static size_t s_ring_fill = 0;
static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t s_i2s_read_calls = 0;
static uint32_t s_i2s_read_bytes = 0;
static uint32_t s_i2s_zero_reads = 0;
static uint32_t s_i2s_err_reads = 0;
static int s_i2s_last_err = 0;
static uint32_t s_ring_overrun_bytes = 0;
static uint32_t s_ring_underrun_bytes = 0;
static uint32_t s_a2dp_cb_calls = 0;
static volatile uint32_t s_a2dp_cb_raw = 0;  // diag: every library call, before guards
static volatile int32_t s_a2dp_cb_lastLen = 0;
static uint32_t s_pcm_peak = 0;
static uint32_t s_pcm_dc_abs = 0;

static void ring_write(const uint8_t *data, size_t len) {
  if (len == 0) return;
  portENTER_CRITICAL(&s_ring_mux);
  if (!s_ring) {
    portEXIT_CRITICAL(&s_ring_mux);
    return;
  }

  // If overflow, drop oldest data to make room.
  if (len > s_ringCap) {
    data += (len - s_ringCap);
    len = s_ringCap;
  }
  if (len > (s_ringCap - s_ring_fill)) {
    const size_t need = len - (s_ringCap - s_ring_fill);
    s_ring_r = (s_ring_r + need) % s_ringCap;
    s_ring_fill -= need;
    s_ring_overrun_bytes += need;
  }

  const size_t first = min(len, s_ringCap - s_ring_w);
  memcpy(&s_ring[s_ring_w], data, first);
  const size_t rem = len - first;
  if (rem) memcpy(&s_ring[0], data + first, rem);

  s_ring_w = (s_ring_w + len) % s_ringCap;
  s_ring_fill += len;

  portEXIT_CRITICAL(&s_ring_mux);
}

static size_t ring_read(uint8_t *out, size_t len) {
  if (len == 0) return 0;
  size_t got = 0;

  portENTER_CRITICAL(&s_ring_mux);
  if (!s_ring) {  // fix10: not in TX mode (ring not allocated) -> silence
    portEXIT_CRITICAL(&s_ring_mux);
    memset(out, 0, len);
    return len;
  }
  got = min(len, s_ring_fill);

  const size_t first = min(got, s_ringCap - s_ring_r);
  memcpy(out, &s_ring[s_ring_r], first);
  const size_t rem = got - first;
  if (rem) memcpy(out + first, &s_ring[0], rem);

  s_ring_r = (s_ring_r + got) % s_ringCap;
  s_ring_fill -= got;
  portEXIT_CRITICAL(&s_ring_mux);

  if (got < len) {
    memset(out + got, 0, len - got);
    s_ring_underrun_bytes += (len - got);
  }
  return len;
}

// fix10: allocate the TX ring from the largest internal DRAM block. Full PCM_RING_BYTES when it
// fits (always at boot, before BT starts); otherwise halve down to 16 KB rather than fail TX.
static bool ringAlloc() {
  if (s_ring) return true;
  size_t want = kPcmRingBytes;
  uint8_t *p = nullptr;
  while (want >= 16 * 1024) {
    if (heap_caps_get_largest_free_block(kHeapCaps) >= want) {
      p = (uint8_t *)heap_caps_malloc(want, kHeapCaps);
      if (p) break;
    }
    want /= 2;
  }
  if (!p) {
    Serial.println("[TX] PCM ring alloc FAILED");
    logHeap("ring_alloc_fail");
    return false;
  }
  portENTER_CRITICAL(&s_ring_mux);
  s_ring = p;
  s_ringCap = want;
  s_ring_r = s_ring_w = s_ring_fill = 0;
  portEXIT_CRITICAL(&s_ring_mux);
  Serial.printf("[TX] PCM ring %u B allocated%s\n", (unsigned)want,
                (want < kPcmRingBytes) ? " (reduced)" : "");
  return true;
}

static void ringFree() {
  portENTER_CRITICAL(&s_ring_mux);
  uint8_t *p = s_ring;
  s_ring = nullptr;
  s_ringCap = 0;
  s_ring_r = s_ring_w = s_ring_fill = 0;
  portEXIT_CRITICAL(&s_ring_mux);
  if (p) {
    heap_caps_free(p);
    Serial.println("[TX] PCM ring freed");
  }
}

static void i2s_reader_task(void *) {
  s_i2sTaskStopped = false;
  static uint8_t tmp[4096];
  uint32_t last_nonzero_ms = millis();
  bool warned_no_i2s = false;
  while (true) {
    if (s_shuttingDown || s_i2sReaderStopRequested) {
      s_i2sTaskStopped = true;
      s_i2sTask = nullptr;
      vTaskDelete(nullptr);
    }
    if (!s_i2sSlaveRxInstalled) {
      s_i2sTaskStopped = true;
      s_i2sTask = nullptr;
      vTaskDelete(nullptr);
    }
    size_t bytes_read = 0;
    esp_err_t err = i2s_read(I2S_NUM_0, tmp, sizeof(tmp), &bytes_read, pdMS_TO_TICKS(100));
    s_i2s_read_calls++;
    if (err != ESP_OK) {
      s_i2s_err_reads++;
      s_i2s_last_err = (int)err;
    }
    if (bytes_read == 0) {
      s_i2s_zero_reads++;
      const uint32_t now = millis();
      if (!warned_no_i2s && (now - last_nonzero_ms) > 2000) {
        warned_no_i2s = true;
        Serial.println("[I2S] No I2S data (likely missing BCLK/WS). Check wiring/pins/ground and that the source is outputting I2S.");
      }
    } else {
      last_nonzero_ms = millis();
      if (warned_no_i2s) {
        warned_no_i2s = false;
        Serial.println("[I2S] I2S data resumed.");
      }
    }
    if (err == ESP_OK && bytes_read) {
      if (I2S_IN_BITS == 16) {
        bytes_read &= ~((size_t)3); // 4 bytes per stereo 16-bit frame
        if (bytes_read) {
          s_i2s_read_bytes += bytes_read;

          const int16_t *s = reinterpret_cast<const int16_t *>(tmp);
          const size_t n = bytes_read / 2;
          int32_t acc = 0;
          int16_t peak = 0;
          for (size_t i = 0; i < n; i++) {
            const int16_t v = s[i];
            const int16_t av = (v < 0) ? (int16_t)-v : v;
            if (av > peak) peak = av;
            acc += v;
          }
          const int32_t mean = (n ? (acc / (int32_t)n) : 0);
          s_pcm_peak = (uint32_t)peak;
          s_pcm_dc_abs = (uint32_t)((mean < 0) ? -mean : mean);

          ring_write_pcm_44k1(reinterpret_cast<int16_t*>(tmp), bytes_read / 4, s_inPcmHz);
        }
      } else {
        bytes_read &= ~((size_t)7); // 8 bytes per stereo 32-bit frame
        if (bytes_read) {
          const int32_t *in = reinterpret_cast<const int32_t *>(tmp);
          const size_t frames = bytes_read / 8;
          int16_t *out = reinterpret_cast<int16_t *>(tmp); // in-place shrink

          int32_t acc = 0;
          int16_t peak = 0;
          for (size_t i = 0; i < frames * 2; i++) {
#if I2S_32BIT_USE_MSB16
            const int16_t v = (int16_t)(in[i] >> 16);
#else
            const int16_t v = (int16_t)(in[i] & 0xFFFF);
#endif
            out[i] = v;
            const int16_t av = (v < 0) ? (int16_t)-v : v;
            if (av > peak) peak = av;
            acc += v;
          }
          const size_t out_bytes = frames * 4;
          const int32_t mean = ((frames * 2) ? (acc / (int32_t)(frames * 2)) : 0);
          s_pcm_peak = (uint32_t)peak;
          s_pcm_dc_abs = (uint32_t)((mean < 0) ? -mean : mean);

          s_i2s_read_bytes += out_bytes;
          ring_write_pcm_44k1(out, out_bytes / 4, s_inPcmHz);
        }
      }
    }
    // If upstream clock is absent, i2s_read will often time out with 0 bytes.
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
#else
static constexpr float kToneHz = 440.0f;
static constexpr float kAmplitude = 0.20f;  // 0..1
static float s_phase = 0.0f;
#endif

// Callback to provide PCM bytes to the encoder.
static int32_t get_sound_data(uint8_t *data, int32_t byteCount) {
#if USE_I2S_INPUT
  // The A2DP stack may call this during shutdown; be defensive.
  s_a2dp_cb_raw++;
  s_a2dp_cb_lastLen = byteCount;
  if (!data || byteCount <= 0 || s_shuttingDown || !s_btStarted) return 0;
  s_a2dp_cb_calls++;
  ring_read(data, (size_t)byteCount);
  return byteCount;
#else
  // 16-bit stereo frames = 4 bytes per frame.
  const int32_t frames = byteCount / 4;
  int16_t *out = reinterpret_cast<int16_t *>(data);

  const float phase_inc =
      2.0f * static_cast<float>(M_PI) * kToneHz / static_cast<float>(kSampleRateHz);

  for (int32_t i = 0; i < frames; i++) {
    const float v = sinf(s_phase) * kAmplitude;
    const int16_t s = static_cast<int16_t>(v * 32767.0f);
    out[i * 2 + 0] = s;
    out[i * 2 + 1] = s;
    s_phase += phase_inc;
    if (s_phase > 2.0f * static_cast<float>(M_PI)) s_phase -= 2.0f * static_cast<float>(M_PI);
  }

  return frames * 4;
#endif
}

// fix15: our own IDF data callback (bypasses the library's global-pointer dispatch).
static volatile uint32_t s_hg_cb_calls = 0;
static int32_t hg_a2d_data_cb(uint8_t *data, int32_t len) {
  s_hg_cb_calls++;
  return get_sound_data(data, len);
}

void setup() {
  // Shared I2S nets (BCK/WS/DATA also driven by the host S3): high-impedance until a mode starts.
  i2sSharedPinsSafeInput();
  Serial.begin(115200);
  delay(300);
  s_lastUseMs = millis();
  const esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  if (wakeCause == ESP_SLEEP_WAKEUP_EXT0) {
    // Back to a plain digital input; the board's external pull-up keeps the boot strap high.
    rtc_gpio_deinit((gpio_num_t)WAKE_PIN);
    pinMode(WAKE_PIN, INPUT);
  }

  Serial.println();
  Serial.println("A2DP Source test (ESP32 Classic BT required)");
  logHeap("boot");
  // fix10: Classic BT only (A2DP source/sink + AVRCP); nothing here uses BLE. Release the BLE
  // controller memory before any BT init. (The Arduino core's btStartMode(CLASSIC_BT) does the
  // same on first start; doing it here makes it explicit and gets it back before anything else.)
  {
    const esp_err_t e = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    Serial.printf("[BOOT] BLE controller mem release err=%d\n", (int)e);
    logHeap("after_ble_release");
  }
  Serial.print("Default target sink name: ");
  Serial.println(A2DP_SINK_NAME);
  Serial.println("Put your speaker/headphones in pairing mode now (or control via UART).");

#if CTRL_UART_ENABLE
  s_ctrlSerial.begin(CTRL_UART_BAUD, SERIAL_8N1, CTRL_UART_RX_PIN, CTRL_UART_TX_PIN);
  Serial.printf("[CTRL] UART1 RX=%d TX=%d baud=%d\n", CTRL_UART_RX_PIN, CTRL_UART_TX_PIN, CTRL_UART_BAUD);
#endif

  // Ensure ESP-IDF logs are visible on Serial (UART0).
  esp_log_level_set("*", ESP_LOG_INFO);
  // Make the A2DP library’s own logs visible (it uses ESP_LOGx with BT_AV_TAG etc).
  esp_log_level_set("BT_AV", ESP_LOG_INFO);
  esp_log_level_set("BT_API", ESP_LOG_INFO);
  esp_log_level_set("RCCT", ESP_LOG_INFO);

#if USE_I2S_INPUT
  Serial.println("Mode: I2S input -> A2DP (bridge) [TX default]");
  Serial.printf("I2S pins: BCK=%d WS=%d DIN/DOUT=%d\n", I2S_BCK_PIN, I2S_WS_PIN, I2S_DATA_IN_PIN);
  Serial.printf("Expected PCM (A2DP): %d Hz, 16-bit stereo\n", kSampleRateHz);
  Serial.printf("I2S input: %d-bit slots (32-bit will be downconverted)\n", (int)I2S_IN_BITS);
  if (!i2sSlaveRxStart()) {
    Serial.println("I2S slave RX init failed");
    while (true) delay(1000);
  }
#else
  Serial.println("Mode: generated sine test tone -> A2DP");
#endif

  // Provide PCM
  a2dp_source.set_data_callback(get_sound_data);

  // Connection/audio state callbacks (high-signal breadcrumbs).
  a2dp_source.set_on_connection_state_changed([](esp_a2d_connection_state_t st, void *) {
    // Values are esp_a2d_connection_state_t:
    // 0=DISCONNECTED, 1=CONNECTING, 2=CONNECTED, 3=DISCONNECTING
    Serial.printf("[BT] conn_state=%d\n", (int)st);
    // fix15 ROOT CAUSE (no TX audio): the library registers the PCM data callback straight after the
    // asynchronous esp_a2d_source_init(); IDF 5.x rejects that with ESP_ERR_INVALID_STATE while init is
    // still in progress and the library ignores the error, so the source never pulled PCM (a2dp_cb=0,
    // ring overrunning, amp silent). By the time the link is CONNECTED init is done: register it again.
    if (st == ESP_A2D_CONNECTION_STATE_CONNECTED) {
      const esp_err_t e = esp_a2d_source_register_data_callback(&hg_a2d_data_cb);
      Serial.printf("[BT] data callback re-register: %s\n", esp_err_to_name(e));
    }
  });
  a2dp_source.set_on_audio_state_changed([](esp_a2d_audio_state_t st, void *) {
    // Values are esp_a2d_audio_state_t:
    // 0=REMOTE_SUSPEND, 1=STOPPED, 2=STARTED
    Serial.printf("[BT] audio_state=%d\n", (int)st);
  });

  // Log discovery mode transitions (helpful when debugging pairing/connect).
  a2dp_source.set_discovery_mode_callback([](esp_bt_gap_discovery_state_t st) {
#if HIGROW_LOG_DISCOVERY
    Serial.printf("[BT] discovery_mode=%d\n", (int)st);
#else
    (void)st;
#endif
  });

  // Optional: print discovered device names + RSSI (can be noisy).
  a2dp_source.set_ssid_callback([](const char *ssid, esp_bd_addr_t, int rssi) -> bool {
    if (ssid && ssid[0]) {
      // IMPORTANT: match against the *runtime* target name (s_sinkName), not the compile-time
      // default (A2DP_SINK_NAME). ProS3 can send CONNECT <name> to change it.
      const bool match = namePrefixMatchI(ssid, s_sinkName);
#if HIGROW_LOG_DISCOVERY
      Serial.printf("[BT] found: '%s' rssi=%d%s\n", ssid, rssi, match ? " [MATCH]" : "");
#else
      (void)rssi;
#endif
      // IMPORTANT: returning true here means “this is the target, connect to it”.
      // If we return true for every device, we’ll connect to the first compatible one.
      return match;
    }
    return false;
  });

  // Try connecting (the library actively scans and connects to the sink name)
  if (AUTO_CONNECT_ON_BOOT) {
    btStart(s_sinkName);
  } else {
    Serial.println("[BT] idle (waiting for UART CONNECT). Will auto-sleep if unused.");
  }

#if CTRL_UART_ENABLE && defined(COMPANION_BOARD_NODEMCU32S)
  // Announce ourselves to the Feather after (re)boot / deep-sleep wake. The Feather treats this
  // like a PONG. Sent last so everything above has finished (UART + I2S safe state are up).
  s_ctrlSerial.printf("READY wake=%s\n", wakeCause == ESP_SLEEP_WAKEUP_EXT0 ? "ext0" : "boot");
  Serial.printf("[CTRL] READY sent (wake=%s)\n", wakeCause == ESP_SLEEP_WAKEUP_EXT0 ? "ext0" : "boot");
#endif
}

static void handleCtrlLine(const String &line) {
#if !CTRL_UART_ENABLE
  (void)line;
  return;
#else
  String s = line;
  s.trim();
  if (s.isEmpty()) return;
  s_lastUseMs = millis();

#if HIGROW_LOG_CTRL
  Serial.print("[CTRL] ");
  Serial.println(s);
#endif

  // Tokenize: CMD [arg...]
  int sp = s.indexOf(' ');
  String cmd = (sp >= 0) ? s.substring(0, sp) : s;
  String arg = (sp >= 0) ? s.substring(sp + 1) : String();
  cmd.toUpperCase();
  arg.trim();

  if (cmd == "PING") {
    s_ctrlSerial.println("PONG");
    return;
  }

  if (cmd == "HELP") {
    s_ctrlSerial.println("OK cmds: PING, STATUS, CONNECT <name>, DISCONNECT, BT_ON, BT_OFF, SR <hz>, SLEEP, "
                         "HANDOVER PROS3_RELEASED, MODE TX, MODE RX <name>, VOL <0-127>, AVRCP TOGGLE|PLAY|PAUSE");
    return;
  }

  if (cmd == "HANDOVER") {
    if (arg.equalsIgnoreCase("PROS3_RELEASED")) {
      btStopGraceful(true);
      i2sSlaveRxStop();
      i2sMasterTxStop();
      i2sSharedPinsSafeInput();
      s_ctrlSerial.println("OK HIGROW_ARMED");
      return;
    }
    s_ctrlSerial.println("ERR unknown handover");
    return;
  }

  if (cmd == "MODE") {
    if (arg.equalsIgnoreCase("TX")) {
      if (!enterTxBridgeMode()) s_ctrlSerial.println("ERR mode_tx");
      return;
    }
    if (arg.startsWith("RX")) {
      String name = arg.substring(2);
      name.trim();
      if (name.startsWith(" ")) name = name.substring(1);
      if (name.isEmpty()) name = s_rxLocalName;
      if (!rxSinkStart(name.c_str())) {
        s_ctrlSerial.println("ERR mode_rx");
        return;
      }
      s_ctrlSerial.println("OK MODE_RX");
      s_ctrlSerial.println("BUS_HIGROW_MASTER");
      return;
    }
    s_ctrlSerial.println("ERR mode usage");
    return;
  }

  if (cmd == "AVRCP") {
    if (s_opMode != BridgeOpMode::RX || !s_rxSinkStarted) {
      s_ctrlSerial.println("ERR avrcp wrong mode");
      return;
    }
    if (arg.equalsIgnoreCase("TOGGLE")) {
      if (a2dp_sink.get_audio_state() == ESP_A2D_AUDIO_STATE_STARTED) {
        a2dp_sink.pause();
        s_ctrlSerial.println("OK avrcp_pause");
      } else {
        a2dp_sink.play();
        s_ctrlSerial.println("OK avrcp_play");
      }
      return;
    }
    if (arg.equalsIgnoreCase("PLAY")) {
      a2dp_sink.play();
      s_ctrlSerial.println("OK avrcp_play");
      return;
    }
    if (arg.equalsIgnoreCase("PAUSE")) {
      a2dp_sink.pause();
      s_ctrlSerial.println("OK avrcp_pause");
      return;
    }
    s_ctrlSerial.println("ERR avrcp usage");
    return;
  }

  if (cmd == "VOL") {
    if (arg.isEmpty()) {
      s_ctrlSerial.println("ERR missing vol");
      return;
    }
    int v = arg.toInt();
    if (v < 0) v = 0;
    if (v > 127) v = 127;
    s_swVol = (uint8_t)v;
    if (s_rxSinkStarted) a2dp_sink.set_volume(s_swVol);
    s_ctrlSerial.printf("OK vol=%u\n", (unsigned)s_swVol);
    return;
  }

  if (cmd == "STATUS") {
    if (s_opMode == BridgeOpMode::RX) {
      s_ctrlSerial.printf("STATUS mode=rx conn=%d audio=%d bt=%d vol=%u\n",
                          (int)a2dp_sink.get_connection_state(),
                          (int)a2dp_sink.get_audio_state(),
                          (int)(rxSinkAlive() ? 1 : 0),
                          (unsigned)s_swVol);
      // ProS3 polls STATUS often; re-send cached metadata so the UI catches up after handover.
      publishMetaUart();   // fix9: replay cache only; no AVRC request per STATUS poll
      if (s_peerName[0]) publishPeerUart();  // fix13
      if (s_rxSinkStarted && a2dp_sink.get_connection_state() == ESP_A2D_CONNECTION_STATE_CONNECTED)
        publishPosUart();  // fix11
      return;
    }
    s_ctrlSerial.printf("STATUS mode=tx conn=%d audio=%d bt=%d sr=%u ring=%u i2sB=%u underrunB=%u overrunB=%u peak=%u dc=%u\n",
                        (int)a2dp_source.get_connection_state(),
                        (int)a2dp_source.get_audio_state(),
                        (int)(s_btStarted ? 1 : 0),
                        (unsigned)s_inPcmHz,
#if USE_I2S_INPUT
                        (unsigned)s_ring_fill,
                        (unsigned)s_i2s_read_bytes,
                        (unsigned)s_ring_underrun_bytes,
                        (unsigned)s_ring_overrun_bytes,
                        (unsigned)s_pcm_peak,
                        (unsigned)s_pcm_dc_abs
#else
                        0u, 0u, 0u, 0u, 0u, 0u
#endif
    );
    return;
  }

  if (cmd == "SR") {
    if (arg.isEmpty()) {
      s_ctrlSerial.println("ERR missing hz");
      return;
    }
    const uint32_t hz = (uint32_t)arg.toInt();
    if (hz != 44100u && hz != 48000u) {
      s_ctrlSerial.println("ERR hz must be 44100 or 48000");
      return;
    }
    s_inPcmHz = hz;
#if USE_I2S_INPUT
    resamplerReset(hz);
#endif
    s_ctrlSerial.printf("OK sr=%u\n", (unsigned)hz);
    return;
  }

  if (cmd == "CONNECT") {
    if (s_opMode == BridgeOpMode::RX) {
      s_ctrlSerial.println("ERR wrong mode (use MODE TX)");
      return;
    }
    if (arg.isEmpty()) {
      s_ctrlSerial.println("ERR missing name");
      return;
    }
    arg.toCharArray(s_sinkName, sizeof(s_sinkName));
    s_ctrlSerial.printf("OK connect '%s'\n", s_sinkName);
    btStart(s_sinkName);
    return;
  }

  if (cmd == "DISCONNECT") {
    s_ctrlSerial.println("OK disconnect");
    btStopGraceful(false);
    return;
  }

  if (cmd == "BT_OFF") {
    s_ctrlSerial.println("OK bt_off");
    btStopGraceful(true);
    return;
  }

  if (cmd == "BT_ON") {
    s_ctrlSerial.printf("OK bt_on '%s'\n", s_sinkName);
    btStart(s_sinkName);
    return;
  }

  if (cmd == "SLEEP") {
    s_ctrlSerial.println("OK sleep");
    delay(50);
    enterDeepSleep();   // does not return unless the wake line is held low (then stays awake)
    return;
  }

  s_ctrlSerial.println("ERR unknown cmd (send HELP)");
#endif
}

void loop() {
#if CTRL_UART_ENABLE
  while (s_ctrlSerial.available()) {
    const char c = (char)s_ctrlSerial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      handleCtrlLine(s_ctrlLine);
      s_ctrlLine = "";
      continue;
    }
    if (s_ctrlLine.length() < 160) s_ctrlLine += c;
  }
#endif

  // Auto-sleep when idle (TX bridge only; never sleep during RX sink mode or while BT is started).
  if (s_opMode == BridgeOpMode::TX && !s_btStarted && AUTO_SLEEP_IDLE_MS > 0) {
    const uint32_t now = millis();
    if ((uint32_t)(now - s_lastUseMs) >= AUTO_SLEEP_IDLE_MS) {
      Serial.println("[SLEEP] idle timeout");
      enterDeepSleep();
    }
  }

  static uint32_t last_stats_ms = 0;
  static uint32_t last_pcm_ms = 0;
  static uint32_t last_i2s_read_bytes = 0;
  static uint32_t last_a2dp_cb_calls = 0;
  static uint32_t last_ring_underrun_bytes = 0;
  static uint32_t last_ring_overrun_bytes = 0;
  static uint32_t last_rx_i2s_bytes = 0;
  static uint32_t last_rx_stats_ms = 0;
  const uint32_t now = millis();

  if (s_opMode == BridgeOpMode::RX && s_rxSinkStarted) {
    if ((uint32_t)(now - last_rx_stats_ms) >= 1000UL) {
      last_rx_stats_ms = now;
      const uint32_t total = s_rxI2sWriteBytes;
      const uint32_t delta = total - last_rx_i2s_bytes;
      last_rx_i2s_bytes = total;
      Serial.printf("[RX] conn=%d audio=%d i2s_tx=+%uB (total %u) drop=%u sr=%u vol=%u heap=%u min=%u blk=%u pos=%u/%u pl=%d\n",
                    (int)a2dp_sink.get_connection_state(),
                    (int)a2dp_sink.get_audio_state(),
                    (unsigned)delta,
                    (unsigned)total,
                    (unsigned)s_rxI2sDropBytes,
                    (unsigned)s_rxI2sSampleRateHz,
                    (unsigned)s_swVol,
                    (unsigned)heap_caps_get_free_size(kHeapCaps),
                    (unsigned)heap_caps_get_minimum_free_size(kHeapCaps),
                    (unsigned)heap_caps_get_largest_free_block(kHeapCaps),
                    (unsigned)posNowMs(), (unsigned)s_trackLenMs, (int)s_playing);
    }
    // fix11: POS to the ProS3 at most 1/s, only when something changed (position
    // notification, play/pause, track change, new length). The ProS3 interpolates in between.
    static uint32_t last_pos_ms = 0;
    if (s_posDirty && (uint32_t)(now - last_pos_ms) >= 1000UL &&
        a2dp_sink.get_connection_state() == ESP_A2D_CONNECTION_STATE_CONNECTED) {
      last_pos_ms = now;
      publishPosUart();
    }
    static uint32_t last_meta_poll_ms = 0;
    if (a2dp_sink.get_connection_state() == ESP_A2D_CONNECTION_STATE_CONNECTED &&
        (uint32_t)(now - last_meta_poll_ms) >= 15000UL) {
      last_meta_poll_ms = now;
      requestAvrcMetadata();
    }
  }

  const uint32_t stats_period_ms = s_btStarted ? 1000UL : 10000UL;
  const uint32_t pcm_period_ms = s_btStarted ? 1000UL : 30000UL;

  if (HIGROW_LOG_TELEMETRY && (uint32_t)(now - last_stats_ms) >= stats_period_ms) {
    last_stats_ms = now;
#if USE_I2S_INPUT
    size_t fill = 0;
    portENTER_CRITICAL(&s_ring_mux);
    fill = s_ring_fill;
    portEXIT_CRITICAL(&s_ring_mux);

    const uint32_t i2s_read_bytes = s_i2s_read_bytes;
    const uint32_t a2dp_cb_calls = s_a2dp_cb_calls;
    const uint32_t underrun_bytes = s_ring_underrun_bytes;
    const uint32_t overrun_bytes = s_ring_overrun_bytes;

    const uint32_t di2s = i2s_read_bytes - last_i2s_read_bytes;
    const uint32_t dcb = a2dp_cb_calls - last_a2dp_cb_calls;
    const uint32_t dunder = underrun_bytes - last_ring_underrun_bytes;
    const uint32_t dover = overrun_bytes - last_ring_overrun_bytes;

    last_i2s_read_bytes = i2s_read_bytes;
    last_a2dp_cb_calls = a2dp_cb_calls;
    last_ring_underrun_bytes = underrun_bytes;
    last_ring_overrun_bytes = overrun_bytes;

    Serial.printf("[CB] hg_calls=%u raw=%u heap=%u min=%u\n", (unsigned)s_hg_cb_calls, (unsigned)s_a2dp_cb_raw, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
    Serial.printf("[STATS] bt=%d conn=%d audio=%d ring=%u/%u i2s=+%uB (%u calls, %u zero, %u err, lastErr=%d) a2dp_cb=+%u underrun=+%uB overrun=+%uB\n",
                  (int)s_btStarted,
                  (int)a2dp_source.get_connection_state(),
                  (int)a2dp_source.get_audio_state(),
                  (unsigned)fill,
                  (unsigned)s_ringCap,
                  (unsigned)di2s,
                  (unsigned)s_i2s_read_calls,
                  (unsigned)s_i2s_zero_reads,
                  (unsigned)s_i2s_err_reads,
                  (int)s_i2s_last_err,
                  (unsigned)dcb,
                  (unsigned)dunder,
                  (unsigned)dover);

    const bool audio_active = (a2dp_source.get_audio_state() == ESP_A2D_AUDIO_STATE_STARTED);
    if (audio_active && (uint32_t)(now - last_pcm_ms) >= pcm_period_ms) {
      last_pcm_ms = now;
      Serial.printf("[PCM] peak=%u dc_abs=%u\n",
                    (unsigned)s_pcm_peak,
                    (unsigned)s_pcm_dc_abs);
    }
#else
    Serial.printf("[STATS] conn=%d audio=%d running (tone)\n",
                  (int)a2dp_source.get_connection_state(),
                  (int)a2dp_source.get_audio_state());
#endif
  }
  delay(10);
}

