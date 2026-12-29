#include "int_dac_speaker.h"

#ifdef USE_ESP32

#include <cmath>
#include <cstring>

#include <esp_heap_caps.h>

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::int_dac_speaker {

static const char *const TAG = "int_dac_speaker";

static constexpr uint32_t SAMPLE_RATE = 44100;
static constexpr size_t CHUNK_FRAMES = 256;

void IntDacSpeaker::setup() {
  size_t bytes = static_cast<size_t>(SAMPLE_RATE) * 2 / 1000 * this->buffer_ms_;
  if (bytes < 2048) {
    bytes = 2048;
  }
  this->stream_buf_ = xStreamBufferCreate(bytes, 256);
  if (this->stream_buf_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create stream buffer");
    this->mark_failed();
    return;
  }
  this->state_ = speaker::STATE_STOPPED;
  ESP_LOGI(TAG, "setup: buffer %u bytes, internal free=%u largest=%u", static_cast<unsigned>(bytes),
           static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
           static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
}

void IntDacSpeaker::dump_config() {
  ESP_LOGCONFIG(TAG, "Internal DAC Speaker:");
  ESP_LOGCONFIG(TAG, "  DAC pin: GPIO%u (CH%u)", this->dac_pin_, this->dac_pin_ == 26 ? 1 : 0);
  ESP_LOGCONFIG(TAG, "  Sample rate: %u Hz, output: 8-bit mono", static_cast<unsigned>(SAMPLE_RATE));
  ESP_LOGCONFIG(TAG, "  Buffer: %u ms", static_cast<unsigned>(this->buffer_ms_));
}

bool IntDacSpeaker::has_buffered_data() const {
  return this->stream_buf_ != nullptr && xStreamBufferBytesAvailable(this->stream_buf_) >= 2;
}

size_t IntDacSpeaker::play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) {
  static uint32_t last_log = 0;
  const bool log_now = millis() - last_log > 2000;
  if (log_now) {
    last_log = millis();
    ESP_LOGD(TAG, "play: len=%u state=%d failed=%d", static_cast<unsigned>(length), static_cast<int>(this->state_),
             static_cast<int>(this->is_failed()));
  }
  if (this->is_failed() || this->stream_buf_ == nullptr) {
    return 0;
  }
  if (this->state_ != speaker::STATE_RUNNING && this->state_ != speaker::STATE_STARTING) {
    this->start();
  }
  if (this->state_ != speaker::STATE_RUNNING) {
    vTaskDelay(ticks_to_wait);
    ticks_to_wait = 0;
  }
  if (this->state_ != speaker::STATE_RUNNING) {
    return 0;
  }

  // Input is 16-bit stereo PCM (4 bytes per frame)
  const size_t frames = length / 4;
  if (frames == 0) {
    return 0;
  }
  int16_t mono[CHUNK_FRAMES];
  size_t done = 0;
  while (done < frames) {
    size_t n = frames - done;
    if (n > CHUNK_FRAMES) {
      n = CHUNK_FRAMES;
    }
    const uint8_t *p = data + done * 4;
    for (size_t i = 0; i < n; i++) {
      int16_t l, r;
      std::memcpy(&l, p + i * 4, 2);
      std::memcpy(&r, p + i * 4 + 2, 2);
      mono[i] = static_cast<int16_t>((static_cast<int32_t>(l) + static_cast<int32_t>(r)) / 2);
    }
    TickType_t wait = (done == 0) ? ticks_to_wait : 0;
    size_t sent = xStreamBufferSend(this->stream_buf_, mono, n * 2, wait);
    done += sent / 2;
    if (sent < n * 2) {
      break;
    }
  }
  if (done * 4 != length && millis() - last_short_log_ > 2000) {
    last_short_log_ = millis();
    ESP_LOGD(TAG, "play accepted %u of %u bytes", static_cast<unsigned>(done * 4), static_cast<unsigned>(length));
  }
  return done * 4;
}

void IntDacSpeaker::start() {
  if (this->is_failed() || this->stream_buf_ == nullptr) {
    return;
  }
  if (this->state_ == speaker::STATE_RUNNING || this->state_ == speaker::STATE_STARTING) {
    return;
  }

  dac_continuous_config_t cfg = {};
  cfg.chan_mask = (this->dac_pin_ == 26) ? DAC_CHANNEL_MASK_CH1 : DAC_CHANNEL_MASK_CH0;
  cfg.desc_num = 6;
  cfg.buf_size = 960;
  cfg.freq_hz = SAMPLE_RATE;
  cfg.offset = 0;
  cfg.clk_src = DAC_DIGI_CLK_SRC_DEFAULT;
  cfg.chan_mode = DAC_CHANNEL_MODE_SIMUL;

  esp_err_t err = dac_continuous_new_channels(&cfg, &this->dac_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "dac_continuous_new_channels failed: %s", esp_err_to_name(err));
    this->dac_handle_ = nullptr;
    this->state_ = speaker::STATE_STOPPED;
    return;
  }
  err = dac_continuous_enable(this->dac_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "dac_continuous_enable failed: %s", esp_err_to_name(err));
    dac_continuous_del_channels(this->dac_handle_);
    this->dac_handle_ = nullptr;
    this->state_ = speaker::STATE_STOPPED;
    return;
  }

  xStreamBufferReset(this->stream_buf_);
  this->frames_since_cb_ = 0;
  this->running_ = true;
  if (xTaskCreate(IntDacSpeaker::audio_task, "int_dac_spk", 4096, this, 19, &this->task_) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create audio task");
    this->running_ = false;
    dac_continuous_disable(this->dac_handle_);
    dac_continuous_del_channels(this->dac_handle_);
    this->dac_handle_ = nullptr;
    this->state_ = speaker::STATE_STOPPED;
    return;
  }
  this->state_ = speaker::STATE_RUNNING;
  ESP_LOGI(TAG, "Internal DAC speaker started on GPIO%u", this->dac_pin_);
}

void IntDacSpeaker::stop() {
  if (this->state_ == speaker::STATE_STOPPED) {
    return;
  }
  this->running_ = false;
  uint32_t waited = 0;
  while (this->task_ != nullptr && waited < 600) {
    vTaskDelay(pdMS_TO_TICKS(5));
    waited += 5;
  }
  if (this->dac_handle_ != nullptr) {
    dac_continuous_disable(this->dac_handle_);
    dac_continuous_del_channels(this->dac_handle_);
    this->dac_handle_ = nullptr;
  }
  if (this->stream_buf_ != nullptr) {
    xStreamBufferReset(this->stream_buf_);
  }
  this->state_ = speaker::STATE_STOPPED;
}

void IntDacSpeaker::audio_task(void *arg) { static_cast<IntDacSpeaker *>(arg)->audio_task_(); }

void IntDacSpeaker::audio_task_() {
  ESP_LOGI(TAG, "audio task started");
  int16_t in[CHUNK_FRAMES];
  uint8_t out[CHUNK_FRAMES];
  while (this->running_) {
    size_t bytes = xStreamBufferReceive(this->stream_buf_, in, sizeof(in), pdMS_TO_TICKS(20));
    if (bytes == 0) {
      continue;
    }
    size_t n = bytes / 2;
    if (this->is_silent_()) {
      std::memset(out, 128, n);
    } else {
      const float vol = this->volume_ / 256.0f;
      uint32_t rng = this->dither_state_;
      for (size_t i = 0; i < n; i++) {
        rng = rng * 1664525u + 1013904223u;
        const float r1 = static_cast<float>(rng >> 8) * (1.0f / 16777216.0f);
        rng = rng * 1664525u + 1013904223u;
        const float r2 = static_cast<float>(rng >> 8) * (1.0f / 16777216.0f);
        // TPDF dither, +-0.5 LSB (LSB = 1/256 of a 16-bit sample)
        const float dither = (r1 + r2 - 1.0f) * 0.5f;
        int32_t q = static_cast<int32_t>(std::lrintf(static_cast<float>(in[i]) * vol + dither));
        if (q > 127) {
          q = 127;
        } else if (q < -128) {
          q = -128;
        }
        out[i] = static_cast<uint8_t>(q + 128);
      }
      this->dither_state_ = rng;
    }
    size_t loaded = 0;
    dac_continuous_write(this->dac_handle_, out, n, &loaded, 100);
    this->frames_since_cb_ += n;
    if (this->frames_since_cb_ >= CHUNK_FRAMES) {
      this->audio_output_callback_(this->frames_since_cb_, esp_timer_get_time());
      this->frames_since_cb_ = 0;
    }
  }
  if (this->frames_since_cb_ > 0) {
    this->audio_output_callback_(this->frames_since_cb_, esp_timer_get_time());
    this->frames_since_cb_ = 0;
  }
  this->task_ = nullptr;
  vTaskDelete(nullptr);
}

}  // namespace esphome::int_dac_speaker

#endif
