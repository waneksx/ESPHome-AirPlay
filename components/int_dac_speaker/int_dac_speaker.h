#pragma once

#ifdef USE_ESP32

#include <cstddef>
#include <cstdint>

#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

#include "driver/dac_continuous.h"

#include "esphome/components/speaker/speaker.h"
#include "esphome/core/component.h"

namespace esphome::int_dac_speaker {

class IntDacSpeaker : public Component, public speaker::Speaker {
 public:
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }
  void setup() override;
  void dump_config() override;

  void set_dac_pin(uint8_t pin) { this->dac_pin_ = pin; }
  void set_buffer_ms(uint32_t ms) { this->buffer_ms_ = ms; }

  size_t play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) override;
  size_t play(const uint8_t *data, size_t length) override { return this->play(data, length, 0); }
  void start() override;
  void stop() override;
  bool has_buffered_data() const override;

 protected:
  static void audio_task(void *arg);
  void audio_task_();

  uint8_t dac_pin_{25};
  uint32_t buffer_ms_{90};
  dac_continuous_handle_t dac_handle_{nullptr};
  StreamBufferHandle_t stream_buf_{nullptr};
  TaskHandle_t task_{nullptr};
  volatile bool running_{false};
  uint32_t frames_since_cb_{0};
  uint32_t last_short_log_{0};
  uint32_t dither_state_{0x12345678u};
};

}  // namespace esphome::int_dac_speaker

#endif
