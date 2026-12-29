import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import audio, esp32, speaker
from esphome.const import CONF_ID, CONF_NUM_CHANNELS, CONF_SAMPLE_RATE

from . import int_dac_speaker_ns

DEPENDENCIES = ["esp32", "speaker"]
AUTO_LOAD = ["audio"]

CONF_DAC_PIN = "dac_pin"
CONF_BUFFER_MS = "buffer_ms"

IntDacSpeaker = int_dac_speaker_ns.class_("IntDacSpeaker", cg.Component, speaker.Speaker)

def _set_stream_limits(config):
    audio.set_stream_limits(
        min_bits_per_sample=16,
        max_bits_per_sample=16,
        min_channels=1,
        max_channels=2,
        min_sample_rate=16000,
        max_sample_rate=48000,
    )(config)
    return config


CONFIG_SCHEMA = cv.All(
    speaker.SPEAKER_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(IntDacSpeaker),
            cv.Optional(CONF_DAC_PIN, default=25): cv.int_range(min=25, max=26),
            cv.Optional(CONF_BUFFER_MS, default=90): cv.int_range(min=20, max=400),
            cv.Optional(CONF_SAMPLE_RATE, default=44100): cv.int_range(min=16000, max=48000),
            cv.Optional(CONF_NUM_CHANNELS, default=2): cv.int_range(min=1, max=2),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _set_stream_limits,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await speaker.register_speaker(var, config)
    cg.add(var.set_dac_pin(config[CONF_DAC_PIN]))
    cg.add(var.set_buffer_ms(config[CONF_BUFFER_MS]))
    esp32.include_builtin_idf_component("esp_driver_dac")
    esp32.add_idf_sdkconfig_option("CONFIG_DAC_DMA_AUTO_16BIT_ALIGN", True)
