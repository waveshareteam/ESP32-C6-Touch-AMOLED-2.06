/*
 * SPDX-FileCopyrightText: 2015-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include "analyzer_audio.h"
#include "c6_bus.h"
#include "driver/gpio.h"
#include "esp_board_manager.h"
#include "esp_check.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"

_Static_assert(I2S_NUM_0 == 0, "The ESP32-C6 analyzer uses I2S0");

static const char *TAG = "analyzer_audio";

static esp_codec_dev_handle_t play_dev_handle;
static esp_codec_dev_handle_t record_dev_handle;

static bool _is_audio_init = false;
static bool _is_player_init = false;
static int s_volume = CODEC_DEFAULT_VOLUME;

static audio_player_cb_t audio_idle_callback = NULL;
static void *audio_idle_cb_user_data = NULL;
static char audio_file_path[128];

/**************************************************************************************************
 *
 * Audio player callbacks
 *
 **************************************************************************************************/

static esp_err_t audio_mute_function(AUDIO_PLAYER_MUTE_SETTING setting)
{
    // Volume saved when muting and restored when unmuting. Restoring volume is necessary
    // as es8311_set_voice_mute(true) results in voice volume (REG32) being set to zero.

    analyzer_audio_codec_mute_set(setting == AUDIO_PLAYER_MUTE ? true : false);

    // restore the voice volume upon unmuting
    if (setting == AUDIO_PLAYER_UNMUTE) {
        ESP_RETURN_ON_ERROR(esp_codec_dev_set_out_vol(play_dev_handle, s_volume), TAG, "Set Codec volume failed");
    }

    return ESP_OK;
}

static void audio_callback(audio_player_cb_ctx_t *ctx)
{
    if (audio_idle_callback) {
        ctx->user_ctx = audio_idle_cb_user_data;
        audio_idle_callback(ctx);
    }
}

esp_err_t analyzer_audio_read(void *audio_buffer, size_t len, size_t *bytes_read, uint32_t timeout_ms)
{
    if (!bytes_read) {
        return ESP_ERR_INVALID_ARG;
    }
    *bytes_read = 0;
    (void)timeout_ms; // The synchronous esp_codec_dev API has no timeout parameter.
    esp_err_t ret = esp_codec_dev_read(record_dev_handle, audio_buffer, len);
    if (ret == ESP_OK) {
        *bytes_read = len;
    }
    return ret;
}

esp_err_t analyzer_audio_write(void *audio_buffer, size_t len, size_t *bytes_written, uint32_t timeout_ms)
{
    if (!bytes_written) {
        return ESP_ERR_INVALID_ARG;
    }
    *bytes_written = 0;
    (void)timeout_ms; // The synchronous esp_codec_dev API has no timeout parameter.
    esp_err_t ret = esp_codec_dev_write(play_dev_handle, audio_buffer, len);
    if (ret == ESP_OK) {
        *bytes_written = len;
    }
    return ret;
}

esp_err_t analyzer_audio_codec_set_fs(uint32_t rate, uint32_t bits_cfg, i2s_slot_mode_t ch)
{
    esp_err_t ret = ESP_OK;

    esp_codec_dev_sample_info_t fs = {
        .sample_rate = rate,
        .channel = ch,
        .bits_per_sample = bits_cfg,
    };

    if (play_dev_handle) {
        ret = esp_codec_dev_close(play_dev_handle);
    }
    if (record_dev_handle) {
        ret |= esp_codec_dev_close(record_dev_handle);
        ret |= esp_codec_dev_set_in_gain(record_dev_handle, CODEC_DEFAULT_ADC_VOLUME);
    }

    if (play_dev_handle) {
        ret |= esp_codec_dev_open(play_dev_handle, &fs);
    }
    if (record_dev_handle) {
        ret |= esp_codec_dev_open(record_dev_handle, &fs);
    }
    return ret;
}

esp_err_t analyzer_audio_codec_volume_set(int volume, int *volume_set)
{
    ESP_RETURN_ON_ERROR(esp_codec_dev_set_out_vol(play_dev_handle, volume), TAG, "Set Codec volume failed");
    s_volume = volume;

    ESP_LOGI(TAG, "Setting volume: %d", volume);

    return ESP_OK;
}

int analyzer_audio_codec_volume_get(void)
{
    return s_volume;
}

esp_err_t analyzer_audio_codec_mute_set(bool enable)
{
    esp_err_t ret = ESP_OK;
    ret = esp_codec_dev_set_out_mute(play_dev_handle, enable);
    return ret;
}

esp_err_t analyzer_audio_codec_dev_stop(void)
{
    esp_err_t ret = ESP_OK;

    if (play_dev_handle) {
        ret = esp_codec_dev_close(play_dev_handle);
    }

    if (record_dev_handle) {
        ret = esp_codec_dev_close(record_dev_handle);
    }
    return ret;
}

esp_err_t analyzer_audio_codec_dev_resume(void)
{
    return analyzer_audio_codec_set_fs(CODEC_DEFAULT_SAMPLE_RATE, CODEC_DEFAULT_BIT_WIDTH, CODEC_DEFAULT_CHANNEL);
}

// The board pack defines the shared I2C bus but no audio devices. Keep the
// analyzer's full-duplex I2S0 wiring, ADC and speaker on the same data interface.
static esp_err_t init_audio_data(const audio_codec_data_if_t **data)
{
    i2s_chan_handle_t tx = NULL, rx = NULL;
    i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channel.auto_clear = true;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&channel, &tx, &rx), TAG, "Create I2S0");

    // The codecs switch to the requested stereo format when opened below.
    const i2s_std_config_t initial = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(22050),
        .slot_cfg = I2S_STD_PHILIP_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = GPIO_NUM_19,
            .bclk = GPIO_NUM_20,
            .ws = GPIO_NUM_22,
            .dout = GPIO_NUM_23,
            .din = GPIO_NUM_21,
        },
    };
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx, &initial), TAG, "Configure TX");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(tx), TAG, "Enable TX");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(rx, &initial), TAG, "Configure RX");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(rx), TAG, "Enable RX");
    audio_codec_i2s_cfg_t cfg = {.port = I2S_NUM_0, .rx_handle = rx, .tx_handle = tx};
    *data = audio_codec_new_i2s_data(&cfg);
    return *data ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t analyzer_audio_init(void)
{
    if (_is_audio_init) {
        return ESP_OK;
    }

    i2c_master_bus_handle_t bus = NULL;
    void *config = NULL;
    ESP_RETURN_ON_ERROR(c6_get_i2c(&bus), TAG, "Get shared bus");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_periph_config("i2c_master", &config), TAG, "Get I2C port");
    const audio_codec_data_if_t *data = NULL;
    ESP_RETURN_ON_ERROR(init_audio_data(&data), TAG, "Start audio interface");

    audio_codec_i2c_cfg_t control = {
        .port = ((const i2c_master_bus_config_t *)config)->i2c_port,
        .bus_handle = bus,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
    };
    es8311_codec_cfg_t dac = {
        .ctrl_if = audio_codec_new_i2c_ctrl(&control),
        .gpio_if = audio_codec_new_gpio(),
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC,
        .pa_pin = GPIO_NUM_6,
        .pa_reverted = false,
        .use_mclk = true,
        .hw_gain = {.pa_voltage = 5.0, .codec_dac_voltage = 3.3},
    };
    ESP_RETURN_ON_FALSE(dac.ctrl_if && dac.gpio_if, ESP_ERR_NO_MEM, TAG, "ES8311 control");
    esp_codec_dev_cfg_t speaker = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = es8311_codec_new(&dac),
        .data_if = data,
    };
    ESP_RETURN_ON_FALSE(speaker.codec_if, ESP_FAIL, TAG, "ES8311 driver");
    play_dev_handle = esp_codec_dev_new(&speaker);
    ESP_RETURN_ON_FALSE(play_dev_handle, ESP_FAIL, TAG, "ES8311 device");

    control.addr = ES7210_CODEC_DEFAULT_ADDR;
    es7210_codec_cfg_t adc = {.ctrl_if = audio_codec_new_i2c_ctrl(&control)};
    ESP_RETURN_ON_FALSE(adc.ctrl_if, ESP_ERR_NO_MEM, TAG, "ES7210 control");
    esp_codec_dev_cfg_t microphone = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN,
        .codec_if = es7210_codec_new(&adc),
        .data_if = data,
    };
    ESP_RETURN_ON_FALSE(microphone.codec_if, ESP_FAIL, TAG, "ES7210 driver");
    record_dev_handle = esp_codec_dev_new(&microphone);
    ESP_RETURN_ON_FALSE(record_dev_handle, ESP_FAIL, TAG, "ES7210 device");

    ESP_RETURN_ON_ERROR(analyzer_audio_codec_dev_resume(), TAG, "Open codecs");
    _is_audio_init = true;
    return ESP_OK;
}

esp_err_t analyzer_audio_player_init(void)
{
    if (_is_player_init) {
        return ESP_OK;
    }

    audio_player_config_t config = { .mute_fn = audio_mute_function,
                                     .write_fn = analyzer_audio_write,
                                     .clk_set_fn = analyzer_audio_codec_set_fs,
                                     .priority = 5
                                   };
    ESP_RETURN_ON_ERROR(audio_player_new(config), TAG, "audio_player_init failed");
    audio_player_callback_register(audio_callback, NULL);

    _is_player_init = true;

    return ESP_OK;
}

esp_err_t analyzer_audio_player_del(void)
{
    _is_player_init = false;

    ESP_RETURN_ON_ERROR(audio_player_delete(), TAG, "audio_player_delete failed");

    return ESP_OK;
}

esp_err_t analyzer_audio_file_instance_init(const char *path, file_iterator_instance_t **ret_instance)
{
    ESP_RETURN_ON_FALSE(path, ESP_FAIL, TAG, "path is NULL");
    ESP_RETURN_ON_FALSE(ret_instance, ESP_FAIL, TAG, "ret_instance is NULL");

    file_iterator_instance_t *file_iterator = file_iterator_new(path);
    ESP_RETURN_ON_FALSE(file_iterator, ESP_FAIL, TAG, "file_iterator_new failed, %s", path);

    *ret_instance = file_iterator;

    return ESP_OK;
}

esp_err_t analyzer_audio_player_play_index(file_iterator_instance_t *instance, int index)
{
    ESP_RETURN_ON_FALSE(instance, ESP_FAIL, TAG, "instance is NULL");

    ESP_LOGI(TAG, "play_index(%d)", index);
    char filename[128];
    int retval = file_iterator_get_full_path_from_index(instance, index, filename, sizeof(filename));
    ESP_RETURN_ON_FALSE(retval != 0, ESP_FAIL, TAG, "file_iterator_get_full_path_from_index failed");

    ESP_LOGI(TAG, "opening file '%s'", filename);
    FILE *fp = fopen(filename, "rb");
    ESP_RETURN_ON_FALSE(fp, ESP_FAIL, TAG, "unable to open file");

    ESP_LOGI(TAG, "Playing '%s'", filename);
    ESP_RETURN_ON_ERROR(audio_player_play(fp), TAG, "audio_player_play failed");

    memcpy(audio_file_path, filename, sizeof(audio_file_path));

    return ESP_OK;
}

esp_err_t analyzer_audio_player_play_file(const char *file_path)
{
    ESP_LOGI(TAG, "opening file '%s'", file_path);
    FILE *fp = fopen(file_path, "rb");
    ESP_RETURN_ON_FALSE(fp, ESP_FAIL, TAG, "unable to open file");

    ESP_LOGI(TAG, "Playing '%s'", file_path);
    ESP_RETURN_ON_ERROR(audio_player_play(fp), TAG, "audio_player_play failed");

    memcpy(audio_file_path, file_path, sizeof(audio_file_path));

    return ESP_OK;
}

void analyzer_audio_player_register_callback(audio_player_cb_t cb, void *user_data)
{
    audio_idle_callback = cb;
    audio_idle_cb_user_data = user_data;
}

bool analyzer_audio_player_is_playing_by_path(const char *file_path)
{
    return (strcmp(audio_file_path, file_path) == 0);
}

bool analyzer_audio_player_is_playing_by_index(file_iterator_instance_t *instance, int index)
{
    return (index == file_iterator_get_index(instance));
}
