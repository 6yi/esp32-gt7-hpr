#include <arpa/inet.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "usb/hid.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"

static const char *TAG = "gt7_hpr";

static constexpr gpio_num_t APP_QUIT_PIN = GPIO_NUM_0;
static constexpr size_t APP_EVENT_QUEUE_LEN = 16;
static constexpr uint8_t DEVICE_TYPE_P1000 = 0;
static constexpr uint8_t DEVICE_TYPE_P500  = 1;
static constexpr uint8_t DEVICE_TYPE_P700  = 2;
static constexpr uint8_t DEVICE_TYPE_P2000 = 3;

static constexpr uint16_t DEVICE_VIDS[] = {0x0483, 0x3670, 0x3670, 0x3670};
static constexpr uint16_t DEVICE_PIDS[] = {0x0525, 0x0903, 0x0905, 0x0902};
static constexpr const char *DEVICE_NAMES[] = {"P1000", "P500", "P700", "P2000"};
static constexpr uint8_t DEVICE_TYPE_COUNT = 4;

static constexpr uint16_t GT7_SEND_PORT = 33739;
static constexpr uint16_t GT7_RECV_PORT = 33740;
static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 1000;
static constexpr uint32_t PACKET_TIMEOUT_MS = 1500;
static constexpr uint32_t HPR_PHASE2_DELAY_MS = 60;
static constexpr uint32_t FAN_SIGNAL_HOLD_MS = 1200;
static constexpr gpio_num_t FAN1_PWM_PIN = GPIO_NUM_4;
static constexpr gpio_num_t FAN2_PWM_PIN = GPIO_NUM_5;
static constexpr uint32_t FAN_PWM_FREQ_HZ = 25000;
static constexpr ledc_timer_t FAN_PWM_TIMER = LEDC_TIMER_0;
static constexpr ledc_mode_t FAN_PWM_MODE = LEDC_LOW_SPEED_MODE;
static constexpr ledc_channel_t FAN1_PWM_CHANNEL = LEDC_CHANNEL_0;
static constexpr ledc_channel_t FAN2_PWM_CHANNEL = LEDC_CHANNEL_1;
static constexpr ledc_timer_bit_t FAN_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
static constexpr uint32_t FAN_PWM_MAX_DUTY = 255;
static constexpr size_t FAN_CURVE_POINTS_MAX_LEN = 512;
static constexpr size_t FAN_CURVE_POINT_COUNT_MAX = 5;
static constexpr uint8_t FAN_CURVE_FIXED_POSITIONS[5] = {20, 40, 60, 80, 100};

struct Settings {
    char wifi_ssid[64];
    char wifi_password[64];
    char ps5_ip[32];
    uint8_t device_type;
    uint8_t abs_channel;
    uint8_t tc_channel;
    uint8_t rpm_channel;
    float abs_strength_pct;
    float abs_pulse_hz;
    float abs_brake_trigger_pct;
    uint8_t abs_freq_min;
    uint8_t abs_freq_max;
    uint8_t abs_amp_min;
    uint8_t abs_amp_max;
    float tc_strength_pct;
    float tc_pulse_hz;
    float tc_throttle_trigger_pct;
    uint8_t tc_freq_min;
    uint8_t tc_freq_max;
    uint8_t tc_amp_min;
    uint8_t tc_amp_max;
    uint8_t rpm_enable;
    float rpm_strength_pct;
    float rpm_pulse_hz;
    float rpm_trigger_pct;
    uint8_t rpm_freq_min;
    uint8_t rpm_freq_max;
    uint8_t rpm_amp_min;
    uint8_t rpm_amp_max;
    float fan_min_speed_kph;
    float fan_max_speed_kph;
    uint8_t fan_min_pwm_pct;
    uint8_t fan_max_pwm_pct;
    uint16_t fan_response_ms;
    uint8_t fan_curve_pwm[5];
    char fan_curve_points[FAN_CURVE_POINTS_MAX_LEN];
};

struct FanCurvePoint {
    uint8_t pos_pct;
    uint8_t pwm_pct;
};

struct Telemetry {
    uint32_t packet_id;
    float speed_kph;
    float rpm;
    uint16_t rpm_alert_min;
    uint16_t rpm_alert_max;
    uint16_t rpm_calc_max_speed;
    float throttle_pct;
    float brake_pct;
    uint16_t flags;
    bool in_race;
    bool is_paused;
    bool tc_active;
    bool rev_limiter_flashing;
    float front_brake_slip_avg;
    float front_brake_slip_max;
    float rear_brake_slip_avg;
    float front_rear_brake_slip_delta;
    float abs_raw_pct;
    float front_spin_slip_avg;
    float rear_spin_slip_avg;
    float axle_spin_slip_max;
    float tc_raw_pct;
};

struct EffectState {
    bool latched;
    float shaped_pct;
    float output_pct;
};

struct AbsGateState {
    float on_candidate_ms;
    float off_candidate_ms;
    bool latched;
};

struct RuntimeState {
    Telemetry latest;
    float abs_output_pct;
    bool abs_latched;
    float tc_output_pct;
    bool tc_latched;
    float rpm_output_pct;
    bool rpm_latched;
    float fan_output_pct;
    uint32_t last_packet_ms;
    uint32_t manual_abs_test_until_ms;
    uint32_t manual_tc_test_until_ms;
};

typedef enum {
    APP_EVENT_QUIT = 0,
    APP_EVENT_HID_DRIVER,
} app_event_group_t;

typedef struct {
    app_event_group_t group;
    union {
        struct {
            hid_host_device_handle_t handle;
            hid_host_driver_event_t event;
            void *arg;
        } hid;
    };
} app_event_t;

static QueueHandle_t s_app_queue;
static SemaphoreHandle_t s_state_mutex;
static httpd_handle_t s_http_server;
static Settings s_settings = {};
static RuntimeState s_runtime = {};
static bool s_wifi_sta_connected = false;
static char s_wifi_sta_ip[16] = "-";
static char s_wifi_ap_ip[16] = "-";
static hid_host_device_handle_t s_p1000_handle = nullptr;
static uint32_t s_last_hpr_command[3] = {0xffffffffUL, 0xffffffffUL, 0xffffffffUL};

static float clamp01(float v) {
    return std::min(1.0f, std::max(0.0f, v));
}

static float clampf(float v, float min_v, float max_v) {
    return std::min(max_v, std::max(min_v, v));
}

static uint8_t clamp_byte(int v, int min_v, int max_v) {
    return static_cast<uint8_t>(std::min(max_v, std::max(min_v, v)));
}

static uint8_t clamp_channel(int v) {
    return clamp_byte(v, 0, 2);
}

static float maxf(float a, float b) {
    return a > b ? a : b;
}

static float move_towards(float current, float target, float max_step) {
    if (target > current) {
        return (current + max_step < target) ? (current + max_step) : target;
    }
    return (current - max_step > target) ? (current - max_step) : target;
}

static float map_range_clamped(float value, float in_min, float in_max, float out_min, float out_max) {
    if (in_max <= in_min) {
        return out_min;
    }
    float ratio = clamp01((value - in_min) / (in_max - in_min));
    return out_min + ((out_max - out_min) * ratio);
}

static float lerpf(float a, float b, float t) {
    return a + ((b - a) * t);
}

static void fan_curve_points_to_string(const std::vector<FanCurvePoint> &points, char *out, size_t out_len) {
    if (out_len == 0) {
        return;
    }
    out[0] = '\0';
    size_t used = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        int written = snprintf(out + used, out_len - used, "%s%u:%u",
                               i == 0 ? "" : ",",
                               points[i].pos_pct,
                               points[i].pwm_pct);
        if (written <= 0 || static_cast<size_t>(written) >= out_len - used) {
            break;
        }
        used += static_cast<size_t>(written);
    }
}

static std::vector<FanCurvePoint> parse_fan_curve_points(const char *encoded) {
    std::vector<FanCurvePoint> points;
    if (encoded == nullptr || *encoded == '\0') {
        return points;
    }

    const char *p = encoded;
    while (*p != '\0') {
        char *end = nullptr;
        long pos = strtol(p, &end, 10);
        if (end == p || *end != ':') {
            break;
        }
        p = end + 1;
        long pwm = strtol(p, &end, 10);
        if (end == p) {
            break;
        }
        points.push_back({static_cast<uint8_t>(std::max(0L, std::min(100L, pos))),
                          static_cast<uint8_t>(std::max(0L, std::min(100L, pwm)))});
        p = (*end == ',') ? (end + 1) : end;
        if (*end == '\0') {
            break;
        }
    }
    return points;
}

static std::vector<FanCurvePoint> sanitize_fan_curve_points(std::vector<FanCurvePoint> points, uint8_t min_pwm, uint8_t max_pwm) {
    std::vector<FanCurvePoint> sanitized;
    for (const auto &point : points) {
        sanitized.push_back({
            clamp_byte(point.pos_pct, 1, 100),
            clamp_byte(point.pwm_pct, min_pwm, max_pwm),
        });
    }
    std::sort(sanitized.begin(), sanitized.end(), [](const FanCurvePoint &a, const FanCurvePoint &b) {
        return a.pos_pct < b.pos_pct;
    });

    std::vector<FanCurvePoint> deduped;
    for (const auto &point : sanitized) {
        if (!deduped.empty() && deduped.back().pos_pct == point.pos_pct) {
            deduped.back().pwm_pct = point.pwm_pct;
        } else {
            deduped.push_back(point);
        }
    }

    if (deduped.size() > FAN_CURVE_POINT_COUNT_MAX) {
        deduped.resize(FAN_CURVE_POINT_COUNT_MAX);
    }

    if (deduped.empty()) {
        deduped.push_back({20, clamp_byte(min_pwm + ((max_pwm - min_pwm) * 1 / 5), min_pwm, max_pwm)});
        deduped.push_back({40, clamp_byte(min_pwm + ((max_pwm - min_pwm) * 2 / 5), min_pwm, max_pwm)});
        deduped.push_back({60, clamp_byte(min_pwm + ((max_pwm - min_pwm) * 3 / 5), min_pwm, max_pwm)});
        deduped.push_back({80, clamp_byte(min_pwm + ((max_pwm - min_pwm) * 4 / 5), min_pwm, max_pwm)});
        deduped.push_back({100, max_pwm});
    }
    return deduped;
}

static uint8_t sample_fan_curve_pwm(const std::vector<FanCurvePoint> &points, uint8_t min_pwm, uint8_t max_pwm, uint8_t pos_pct) {
    if (points.empty()) {
        return clamp_byte(min_pwm, min_pwm, max_pwm);
    }

    float x = pos_pct / 100.0f;
    float prev_x = 0.0f;
    float prev_y = static_cast<float>(min_pwm);
    for (const auto &point : points) {
        float cur_x = point.pos_pct / 100.0f;
        float cur_y = static_cast<float>(point.pwm_pct);
        if (x <= cur_x) {
            return clamp_byte(static_cast<int>(lroundf(lerpf(prev_y, cur_y, (x - prev_x) / std::max(0.001f, cur_x - prev_x)))), min_pwm, max_pwm);
        }
        prev_x = cur_x;
        prev_y = cur_y;
    }
    return clamp_byte(static_cast<int>(lroundf(lerpf(prev_y, static_cast<float>(max_pwm),
                                                     (x - prev_x) / std::max(0.001f, 1.0f - prev_x)))), min_pwm, max_pwm);
}

static std::vector<FanCurvePoint> normalize_fixed_fan_curve_points(std::vector<FanCurvePoint> points, uint8_t min_pwm, uint8_t max_pwm) {
    std::vector<FanCurvePoint> sanitized = sanitize_fan_curve_points(std::move(points), min_pwm, max_pwm);
    const uint8_t fixed_positions[5] = {20, 40, 60, 80, 100};
    std::vector<FanCurvePoint> normalized;
    normalized.reserve(5);
    for (uint8_t pos : fixed_positions) {
        normalized.push_back({pos, sample_fan_curve_pwm(sanitized, min_pwm, max_pwm, pos)});
    }
    normalized.back().pwm_pct = max_pwm;
    return normalized;
}

static float fan_curve_output(const Settings *settings, float speed_kph) {
    if (settings->fan_max_speed_kph <= settings->fan_min_speed_kph) {
        return settings->fan_min_pwm_pct;
    }

    float ratio = clamp01((speed_kph - settings->fan_min_speed_kph) / (settings->fan_max_speed_kph - settings->fan_min_speed_kph));
    std::vector<FanCurvePoint> points;
    points.reserve(5);
    for (size_t i = 0; i < 5; ++i) {
        points.push_back({FAN_CURVE_FIXED_POSITIONS[i], settings->fan_curve_pwm[i]});
    }

    float prev_x = 0.0f;
    float prev_y = static_cast<float>(settings->fan_min_pwm_pct);
    for (const auto &point : points) {
        float x = point.pos_pct / 100.0f;
        float y = static_cast<float>(point.pwm_pct);
        if (ratio <= x) {
            return lerpf(prev_y, y, (ratio - prev_x) / std::max(0.001f, x - prev_x));
        }
        prev_x = x;
        prev_y = y;
    }
    return prev_y;
}

static void get_fan_curve_preview_points(const Settings &settings, FanCurvePoint out_points[5]) {
    for (int i = 0; i < 5; ++i) {
        out_points[i] = {
            FAN_CURVE_FIXED_POSITIONS[i],
            settings.fan_curve_pwm[i],
        };
    }
}

static uint32_t load_le32(const uint8_t *data, size_t offset) {
    return static_cast<uint32_t>(data[offset]) |
           (static_cast<uint32_t>(data[offset + 1]) << 8) |
           (static_cast<uint32_t>(data[offset + 2]) << 16) |
           (static_cast<uint32_t>(data[offset + 3]) << 24);
}

static uint16_t load_le16(const uint8_t *data, size_t offset) {
    return static_cast<uint16_t>(data[offset]) |
           (static_cast<uint16_t>(data[offset + 1]) << 8);
}

static float load_float32(const uint8_t *data, size_t offset) {
    uint32_t bits = load_le32(data, offset);
    float value = 0;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint32_t rotl32(uint32_t value, int shift) {
    return (value << shift) | (value >> (32 - shift));
}

static void salsa20_block(const uint8_t *key, const uint8_t *nonce, uint64_t counter, uint8_t out[64]) {
    const uint32_t sigma[4] = {0x61707865, 0x3320646e, 0x79622d32, 0x6b206574};
    uint32_t state[16] = {};
    uint32_t working[16] = {};

    state[0] = sigma[0];
    state[1] = load_le32(key, 0);
    state[2] = load_le32(key, 4);
    state[3] = load_le32(key, 8);
    state[4] = load_le32(key, 12);
    state[5] = sigma[1];
    state[6] = load_le32(nonce, 0);
    state[7] = load_le32(nonce, 4);
    state[8] = static_cast<uint32_t>(counter & 0xffffffffULL);
    state[9] = static_cast<uint32_t>((counter >> 32) & 0xffffffffULL);
    state[10] = sigma[2];
    state[11] = load_le32(key, 16);
    state[12] = load_le32(key, 20);
    state[13] = load_le32(key, 24);
    state[14] = load_le32(key, 28);
    state[15] = sigma[3];

    memcpy(working, state, sizeof(state));
    for (int i = 0; i < 10; ++i) {
        working[4] ^= rotl32(working[0] + working[12], 7);
        working[8] ^= rotl32(working[4] + working[0], 9);
        working[12] ^= rotl32(working[8] + working[4], 13);
        working[0] ^= rotl32(working[12] + working[8], 18);

        working[9] ^= rotl32(working[5] + working[1], 7);
        working[13] ^= rotl32(working[9] + working[5], 9);
        working[1] ^= rotl32(working[13] + working[9], 13);
        working[5] ^= rotl32(working[1] + working[13], 18);

        working[14] ^= rotl32(working[10] + working[6], 7);
        working[2] ^= rotl32(working[14] + working[10], 9);
        working[6] ^= rotl32(working[2] + working[14], 13);
        working[10] ^= rotl32(working[6] + working[2], 18);

        working[3] ^= rotl32(working[15] + working[11], 7);
        working[7] ^= rotl32(working[3] + working[15], 9);
        working[11] ^= rotl32(working[7] + working[3], 13);
        working[15] ^= rotl32(working[11] + working[7], 18);

        working[1] ^= rotl32(working[0] + working[3], 7);
        working[2] ^= rotl32(working[1] + working[0], 9);
        working[3] ^= rotl32(working[2] + working[1], 13);
        working[0] ^= rotl32(working[3] + working[2], 18);

        working[6] ^= rotl32(working[5] + working[4], 7);
        working[7] ^= rotl32(working[6] + working[5], 9);
        working[4] ^= rotl32(working[7] + working[6], 13);
        working[5] ^= rotl32(working[4] + working[7], 18);

        working[11] ^= rotl32(working[10] + working[9], 7);
        working[8] ^= rotl32(working[11] + working[10], 9);
        working[9] ^= rotl32(working[8] + working[11], 13);
        working[10] ^= rotl32(working[9] + working[8], 18);

        working[12] ^= rotl32(working[15] + working[14], 7);
        working[13] ^= rotl32(working[12] + working[15], 9);
        working[14] ^= rotl32(working[13] + working[12], 13);
        working[15] ^= rotl32(working[14] + working[13], 18);
    }

    for (int i = 0; i < 16; ++i) {
        uint32_t word = working[i] + state[i];
        out[i * 4 + 0] = static_cast<uint8_t>(word & 0xff);
        out[i * 4 + 1] = static_cast<uint8_t>((word >> 8) & 0xff);
        out[i * 4 + 2] = static_cast<uint8_t>((word >> 16) & 0xff);
        out[i * 4 + 3] = static_cast<uint8_t>((word >> 24) & 0xff);
    }
}

static bool decrypt_gt7_packet(const uint8_t *packet, size_t len, uint8_t *out) {
    static const uint8_t key[32] = {
        0x53, 0x69, 0x6d, 0x75, 0x6c, 0x61, 0x74, 0x6f,
        0x72, 0x20, 0x49, 0x6e, 0x74, 0x65, 0x72, 0x66,
        0x61, 0x63, 0x65, 0x20, 0x50, 0x61, 0x63, 0x6b,
        0x65, 0x74, 0x20, 0x47, 0x54, 0x37, 0x20, 0x76,
    };
    if (len < 0x44) {
        return false;
    }

    uint32_t iv1 = load_le32(packet, 0x40);
    uint32_t iv2 = iv1 ^ 0xDEADBEAF;
    uint8_t nonce[8] = {
        static_cast<uint8_t>(iv2), static_cast<uint8_t>(iv2 >> 8), static_cast<uint8_t>(iv2 >> 16), static_cast<uint8_t>(iv2 >> 24),
        static_cast<uint8_t>(iv1), static_cast<uint8_t>(iv1 >> 8), static_cast<uint8_t>(iv1 >> 16), static_cast<uint8_t>(iv1 >> 24),
    };

    uint64_t counter = 0;
    for (size_t offset = 0; offset < len; offset += 64) {
        uint8_t stream[64];
        salsa20_block(key, nonce, counter++, stream);
        size_t chunk = std::min<size_t>(64, len - offset);
        for (size_t i = 0; i < chunk; ++i) {
            out[offset + i] = packet[offset + i] ^ stream[i];
        }
    }

    return load_le32(out, 0) == 0x47375330;
}

static bool parse_telemetry(const uint8_t *data, size_t len, Telemetry *t) {
    if (len < 0x128 || t == nullptr) {
        return false;
    }
    memset(t, 0, sizeof(*t));
    t->packet_id = load_le32(data, 0x70);
    t->speed_kph = load_float32(data, 0x4C) * 3.6f;
    t->rpm = load_float32(data, 0x3C);
    t->rpm_alert_min = load_le16(data, 0x88);
    t->rpm_alert_max = load_le16(data, 0x8A);
    t->rpm_calc_max_speed = load_le16(data, 0x8C);
    t->throttle_pct = static_cast<float>(data[0x91]) / 2.55f;
    t->brake_pct = static_cast<float>(data[0x92]) / 2.55f;
    t->flags = load_le16(data, 0x8E);
    t->in_race = (t->flags & (1 << 0)) != 0;
    t->is_paused = (t->flags & (1 << 1)) != 0;
    t->tc_active = (t->flags & (1 << 11)) != 0;
    t->rev_limiter_flashing = (t->flags & (1 << 5)) != 0;

    float tyre_diameter_fl = load_float32(data, 0xB4);
    float tyre_diameter_fr = load_float32(data, 0xB8);
    float tyre_diameter_rl = load_float32(data, 0xBC);
    float tyre_diameter_rr = load_float32(data, 0xC0);

    float wheel_fl = fabsf(3.6f * tyre_diameter_fl * load_float32(data, 0xA4));
    float wheel_fr = fabsf(3.6f * tyre_diameter_fr * load_float32(data, 0xA8));
    float wheel_rl = fabsf(3.6f * tyre_diameter_rl * load_float32(data, 0xAC));
    float wheel_rr = fabsf(3.6f * tyre_diameter_rr * load_float32(data, 0xB0));

    float car_speed_ref = std::max(1.0f, t->speed_kph);
    float fl_ratio = wheel_fl / car_speed_ref;
    float fr_ratio = wheel_fr / car_speed_ref;
    float rl_ratio = wheel_rl / car_speed_ref;
    float rr_ratio = wheel_rr / car_speed_ref;

    float fl_brake_slip = clamp01(1.0f - fl_ratio);
    float fr_brake_slip = clamp01(1.0f - fr_ratio);
    float rl_brake_slip = clamp01(1.0f - rl_ratio);
    float rr_brake_slip = clamp01(1.0f - rr_ratio);
    float fl_spin_slip = clamp01(fl_ratio - 1.0f);
    float fr_spin_slip = clamp01(fr_ratio - 1.0f);
    float rl_spin_slip = clamp01(rl_ratio - 1.0f);
    float rr_spin_slip = clamp01(rr_ratio - 1.0f);
    t->front_brake_slip_avg = (fl_brake_slip + fr_brake_slip) * 0.5f;
    t->front_brake_slip_max = maxf(fl_brake_slip, fr_brake_slip);
    t->rear_brake_slip_avg = (rl_brake_slip + rr_brake_slip) * 0.5f;
    t->front_rear_brake_slip_delta = maxf(0.0f, t->front_brake_slip_avg - t->rear_brake_slip_avg);
    t->front_spin_slip_avg = (fl_spin_slip + fr_spin_slip) * 0.5f;
    t->rear_spin_slip_avg = (rl_spin_slip + rr_spin_slip) * 0.5f;
    t->axle_spin_slip_max = maxf(t->front_spin_slip_avg, t->rear_spin_slip_avg);

    bool abs_eligible = t->in_race &&
                        !t->is_paused &&
                        t->speed_kph >= 18.0f &&
                        t->throttle_pct < 12.0f &&
                        t->brake_pct > 90.0f &&
                        t->front_brake_slip_max >= 0.06f &&
                        (t->front_brake_slip_avg >= 0.03f || t->front_rear_brake_slip_delta >= 0.012f);
    if (abs_eligible) {
        float abs_brake_factor = clamp01((t->brake_pct - 90.0f) / 10.0f);
        float abs_max_factor = clamp01((t->front_brake_slip_max - 0.04f) / 0.18f);
        float abs_avg_factor = clamp01((t->front_brake_slip_avg - 0.025f) / 0.16f);
        float abs_delta_factor = clamp01((t->front_rear_brake_slip_delta - 0.01f) / 0.12f);
        float abs_support_factor = maxf(abs_avg_factor, abs_delta_factor);
        float abs_evidence = clamp01((0.7f * abs_max_factor) + (0.3f * abs_support_factor));
        t->abs_raw_pct = 100.0f * clamp01(abs_evidence * (0.6f + (0.4f * abs_brake_factor)));
    }

    bool tc_eligible = t->in_race &&
                       !t->is_paused &&
                       t->tc_active &&
                       t->speed_kph >= 5.0f;
    if (tc_eligible) {
        float tc_throttle_factor = clamp01((t->throttle_pct - 10.0f) / 90.0f);
        float tc_axle_factor = clamp01((t->axle_spin_slip_max - 0.01f) / 0.24f);
        float tc_bias_factor = clamp01((fabsf(t->front_spin_slip_avg - t->rear_spin_slip_avg)) / 0.20f);
        float tc_evidence = maxf(0.55f, clamp01((0.7f * tc_axle_factor) + (0.3f * tc_bias_factor)));
        t->tc_raw_pct = 100.0f * clamp01(tc_evidence * (0.5f + (0.5f * tc_throttle_factor)));
    }
    return true;
}

static void update_rpm_gate(AbsGateState *state, const Telemetry *t, const Settings *settings, bool effects_enabled, float dt) {
    float rpm_limit = 0.0f;
    if (t->rpm_alert_max > 100) {
        rpm_limit = static_cast<float>(t->rpm_alert_max);
    } else if (t->rpm_alert_min > 100) {
        rpm_limit = static_cast<float>(t->rpm_alert_min);
    }
    float trigger_rpm = rpm_limit * (settings->rpm_trigger_pct / 100.0f);
    bool candidate_on = effects_enabled &&
                        settings->rpm_enable != 0 &&
                        t->in_race &&
                        !t->is_paused &&
                        t->speed_kph >= 5.0f &&
                        t->throttle_pct >= 20.0f &&
                        rpm_limit > 100.0f &&
                        t->rpm >= trigger_rpm;

    bool candidate_off = !effects_enabled ||
                         settings->rpm_enable == 0 ||
                         !t->in_race ||
                         t->is_paused ||
                         t->speed_kph < 3.0f ||
                         t->throttle_pct < 12.0f ||
                         rpm_limit <= 100.0f ||
                         t->rpm < (trigger_rpm - 250.0f);

    state->on_candidate_ms = candidate_on ? state->on_candidate_ms + (dt * 1000.0f) : 0.0f;
    state->off_candidate_ms = candidate_off ? state->off_candidate_ms + (dt * 1000.0f) : 0.0f;

    if (!state->latched && state->on_candidate_ms >= 8.0f) {
        state->latched = true;
        state->off_candidate_ms = 0.0f;
    } else if (state->latched && state->off_candidate_ms >= 18.0f) {
        state->latched = false;
        state->on_candidate_ms = 0.0f;
    }
}

static void update_abs_gate(AbsGateState *state, const Telemetry *t, const Settings *settings, bool effects_enabled, float dt) {
    bool candidate_on = effects_enabled &&
                        t->brake_pct > settings->abs_brake_trigger_pct &&
                        t->throttle_pct < 12.0f &&
                        t->speed_kph >= 18.0f &&
                        t->front_brake_slip_max >= 0.06f &&
                        (t->front_brake_slip_avg >= 0.03f || t->front_rear_brake_slip_delta >= 0.012f) &&
                        t->abs_raw_pct >= 6.0f;

    float brake_off = std::max(0.0f, settings->abs_brake_trigger_pct - 6.0f);
    bool candidate_off = !effects_enabled ||
                         t->brake_pct < brake_off ||
                         t->speed_kph < 8.0f ||
                         t->front_brake_slip_max < 0.025f ||
                         (t->front_brake_slip_avg < 0.015f && t->front_rear_brake_slip_delta < 0.006f) ||
                         t->abs_raw_pct <= 1.5f;

    state->on_candidate_ms = candidate_on ? state->on_candidate_ms + (dt * 1000.0f) : 0.0f;
    state->off_candidate_ms = candidate_off ? state->off_candidate_ms + (dt * 1000.0f) : 0.0f;

    if (!state->latched && state->on_candidate_ms >= 20.0f) {
        state->latched = true;
        state->off_candidate_ms = 0.0f;
    } else if (state->latched && state->off_candidate_ms >= 20.0f) {
        state->latched = false;
        state->on_candidate_ms = 0.0f;
    }
}

static void update_tc_gate(AbsGateState *state, const Telemetry *t, const Settings *settings, bool effects_enabled, float dt) {
    bool candidate_on = effects_enabled &&
                        t->tc_active &&
                        t->throttle_pct >= settings->tc_throttle_trigger_pct &&
                        t->speed_kph >= 5.0f &&
                        t->tc_raw_pct >= 6.0f;

    float throttle_off = std::max(0.0f, settings->tc_throttle_trigger_pct - 8.0f);
    bool candidate_off = !effects_enabled ||
                         !t->tc_active ||
                         t->throttle_pct < throttle_off ||
                         t->speed_kph < 3.0f ||
                         t->tc_raw_pct <= 1.5f;

    state->on_candidate_ms = candidate_on ? state->on_candidate_ms + (dt * 1000.0f) : 0.0f;
    state->off_candidate_ms = candidate_off ? state->off_candidate_ms + (dt * 1000.0f) : 0.0f;

    if (!state->latched && state->on_candidate_ms >= 20.0f) {
        state->latched = true;
        state->off_candidate_ms = 0.0f;
    } else if (state->latched && state->off_candidate_ms >= 20.0f) {
        state->latched = false;
        state->on_candidate_ms = 0.0f;
    }
}

static void update_effect(EffectState *state, float raw_pct, bool trigger_on, bool trigger_off, float dt, float pulse_hz, uint64_t now_us) {
    if (!state->latched && trigger_on) {
        state->latched = true;
    } else if (state->latched && trigger_off) {
        state->latched = false;
    }

    float target = state->latched ? raw_pct : 0.0f;
    float rise_rate = 650.0f;
    float fall_rate = 900.0f;
    float max_step = (target >= state->shaped_pct ? rise_rate : fall_rate) * dt;
    state->shaped_pct = move_towards(state->shaped_pct, target, max_step);

    if (state->latched && state->shaped_pct > 0.0f) {
        float shaped_norm = clamp01(state->shaped_pct / 100.0f);
        float phase = static_cast<float>(2.0 * M_PI) * pulse_hz * static_cast<float>(now_us) / 1000000.0f;
        float pulse = 0.5f + (0.5f * sinf(phase));
        float pulse_base = 0.18f;
        float dynamic = std::max(0.0f, 1.0f - pulse_base);
        state->output_pct = 100.0f * clamp01(shaped_norm * (pulse_base + (dynamic * pulse)));
    } else {
        state->output_pct = 0.0f;
    }
}

static void update_rpm_effect(EffectState *state, float raw_pct, bool trigger_on, bool trigger_off, float dt, float pulse_hz, uint64_t now_us) {
    if (!state->latched && trigger_on) {
        state->latched = true;
    } else if (state->latched && trigger_off) {
        state->latched = false;
    }

    float target = state->latched ? raw_pct : 0.0f;
    float rise_rate = 1400.0f;
    float fall_rate = 1600.0f;
    float max_step = (target >= state->shaped_pct ? rise_rate : fall_rate) * dt;
    state->shaped_pct = move_towards(state->shaped_pct, target, max_step);

    if (state->latched && state->shaped_pct > 0.0f) {
        float shaped_norm = clamp01(state->shaped_pct / 100.0f);
        float phase = static_cast<float>(pulse_hz) * static_cast<float>(now_us) / 1000000.0f;
        float cycle = phase - floorf(phase);
        float pulse = cycle < 0.22f ? 1.0f : 0.0f;
        float pulse_base = 0.05f;
        float limiter_boost = shaped_norm > 0.92f ? 1.0f : 0.0f;
        state->output_pct = 100.0f * clamp01(shaped_norm * (pulse_base + ((0.95f - pulse_base) * pulse) + (0.18f * limiter_boost)));
    } else {
        state->output_pct = 0.0f;
    }
}

static void make_abs_command(float output_pct, const Settings *settings, uint8_t *state, uint8_t *frequency, uint8_t *amplitude) {
    float scaled_pct = clamp01((output_pct * (settings->abs_strength_pct / 100.0f)) / 100.0f) * 100.0f;
    if (scaled_pct < 6.0f) {
        *state = 0;
        *frequency = 0;
        *amplitude = 0;
        return;
    }

    float output_norm = clamp01(scaled_pct / 100.0f);
    float amplitude_curve = output_norm * output_norm;
    *state = 1;
    *frequency = static_cast<uint8_t>(roundf(map_range_clamped(scaled_pct, 0.0f, 100.0f, settings->abs_freq_min, settings->abs_freq_max)));
    *amplitude = static_cast<uint8_t>(roundf(map_range_clamped(amplitude_curve, 0.0f, 1.0f, settings->abs_amp_min, settings->abs_amp_max)));
}

static void make_tc_command(float output_pct, const Settings *settings, uint8_t *state, uint8_t *frequency, uint8_t *amplitude) {
    float scaled_pct = clamp01((output_pct * (settings->tc_strength_pct / 100.0f)) / 100.0f) * 100.0f;
    if (scaled_pct < 6.0f) {
        *state = 0;
        *frequency = 0;
        *amplitude = 0;
        return;
    }

    float output_norm = clamp01(scaled_pct / 100.0f);
    float amplitude_curve = sqrtf(output_norm);
    *state = 1;
    *frequency = static_cast<uint8_t>(roundf(map_range_clamped(scaled_pct, 0.0f, 100.0f, settings->tc_freq_min, settings->tc_freq_max)));
    *amplitude = static_cast<uint8_t>(roundf(map_range_clamped(amplitude_curve, 0.0f, 1.0f, settings->tc_amp_min, settings->tc_amp_max)));
}

static void make_rpm_command(float output_pct, const Settings *settings, uint8_t *state, uint8_t *frequency, uint8_t *amplitude) {
    float scaled_pct = clamp01((output_pct * (settings->rpm_strength_pct / 100.0f)) / 100.0f) * 100.0f;
    if (settings->rpm_enable == 0 || scaled_pct < 6.0f) {
        *state = 0;
        *frequency = 0;
        *amplitude = 0;
        return;
    }

    float output_norm = clamp01(scaled_pct / 100.0f);
    float amplitude_curve = output_norm;
    *state = 1;
    *frequency = static_cast<uint8_t>(roundf(map_range_clamped(scaled_pct, 0.0f, 100.0f, settings->rpm_freq_min, settings->rpm_freq_max)));
    *amplitude = static_cast<uint8_t>(roundf(map_range_clamped(amplitude_curve, 0.0f, 1.0f, settings->rpm_amp_min, settings->rpm_amp_max)));
}

static void settings_defaults(Settings *s) {
    memset(s, 0, sizeof(*s));
    strncpy(s->ps5_ip, "192.168.2.153", sizeof(s->ps5_ip) - 1);
    s->device_type = DEVICE_TYPE_P1000;
    s->abs_channel = 1;
    s->tc_channel = 2;
    s->rpm_channel = 2;
    s->abs_strength_pct = 100.0f;
    s->abs_pulse_hz = 9.0f;
    s->abs_brake_trigger_pct = 90.0f;
    s->abs_freq_min = 18;
    s->abs_freq_max = 34;
    s->abs_amp_min = 30;
    s->abs_amp_max = 100;
    s->tc_strength_pct = 85.0f;
    s->tc_pulse_hz = 14.0f;
    s->tc_throttle_trigger_pct = 25.0f;
    s->tc_freq_min = 24;
    s->tc_freq_max = 42;
    s->tc_amp_min = 20;
    s->tc_amp_max = 85;
    s->rpm_enable = 0;
    s->rpm_strength_pct = 82.0f;
    s->rpm_pulse_hz = 33.0f;
    s->rpm_trigger_pct = 97.5f;
    s->rpm_freq_min = 38;
    s->rpm_freq_max = 54;
    s->rpm_amp_min = 24;
    s->rpm_amp_max = 82;
    s->fan_min_speed_kph = 30.0f;
    s->fan_max_speed_kph = 180.0f;
    s->fan_min_pwm_pct = 20;
    s->fan_max_pwm_pct = 100;
    s->fan_response_ms = 260;
    s->fan_curve_pwm[0] = 32;
    s->fan_curve_pwm[1] = 52;
    s->fan_curve_pwm[2] = 78;
    s->fan_curve_pwm[3] = 90;
    s->fan_curve_pwm[4] = 100;
    strncpy(s->fan_curve_points, "20:32,40:52,60:78,80:90,100:100", sizeof(s->fan_curve_points) - 1);
}

static void settings_sanitize(Settings *s) {
    s->device_type = (s->device_type < DEVICE_TYPE_COUNT) ? s->device_type : DEVICE_TYPE_P1000;
    s->abs_channel = clamp_channel(s->abs_channel);
    s->tc_channel = clamp_channel(s->tc_channel);
    s->rpm_channel = clamp_channel(s->rpm_channel);
    s->abs_strength_pct = clampf(s->abs_strength_pct, 10.0f, 200.0f);
    s->abs_pulse_hz = clampf(s->abs_pulse_hz, 1.0f, 30.0f);
    s->abs_brake_trigger_pct = clampf(s->abs_brake_trigger_pct, 10.0f, 100.0f);
    s->abs_freq_min = clamp_byte(s->abs_freq_min, 1, 60);
    s->abs_freq_max = clamp_byte(s->abs_freq_max, s->abs_freq_min, 80);
    s->abs_amp_min = clamp_byte(s->abs_amp_min, 1, 100);
    s->abs_amp_max = clamp_byte(s->abs_amp_max, s->abs_amp_min, 100);
    s->tc_strength_pct = clampf(s->tc_strength_pct, 10.0f, 200.0f);
    s->tc_pulse_hz = clampf(s->tc_pulse_hz, 1.0f, 40.0f);
    s->tc_throttle_trigger_pct = clampf(s->tc_throttle_trigger_pct, 5.0f, 100.0f);
    s->tc_freq_min = clamp_byte(s->tc_freq_min, 1, 60);
    s->tc_freq_max = clamp_byte(s->tc_freq_max, s->tc_freq_min, 80);
    s->tc_amp_min = clamp_byte(s->tc_amp_min, 1, 100);
    s->tc_amp_max = clamp_byte(s->tc_amp_max, s->tc_amp_min, 100);
    s->rpm_enable = s->rpm_enable ? 1 : 0;
    s->rpm_strength_pct = clampf(s->rpm_strength_pct, 10.0f, 200.0f);
    s->rpm_pulse_hz = clampf(s->rpm_pulse_hz, 1.0f, 60.0f);
    s->rpm_trigger_pct = clampf(s->rpm_trigger_pct, 80.0f, 100.0f);
    s->rpm_freq_min = clamp_byte(s->rpm_freq_min, 1, 60);
    s->rpm_freq_max = clamp_byte(s->rpm_freq_max, s->rpm_freq_min, 80);
    s->rpm_amp_min = clamp_byte(s->rpm_amp_min, 1, 100);
    s->rpm_amp_max = clamp_byte(s->rpm_amp_max, s->rpm_amp_min, 100);
    s->fan_min_speed_kph = clampf(s->fan_min_speed_kph, 0.0f, 300.0f);
    s->fan_max_speed_kph = clampf(s->fan_max_speed_kph, s->fan_min_speed_kph + 1.0f, 400.0f);
    s->fan_min_pwm_pct = clamp_byte(s->fan_min_pwm_pct, 0, 100);
    s->fan_max_pwm_pct = clamp_byte(s->fan_max_pwm_pct, s->fan_min_pwm_pct, 100);
    s->fan_response_ms = static_cast<uint16_t>(std::min(5000, std::max(0, static_cast<int>(s->fan_response_ms))));
    std::vector<FanCurvePoint> points;
    points.reserve(5);
    for (size_t i = 0; i < 5; ++i) {
        s->fan_curve_pwm[i] = clamp_byte(s->fan_curve_pwm[i], s->fan_min_pwm_pct, s->fan_max_pwm_pct);
        points.push_back({FAN_CURVE_FIXED_POSITIONS[i], s->fan_curve_pwm[i]});
    }
    fan_curve_points_to_string(points, s->fan_curve_points, sizeof(s->fan_curve_points));
}

static esp_err_t settings_load() {
    settings_defaults(&s_settings);

    nvs_handle_t nvs;
    esp_err_t err = nvs_open("cfg", NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        return (err == ESP_ERR_NVS_NOT_FOUND) ? ESP_OK : err;
    }

    size_t size = sizeof(s_settings.wifi_ssid);
    nvs_get_str(nvs, "wifi_ssid", s_settings.wifi_ssid, &size);
    size = sizeof(s_settings.wifi_password);
    nvs_get_str(nvs, "wifi_pass", s_settings.wifi_password, &size);
    size = sizeof(s_settings.ps5_ip);
    nvs_get_str(nvs, "ps5_ip", s_settings.ps5_ip, &size);
    nvs_get_u8(nvs, "dev_type", &s_settings.device_type);
    nvs_get_u8(nvs, "abs_ch", &s_settings.abs_channel);
    nvs_get_u8(nvs, "tc_ch", &s_settings.tc_channel);
    nvs_get_u8(nvs, "rpm_ch", &s_settings.rpm_channel);
    size = sizeof(float);
    nvs_get_blob(nvs, "abs_str", &s_settings.abs_strength_pct, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "abs_hz", &s_settings.abs_pulse_hz, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "abs_brk", &s_settings.abs_brake_trigger_pct, &size);
    nvs_get_u8(nvs, "abs_fmin", &s_settings.abs_freq_min);
    nvs_get_u8(nvs, "abs_fmax", &s_settings.abs_freq_max);
    nvs_get_u8(nvs, "abs_amin", &s_settings.abs_amp_min);
    nvs_get_u8(nvs, "abs_amax", &s_settings.abs_amp_max);
    size = sizeof(float);
    nvs_get_blob(nvs, "tc_str", &s_settings.tc_strength_pct, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "tc_hz", &s_settings.tc_pulse_hz, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "tc_thr", &s_settings.tc_throttle_trigger_pct, &size);
    nvs_get_u8(nvs, "tc_fmin", &s_settings.tc_freq_min);
    nvs_get_u8(nvs, "tc_fmax", &s_settings.tc_freq_max);
    nvs_get_u8(nvs, "tc_amin", &s_settings.tc_amp_min);
    nvs_get_u8(nvs, "tc_amax", &s_settings.tc_amp_max);
    nvs_get_u8(nvs, "rpm_en", &s_settings.rpm_enable);
    size = sizeof(float);
    nvs_get_blob(nvs, "rpm_str", &s_settings.rpm_strength_pct, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "rpm_hz", &s_settings.rpm_pulse_hz, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "rpm_pct", &s_settings.rpm_trigger_pct, &size);
    nvs_get_u8(nvs, "rpm_fmin", &s_settings.rpm_freq_min);
    nvs_get_u8(nvs, "rpm_fmax", &s_settings.rpm_freq_max);
    nvs_get_u8(nvs, "rpm_amin", &s_settings.rpm_amp_min);
    nvs_get_u8(nvs, "rpm_amax", &s_settings.rpm_amp_max);
    size = sizeof(float);
    nvs_get_blob(nvs, "fan_vmin", &s_settings.fan_min_speed_kph, &size);
    size = sizeof(float);
    nvs_get_blob(nvs, "fan_vmax", &s_settings.fan_max_speed_kph, &size);
    nvs_get_u8(nvs, "fan_pmin", &s_settings.fan_min_pwm_pct);
    nvs_get_u8(nvs, "fan_pmax", &s_settings.fan_max_pwm_pct);
    nvs_get_u16(nvs, "fan_rsp", &s_settings.fan_response_ms);
    uint8_t fan_curve_absolute = 0;
    esp_err_t fan_abs_err = nvs_get_u8(nvs, "fan_abs", &fan_curve_absolute);
    esp_err_t fan20_err = nvs_get_u8(nvs, "fan_c20", &s_settings.fan_curve_pwm[0]);
    esp_err_t fan40_err = nvs_get_u8(nvs, "fan_c40", &s_settings.fan_curve_pwm[1]);
    esp_err_t fan60_err = nvs_get_u8(nvs, "fan_c60", &s_settings.fan_curve_pwm[2]);
    esp_err_t fan80_err = nvs_get_u8(nvs, "fan_c80", &s_settings.fan_curve_pwm[3]);
    esp_err_t fan100_err = nvs_get_u8(nvs, "fan_c100", &s_settings.fan_curve_pwm[4]);
    if (fan20_err != ESP_OK || fan40_err != ESP_OK || fan60_err != ESP_OK || fan80_err != ESP_OK || fan100_err != ESP_OK) {
        size = sizeof(s_settings.fan_curve_points);
        esp_err_t fan_curve_err = nvs_get_str(nvs, "fan_curve", s_settings.fan_curve_points, &size);
        if (fan_curve_err != ESP_OK) {
            uint8_t x1 = 25, x2 = 50, x3 = 75;
            uint8_t y1 = 32, y2 = 52, y3 = 78;
            nvs_get_u8(nvs, "fan_x1", &x1);
            nvs_get_u8(nvs, "fan_x2", &x2);
            nvs_get_u8(nvs, "fan_x3", &x3);
            if (nvs_get_u8(nvs, "fan_y1", &y1) != ESP_OK) {
                nvs_get_u8(nvs, "fan_r25", &y1);
                nvs_get_u8(nvs, "fan_p25", &y1);
            }
            if (nvs_get_u8(nvs, "fan_y2", &y2) != ESP_OK) {
                nvs_get_u8(nvs, "fan_r50", &y2);
                nvs_get_u8(nvs, "fan_p50", &y2);
            }
            if (nvs_get_u8(nvs, "fan_y3", &y3) != ESP_OK) {
                nvs_get_u8(nvs, "fan_r75", &y3);
                nvs_get_u8(nvs, "fan_p75", &y3);
            }
            std::vector<FanCurvePoint> fallback = {{x1, y1}, {x2, y2}, {x3, y3}};
            fallback = normalize_fixed_fan_curve_points(fallback, s_settings.fan_min_pwm_pct, s_settings.fan_max_pwm_pct);
            for (size_t i = 0; i < 5; ++i) {
                s_settings.fan_curve_pwm[i] = fallback[i].pwm_pct;
            }
        } else {
            std::vector<FanCurvePoint> loaded = normalize_fixed_fan_curve_points(
                parse_fan_curve_points(s_settings.fan_curve_points),
                s_settings.fan_min_pwm_pct,
                s_settings.fan_max_pwm_pct);
            for (size_t i = 0; i < 5; ++i) {
                s_settings.fan_curve_pwm[i] = loaded[i].pwm_pct;
            }
        }
    }
    if (fan_abs_err != ESP_OK || fan_curve_absolute == 0) {
        for (size_t i = 0; i < 5; ++i) {
            s_settings.fan_curve_pwm[i] = clamp_byte(
                static_cast<int>(lroundf((static_cast<float>(s_settings.fan_max_pwm_pct) * s_settings.fan_curve_pwm[i]) / 100.0f)),
                s_settings.fan_min_pwm_pct,
                s_settings.fan_max_pwm_pct);
        }
    }
    nvs_close(nvs);

    settings_sanitize(&s_settings);
    return ESP_OK;
}

static esp_err_t settings_save() {
    nvs_handle_t nvs;
    ESP_RETURN_ON_ERROR(nvs_open("cfg", NVS_READWRITE, &nvs), TAG, "nvs_open");
    ESP_RETURN_ON_ERROR(nvs_set_str(nvs, "wifi_ssid", s_settings.wifi_ssid), TAG, "nvs_set_str ssid");
    ESP_RETURN_ON_ERROR(nvs_set_str(nvs, "wifi_pass", s_settings.wifi_password), TAG, "nvs_set_str pass");
    ESP_RETURN_ON_ERROR(nvs_set_str(nvs, "ps5_ip", s_settings.ps5_ip), TAG, "nvs_set_str ip");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "dev_type", s_settings.device_type), TAG, "nvs_set_u8 dev_type");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "abs_ch", s_settings.abs_channel), TAG, "nvs_set_u8 abs_ch");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "tc_ch", s_settings.tc_channel), TAG, "nvs_set_u8 tc_ch");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_ch", s_settings.rpm_channel), TAG, "nvs_set_u8 rpm_ch");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "abs_str", &s_settings.abs_strength_pct, sizeof(float)), TAG, "nvs_set_blob abs_str");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "abs_hz", &s_settings.abs_pulse_hz, sizeof(float)), TAG, "nvs_set_blob abs_hz");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "abs_brk", &s_settings.abs_brake_trigger_pct, sizeof(float)), TAG, "nvs_set_blob abs_brk");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "abs_fmin", s_settings.abs_freq_min), TAG, "nvs_set_u8 abs_fmin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "abs_fmax", s_settings.abs_freq_max), TAG, "nvs_set_u8 abs_fmax");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "abs_amin", s_settings.abs_amp_min), TAG, "nvs_set_u8 abs_amin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "abs_amax", s_settings.abs_amp_max), TAG, "nvs_set_u8 abs_amax");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "tc_str", &s_settings.tc_strength_pct, sizeof(float)), TAG, "nvs_set_blob tc_str");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "tc_hz", &s_settings.tc_pulse_hz, sizeof(float)), TAG, "nvs_set_blob tc_hz");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "tc_thr", &s_settings.tc_throttle_trigger_pct, sizeof(float)), TAG, "nvs_set_blob tc_thr");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "tc_fmin", s_settings.tc_freq_min), TAG, "nvs_set_u8 tc_fmin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "tc_fmax", s_settings.tc_freq_max), TAG, "nvs_set_u8 tc_fmax");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "tc_amin", s_settings.tc_amp_min), TAG, "nvs_set_u8 tc_amin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "tc_amax", s_settings.tc_amp_max), TAG, "nvs_set_u8 tc_amax");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_en", s_settings.rpm_enable), TAG, "nvs_set_u8 rpm_en");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "rpm_str", &s_settings.rpm_strength_pct, sizeof(float)), TAG, "nvs_set_blob rpm_str");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "rpm_hz", &s_settings.rpm_pulse_hz, sizeof(float)), TAG, "nvs_set_blob rpm_hz");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "rpm_pct", &s_settings.rpm_trigger_pct, sizeof(float)), TAG, "nvs_set_blob rpm_pct");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_fmin", s_settings.rpm_freq_min), TAG, "nvs_set_u8 rpm_fmin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_fmax", s_settings.rpm_freq_max), TAG, "nvs_set_u8 rpm_fmax");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_amin", s_settings.rpm_amp_min), TAG, "nvs_set_u8 rpm_amin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "rpm_amax", s_settings.rpm_amp_max), TAG, "nvs_set_u8 rpm_amax");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "fan_vmin", &s_settings.fan_min_speed_kph, sizeof(float)), TAG, "nvs_set_blob fan_vmin");
    ESP_RETURN_ON_ERROR(nvs_set_blob(nvs, "fan_vmax", &s_settings.fan_max_speed_kph, sizeof(float)), TAG, "nvs_set_blob fan_vmax");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_pmin", s_settings.fan_min_pwm_pct), TAG, "nvs_set_u8 fan_pmin");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_pmax", s_settings.fan_max_pwm_pct), TAG, "nvs_set_u8 fan_pmax");
    ESP_RETURN_ON_ERROR(nvs_set_u16(nvs, "fan_rsp", s_settings.fan_response_ms), TAG, "nvs_set_u16 fan_rsp");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_abs", 1), TAG, "nvs_set_u8 fan_abs");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_c20", s_settings.fan_curve_pwm[0]), TAG, "nvs_set_u8 fan_c20");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_c40", s_settings.fan_curve_pwm[1]), TAG, "nvs_set_u8 fan_c40");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_c60", s_settings.fan_curve_pwm[2]), TAG, "nvs_set_u8 fan_c60");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_c80", s_settings.fan_curve_pwm[3]), TAG, "nvs_set_u8 fan_c80");
    ESP_RETURN_ON_ERROR(nvs_set_u8(nvs, "fan_c100", s_settings.fan_curve_pwm[4]), TAG, "nvs_set_u8 fan_c100");
    ESP_RETURN_ON_ERROR(nvs_set_str(nvs, "fan_curve", s_settings.fan_curve_points), TAG, "nvs_set_str fan_curve");
    ESP_RETURN_ON_ERROR(nvs_commit(nvs), TAG, "nvs_commit");
    nvs_close(nvs);
    return ESP_OK;
}

static void get_ip_string(esp_netif_t *netif, char *out, size_t out_len) {
    esp_netif_ip_info_t ip_info = {};
    if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK) {
        snprintf(out, out_len, IPSTR, IP2STR(&ip_info.ip));
    } else {
        snprintf(out, out_len, "-");
    }
}

static void wifi_event_handler(void *, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            if (s_settings.wifi_ssid[0] != '\0') {
                esp_wifi_connect();
            }
        } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            s_wifi_sta_connected = false;
            snprintf(s_wifi_sta_ip, sizeof(s_wifi_sta_ip), "-");
            if (s_settings.wifi_ssid[0] != '\0') {
                esp_wifi_connect();
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        auto *event = static_cast<ip_event_got_ip_t *>(event_data);
        s_wifi_sta_connected = true;
        snprintf(s_wifi_sta_ip, sizeof(s_wifi_sta_ip), IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static esp_err_t wifi_apply_config() {
    wifi_config_t sta_cfg = {};
    strncpy(reinterpret_cast<char *>(sta_cfg.sta.ssid), s_settings.wifi_ssid, sizeof(sta_cfg.sta.ssid) - 1);
    strncpy(reinterpret_cast<char *>(sta_cfg.sta.password), s_settings.wifi_password, sizeof(sta_cfg.sta.password) - 1);
    sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    sta_cfg.sta.pmf_cfg.capable = true;
    sta_cfg.sta.pmf_cfg.required = false;
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg), TAG, "esp_wifi_set_config");
    if (s_settings.wifi_ssid[0] != '\0') {
        esp_wifi_disconnect();
        esp_wifi_connect();
    }
    return ESP_OK;
}

static esp_err_t wifi_start() {
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif_init");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "esp_event_loop_create_default");
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    (void)sta_netif;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "esp_wifi_init");
    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, nullptr), TAG, "wifi evt reg");
    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, nullptr, nullptr), TAG, "ip evt reg");

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    char ap_ssid[32];
    snprintf(ap_ssid, sizeof(ap_ssid), "GT7-HPR-%02X%02X", mac[4], mac[5]);

    wifi_config_t ap_cfg = {};
    strncpy(reinterpret_cast<char *>(ap_cfg.ap.ssid), ap_ssid, sizeof(ap_cfg.ap.ssid) - 1);
    ap_cfg.ap.ssid_len = strlen(ap_ssid);
    ap_cfg.ap.channel = 1;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = WIFI_AUTH_OPEN;

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_APSTA), TAG, "esp_wifi_set_mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg), TAG, "esp_wifi_set_config ap");
    ESP_RETURN_ON_ERROR(wifi_apply_config(), TAG, "wifi_apply_config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "esp_wifi_start");

    get_ip_string(ap_netif, s_wifi_ap_ip, sizeof(s_wifi_ap_ip));
    return ESP_OK;
}

static std::string html_escape(const char *in) {
    std::string s = in ? in : "";
    std::string out;
    out.reserve(s.size() + 16);
    for (char c : s) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default: out.push_back(c); break;
        }
    }
    return out;
}

static int render_page(char *body, size_t body_len, const char *message) {
    RuntimeState runtime;
    Settings settings;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    runtime = s_runtime;
    settings = s_settings;
    xSemaphoreGive(s_state_mutex);

    std::string msg_html = (message && *message) ? (std::string("<div class='ok'>") + html_escape(message) + "</div>") : "";
    std::string wifi_ssid = html_escape(settings.wifi_ssid);
    std::string wifi_password = html_escape(settings.wifi_password);
    std::string ps5_ip = html_escape(settings.ps5_ip);
    FanCurvePoint fan_points[5];
    get_fan_curve_preview_points(settings, fan_points);
    char fan_curve_points[256];
    snprintf(fan_curve_points, sizeof(fan_curve_points),
             "0,90 48,%.1f 96,%.1f 144,%.1f 192,%.1f 240,%.1f",
             90.0f - (fan_points[0].pwm_pct * 0.9f),
             90.0f - (fan_points[1].pwm_pct * 0.9f),
             90.0f - (fan_points[2].pwm_pct * 0.9f),
             90.0f - (fan_points[3].pwm_pct * 0.9f),
             90.0f - (fan_points[4].pwm_pct * 0.9f));
    char device_label[32];
    snprintf(device_label, sizeof(device_label), "%s: %s",
             DEVICE_NAMES[settings.device_type],
             (s_p1000_handle != nullptr) ? "Connected" : "Waiting");

    return snprintf(body, body_len,
             "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<title>GT7 HPR S3</title><style>"
             "body{font-family:-apple-system,BlinkMacSystemFont,sans-serif;background:#eef2f7;margin:0;color:#112033}"
             ".wrap{max-width:760px;margin:0 auto;padding:20px}.card{background:#fff;border-radius:14px;padding:16px;margin-bottom:14px}"
             ".row{display:grid;grid-template-columns:1fr 1fr;gap:12px}label{display:block;font-weight:700;margin:8px 0 6px}"
             "input,select{width:100%%;padding:10px;border:1px solid #cbd5e1;border-radius:10px;box-sizing:border-box}"
             "input[type=checkbox]{width:auto;transform:scale(1.15);margin-right:8px;vertical-align:middle}"
             "button{padding:10px 14px;border:0;border-radius:10px;background:#0f766e;color:#fff;font-weight:700;margin-right:8px}"
             ".ghost{background:#334155}.muted{color:#5f7186}.ok{color:#0f766e;font-weight:700}.curvebox{background:#f8fafc;border:1px solid #cbd5e1;border-radius:12px;padding:12px;margin-top:12px}"
             "</style></head><body><div class='wrap'>"
             "<div class='card'><h1 style='margin:0 0 6px'>GT7 HPR S3</h1><div class='muted'>稳定版完整配置页</div>%s</div>"
             "<div class='card'><div>热点 IP: %s</div><div>路由 IP: %s</div><div>PS5 IP: %s</div><div>%s</div><div>当前风扇: %.0f%%</div></div>"
             "<div class='card'><form id='configForm' method='post' action='/save'>"
             "<h2>设备选择</h2><label>使用哪个踏板设备</label><select name='deviceType'>"
             "<option value='0'%s>Simagic P1000</option>"
             "<option value='1'%s>Simagic P500</option>"
             "<option value='2'%s>Simagic P700</option>"
             "<option value='3'%s>Simagic P2000</option>"
             "</select>"
             "<h2>网络设置</h2><div class='row'><div><label>要连接的 Wi‑Fi 名称</label><input name='wifiSsid' value='%s'></div><div><label>Wi‑Fi 密码</label><input name='wifiPassword' value='%s'></div></div>"
             "<label>PS5 的 IP 地址</label><input name='ps5IP' value='%s'>"
             "<h2>ABS 震动</h2><div class='row'><div><label>输出到哪个踏板 (0离合 1刹车 2油门)</label><input type='number' min='0' max='2' name='absChannel' value='%u'></div><div><label>整体震动力度 (%%，总强度)</label><input type='number' min='10' max='200' name='absStrPct' value='%.0f'></div></div>"
             "<div class='row'><div><label>震动节奏 (Hz，每秒震几下)</label><input type='number' min='1' max='30' step='0.1' name='absPulseHz' value='%.1f'></div><div><label>刹车踩到多少开始触发 ABS (%%)</label><input type='number' min='10' max='100' step='0.5' name='absBrakePct' value='%.1f'></div></div>"
             "<div class='row'><div><label>轻微触发时的马达频率</label><input type='number' min='1' max='60' name='absFMin' value='%u'></div><div><label>强烈触发时的马达频率</label><input type='number' min='1' max='80' name='absFMax' value='%u'></div></div>"
             "<div class='row'><div><label>轻微触发时的振动幅度</label><input type='number' min='1' max='100' name='absAMin' value='%u'></div><div><label>强烈触发时的振动幅度</label><input type='number' min='1' max='100' name='absAMax' value='%u'></div></div>"
             "<h2>TC 震动</h2><div class='row'><div><label>输出到哪个踏板 (0离合 1刹车 2油门)</label><input type='number' min='0' max='2' name='tcChannel' value='%u'></div><div><label>整体震动力度 (%%，总强度)</label><input type='number' min='10' max='200' name='tcStrPct' value='%.0f'></div></div>"
             "<div class='row'><div><label>震动节奏 (Hz，每秒震几下)</label><input type='number' min='1' max='40' step='0.1' name='tcPulseHz' value='%.1f'></div><div><label>油门踩到多少时允许触发 TC (%%)</label><input type='number' min='5' max='100' step='0.5' name='tcThrottlePct' value='%.1f'></div></div>"
             "<div class='row'><div><label>轻微触发时的马达频率</label><input type='number' min='1' max='60' name='tcFMin' value='%u'></div><div><label>强烈触发时的马达频率</label><input type='number' min='1' max='80' name='tcFMax' value='%u'></div></div>"
             "<div class='row'><div><label>轻微触发时的振动幅度</label><input type='number' min='1' max='100' name='tcAMin' value='%u'></div><div><label>强烈触发时的振动幅度</label><input type='number' min='1' max='100' name='tcAMax' value='%u'></div></div>"
             "<h2>高转速油门震动</h2><label><input type='checkbox' name='rpmEnable' %s>启用高转速时的油门震动</label>"
             "<div class='row'><div><label>输出到哪个踏板 (0离合 1刹车 2油门)</label><input type='number' min='0' max='2' name='rpmChannel' value='%u'></div><div><label>整体震动力度 (%%，总强度)</label><input type='number' min='10' max='200' name='rpmStrPct' value='%.0f'></div></div>"
             "<div class='row'><div><label>震动节奏 (Hz，每秒震几下)</label><input type='number' min='1' max='60' step='0.1' name='rpmPulseHz' value='%.1f'></div><div><label>达到红线多少 %% 开始触发</label><input type='number' min='80' max='100' step='0.5' name='rpmTriggerPct' value='%.1f'></div></div>"
             "<div class='row'><div><label>轻微触发时的马达频率</label><input type='number' min='1' max='60' name='rpmFMin' value='%u'></div><div><label>强烈触发时的马达频率</label><input type='number' min='1' max='80' name='rpmFMax' value='%u'></div></div>"
             "<div class='row'><div><label>轻微触发时的振动幅度</label><input type='number' min='1' max='100' name='rpmAMin' value='%u'></div><div><label>强烈触发时的振动幅度</label><input type='number' min='1' max='100' name='rpmAMax' value='%u'></div></div>"
             "<h2>风扇控制</h2><div class='muted'>下面 5 个点填写的就是实际占空比百分比，不再按最大占空比二次换算。</div><div class='muted'>曲线按 20%% / 40%% / 60%% / 80%% / 100%% 这 5 个固定车速点插值。</div><div class='row'><div><label>车速到这里开始转风扇 (km/h)</label><input type='number' min='0' max='300' name='fanVMin' value='%.0f'></div><div><label>车速到这里转到最高 (km/h)</label><input type='number' min='1' max='400' name='fanVMax' value='%.0f'></div></div>"
             "<div class='row'><div><label>风扇最小转速占空比 (%%)</label><input type='number' min='0' max='100' name='fanPMin' value='%u'></div><div><label>风扇最大转速占空比 (%%)</label><input type='number' min='0' max='100' name='fanPMax' value='%u'></div></div>"
             "<label>风速变化延迟 ms</label><input type='number' min='0' max='5000' name='fanResponseMs' value='%u'>"
             "<div class='curvebox'><div class='muted'>风扇曲线预览：横轴是车速区间，纵轴是实际占空比。</div><svg width='100%%' viewBox='0 0 260 110' style='margin-top:8px'><polyline fill='none' stroke='#94a3b8' stroke-width='1' points='0,90 240,90'/><polyline fill='none' stroke='#94a3b8' stroke-width='1' points='0,0 0,90'/><polyline id='fanCurveLine' fill='none' stroke='#0f766e' stroke-width='4' stroke-linecap='round' stroke-linejoin='round' points='%s'/></svg></div>"
             "<div class='row'><div><label>20%% 车速点占空比</label><input id='fanPwm1' type='number' min='0' max='100' name='fanPwm1' value='%u'></div><div><label>40%% 车速点占空比</label><input id='fanPwm2' type='number' min='0' max='100' name='fanPwm2' value='%u'></div></div>"
             "<div class='row'><div><label>60%% 车速点占空比</label><input id='fanPwm3' type='number' min='0' max='100' name='fanPwm3' value='%u'></div><div><label>80%% 车速点占空比</label><input id='fanPwm4' type='number' min='0' max='100' name='fanPwm4' value='%u'></div></div>"
             "<label>100%% 车速点占空比</label><input id='fanPwm5' type='number' min='0' max='100' name='fanPwm5' value='%u'>"
             "<div id='saveStatus' class='muted' style='margin-top:12px'></div>"
             "<div style='margin-top:16px'><button id='saveBtn' type='button'>保存配置</button><button id='testAbsBtn' class='ghost' type='button'>测试 ABS</button><button id='testTcBtn' class='ghost' type='button'>测试 TC</button></div>"
             "</form></div><script>"
             "(()=>{const q=id=>document.getElementById(id);const line=q('fanCurveLine');const ids=['fanPwm1','fanPwm2','fanPwm3','fanPwm4','fanPwm5'];const clamp=v=>Math.max(0,Math.min(100,Number(v)||0));const redraw=()=>{const vals=ids.map(id=>clamp(q(id).value));line.setAttribute('points',`0,90 48,${90-vals[0]*0.9} 96,${90-vals[1]*0.9} 144,${90-vals[2]*0.9} 192,${90-vals[3]*0.9} 240,${90-vals[4]*0.9}`);};ids.forEach(id=>q(id).addEventListener('input',redraw));redraw();})();"
             "(()=>{const form=document.getElementById('configForm');const btn=document.getElementById('saveBtn');const status=document.getElementById('saveStatus');"
             "btn.addEventListener('click',async()=>{btn.disabled=true;status.textContent='正在保存...';"
             "try{const body=new URLSearchParams(new FormData(form));const res=await fetch('/save',{method:'POST',cache:'no-store',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()});"
             "const text=(await res.text()).trim();if(!res.ok)throw new Error(text||`HTTP ${res.status}`);status.textContent='配置已保存';setTimeout(()=>window.location.href='/?t='+Date.now(),700);}"
             "catch(e){status.textContent='保存失败：'+(e&&e.message?e.message:'请求错误');}"
             "finally{btn.disabled=false;}});"
             "const testAbsBtn=document.getElementById('testAbsBtn');const testTcBtn=document.getElementById('testTcBtn');"
             "async function doTest(url,btn,label){btn.disabled=true;status.textContent='正在触发'+label+'...';"
             "try{const res=await fetch(url,{method:'POST',cache:'no-store'});"
             "const text=(await res.text()).trim();if(!res.ok)throw new Error(text||`HTTP ${res.status}`);status.textContent=label+'已触发';setTimeout(()=>status.textContent='',1500);}"
             "catch(e){status.textContent=label+'失败：'+(e&&e.message?e.message:'请求错误');}"
             "finally{btn.disabled=false;}}"
             "testAbsBtn.addEventListener('click',()=>doTest('/test-abs',testAbsBtn,'ABS测试'));"
             "testTcBtn.addEventListener('click',()=>doTest('/test-tc',testTcBtn,'TC测试'));})();"
             "</script></div></body></html>",
             msg_html.c_str(),
             s_wifi_ap_ip,
             s_wifi_sta_connected ? s_wifi_sta_ip : "-",
             settings.ps5_ip,
             device_label,
             runtime.fan_output_pct,
             settings.device_type == 0 ? " selected" : "",
             settings.device_type == 1 ? " selected" : "",
             settings.device_type == 2 ? " selected" : "",
             settings.device_type == 3 ? " selected" : "",
             wifi_ssid.c_str(),
             wifi_password.c_str(),
             ps5_ip.c_str(),
             settings.abs_channel,
             settings.abs_strength_pct,
             settings.abs_pulse_hz,
             settings.abs_brake_trigger_pct,
             settings.abs_freq_min,
             settings.abs_freq_max,
             settings.abs_amp_min,
             settings.abs_amp_max,
             settings.tc_channel,
             settings.tc_strength_pct,
             settings.tc_pulse_hz,
             settings.tc_throttle_trigger_pct,
             settings.tc_freq_min,
             settings.tc_freq_max,
             settings.tc_amp_min,
             settings.tc_amp_max,
             settings.rpm_enable ? "checked" : "",
             settings.rpm_channel,
             settings.rpm_strength_pct,
             settings.rpm_pulse_hz,
             settings.rpm_trigger_pct,
             settings.rpm_freq_min,
             settings.rpm_freq_max,
             settings.rpm_amp_min,
             settings.rpm_amp_max,
             settings.fan_min_speed_kph,
             settings.fan_max_speed_kph,
             settings.fan_min_pwm_pct,
             settings.fan_max_pwm_pct,
             settings.fan_response_ms,
             fan_curve_points,
             fan_points[0].pwm_pct,
             fan_points[1].pwm_pct,
             fan_points[2].pwm_pct,
             fan_points[3].pwm_pct,
             fan_points[4].pwm_pct);
}

static esp_err_t send_page(httpd_req_t *req, const char *message) {
    constexpr size_t PAGE_BUF_LEN = 28672;
    char *body = static_cast<char *>(heap_caps_malloc(PAGE_BUF_LEN, MALLOC_CAP_8BIT));
    if (body == nullptr) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "alloc failed");
    }

    int written = render_page(body, PAGE_BUF_LEN, message);
    if (written < 0) {
        free(body);
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "render failed");
    }

    size_t send_len = static_cast<size_t>(written);
    if (send_len >= PAGE_BUF_LEN) {
        send_len = PAGE_BUF_LEN - 1;
    }

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    esp_err_t err = httpd_resp_send(req, body, send_len);
    free(body);
    return err;
}

static esp_err_t send_save_ok(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Connection", "close");
    return httpd_resp_sendstr(req, "ok");
}

static std::string http_get_body(httpd_req_t *req) {
    int total = req->content_len;
    std::string body;
    body.resize(total);
    int cur = 0;
    while (cur < total) {
        int ret = httpd_req_recv(req, body.data() + cur, total - cur);
        if (ret <= 0) {
            body.clear();
            break;
        }
        cur += ret;
    }
    return body;
}

static std::string url_decode(const std::string &in) {
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '+') {
            out.push_back(' ');
        } else if (in[i] == '%' && i + 2 < in.size()) {
            char hex[3] = {in[i + 1], in[i + 2], 0};
            out.push_back(static_cast<char>(strtol(hex, nullptr, 16)));
            i += 2;
        } else {
            out.push_back(in[i]);
        }
    }
    return out;
}

static bool form_get_value(const std::string &body, const char *key, std::string *value) {
    std::string pattern = std::string(key) + "=";
    size_t start = body.find(pattern);
    if (start == std::string::npos) {
        return false;
    }
    start += pattern.size();
    size_t end = body.find('&', start);
    *value = url_decode(body.substr(start, end == std::string::npos ? std::string::npos : end - start));
    return true;
}

static esp_err_t handle_root(httpd_req_t *req) {
    return send_page(req, nullptr);
}

static esp_err_t handle_status(httpd_req_t *req) {
    RuntimeState runtime;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    runtime = s_runtime;
    xSemaphoreGive(s_state_mutex);

    char json[768];
    snprintf(json, sizeof(json),
             "{\"staConnected\":%s,\"staIP\":\"%s\",\"apIP\":\"%s\",\"hprConnected\":%s,"
             "\"brakePct\":%.1f,\"absRawPct\":%.1f,\"absOutPct\":%.1f,"
             "\"tcRawPct\":%.1f,\"tcOutPct\":%.1f,\"tcActive\":%s,"
             "\"rpm\":%.0f,\"rpmAlertMin\":%u,\"rpmAlertMax\":%u,\"rpmOutPct\":%.1f,"
             "\"flags\":%u,\"fanPct\":%.0f}",
             s_wifi_sta_connected ? "true" : "false",
             s_wifi_sta_connected ? s_wifi_sta_ip : "-",
             s_wifi_ap_ip,
             (s_p1000_handle != nullptr) ? "true" : "false",
             runtime.latest.brake_pct,
             runtime.latest.abs_raw_pct,
             runtime.abs_output_pct,
             runtime.latest.tc_raw_pct,
             runtime.tc_output_pct,
             runtime.latest.tc_active ? "true" : "false",
             runtime.latest.rpm,
             runtime.latest.rpm_alert_min,
             runtime.latest.rpm_alert_max,
             runtime.rpm_output_pct,
             runtime.latest.flags,
             runtime.fan_output_pct);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_save(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        return send_page(req, "请使用页面里的保存按钮提交配置。");
    }
    std::string body = http_get_body(req);
    Settings new_settings;
    Settings old_settings;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    new_settings = s_settings;
    old_settings = s_settings;
    xSemaphoreGive(s_state_mutex);

    std::string value;
    if (form_get_value(body, "wifiSsid", &value)) {
        strncpy(new_settings.wifi_ssid, value.c_str(), sizeof(new_settings.wifi_ssid) - 1);
        new_settings.wifi_ssid[sizeof(new_settings.wifi_ssid) - 1] = '\0';
    }
    if (form_get_value(body, "wifiPassword", &value)) {
        strncpy(new_settings.wifi_password, value.c_str(), sizeof(new_settings.wifi_password) - 1);
        new_settings.wifi_password[sizeof(new_settings.wifi_password) - 1] = '\0';
    }
    if (form_get_value(body, "ps5IP", &value)) {
        strncpy(new_settings.ps5_ip, value.c_str(), sizeof(new_settings.ps5_ip) - 1);
        new_settings.ps5_ip[sizeof(new_settings.ps5_ip) - 1] = '\0';
    }
    if (form_get_value(body, "deviceType", &value)) {
        uint8_t dt = static_cast<uint8_t>(atoi(value.c_str()));
        new_settings.device_type = (dt < DEVICE_TYPE_COUNT) ? dt : DEVICE_TYPE_P1000;
    }
    if (form_get_value(body, "absChannel", &value)) {
        new_settings.abs_channel = clamp_channel(atoi(value.c_str()));
    }
    if (form_get_value(body, "absStrPct", &value)) {
        new_settings.abs_strength_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "absPulseHz", &value)) {
        new_settings.abs_pulse_hz = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "absBrakePct", &value)) {
        new_settings.abs_brake_trigger_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "absFMin", &value)) {
        new_settings.abs_freq_min = clamp_byte(atoi(value.c_str()), 1, 60);
    }
    if (form_get_value(body, "absFMax", &value)) {
        new_settings.abs_freq_max = clamp_byte(atoi(value.c_str()), new_settings.abs_freq_min, 80);
    }
    if (form_get_value(body, "absAMin", &value)) {
        new_settings.abs_amp_min = clamp_byte(atoi(value.c_str()), 1, 100);
    }
    if (form_get_value(body, "absAMax", &value)) {
        new_settings.abs_amp_max = clamp_byte(atoi(value.c_str()), new_settings.abs_amp_min, 100);
    }
    if (form_get_value(body, "tcStrPct", &value)) {
        new_settings.tc_strength_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "tcChannel", &value)) {
        new_settings.tc_channel = clamp_channel(atoi(value.c_str()));
    }
    if (form_get_value(body, "tcPulseHz", &value)) {
        new_settings.tc_pulse_hz = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "tcThrottlePct", &value)) {
        new_settings.tc_throttle_trigger_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "tcFMin", &value)) {
        new_settings.tc_freq_min = clamp_byte(atoi(value.c_str()), 1, 60);
    }
    if (form_get_value(body, "tcFMax", &value)) {
        new_settings.tc_freq_max = clamp_byte(atoi(value.c_str()), new_settings.tc_freq_min, 80);
    }
    if (form_get_value(body, "tcAMin", &value)) {
        new_settings.tc_amp_min = clamp_byte(atoi(value.c_str()), 1, 100);
    }
    if (form_get_value(body, "tcAMax", &value)) {
        new_settings.tc_amp_max = clamp_byte(atoi(value.c_str()), new_settings.tc_amp_min, 100);
    }
    new_settings.rpm_enable = form_get_value(body, "rpmEnable", &value) ? 1 : 0;
    if (form_get_value(body, "rpmChannel", &value)) {
        new_settings.rpm_channel = clamp_channel(atoi(value.c_str()));
    }
    if (form_get_value(body, "rpmStrPct", &value)) {
        new_settings.rpm_strength_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "rpmPulseHz", &value)) {
        new_settings.rpm_pulse_hz = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "rpmTriggerPct", &value)) {
        new_settings.rpm_trigger_pct = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "rpmFMin", &value)) {
        new_settings.rpm_freq_min = clamp_byte(atoi(value.c_str()), 1, 60);
    }
    if (form_get_value(body, "rpmFMax", &value)) {
        new_settings.rpm_freq_max = clamp_byte(atoi(value.c_str()), new_settings.rpm_freq_min, 80);
    }
    if (form_get_value(body, "rpmAMin", &value)) {
        new_settings.rpm_amp_min = clamp_byte(atoi(value.c_str()), 1, 100);
    }
    if (form_get_value(body, "rpmAMax", &value)) {
        new_settings.rpm_amp_max = clamp_byte(atoi(value.c_str()), new_settings.rpm_amp_min, 100);
    }
    if (form_get_value(body, "fanVMin", &value)) {
        new_settings.fan_min_speed_kph = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "fanVMax", &value)) {
        new_settings.fan_max_speed_kph = strtof(value.c_str(), nullptr);
    }
    if (form_get_value(body, "fanPMin", &value)) {
        new_settings.fan_min_pwm_pct = clamp_byte(atoi(value.c_str()), 0, 100);
    }
    if (form_get_value(body, "fanPMax", &value)) {
        new_settings.fan_max_pwm_pct = clamp_byte(atoi(value.c_str()), new_settings.fan_min_pwm_pct, 100);
    }
    if (form_get_value(body, "fanResponseMs", &value)) {
        new_settings.fan_response_ms = static_cast<uint16_t>(std::min(5000, std::max(0, atoi(value.c_str()))));
    }
    for (int i = 1; i <= 5; ++i) {
        char pwm_key[16];
        snprintf(pwm_key, sizeof(pwm_key), "fanPwm%d", i);
        std::string pwm_value;
        if (form_get_value(body, pwm_key, &pwm_value)) {
            new_settings.fan_curve_pwm[i - 1] = clamp_byte(atoi(pwm_value.c_str()), 0, 100);
        }
    }

    struct in_addr addr = {};
    if (inet_pton(AF_INET, new_settings.ps5_ip, &addr) != 1) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain; charset=utf-8");
        httpd_resp_set_hdr(req, "Connection", "close");
        return httpd_resp_sendstr(req, "PS5 IP 格式不正确。");
    }

    settings_sanitize(&new_settings);
    bool wifi_changed = strcmp(old_settings.wifi_ssid, new_settings.wifi_ssid) != 0 ||
                        strcmp(old_settings.wifi_password, new_settings.wifi_password) != 0;
    bool device_changed = old_settings.device_type != new_settings.device_type;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_settings = new_settings;
    if (device_changed) {
        s_p1000_handle = nullptr;
        s_last_hpr_command[0] = 0xffffffffUL;
        s_last_hpr_command[1] = 0xffffffffUL;
        s_last_hpr_command[2] = 0xffffffffUL;
    }
    xSemaphoreGive(s_state_mutex);
    esp_err_t save_err = settings_save();
    if (save_err != ESP_OK) {
        ESP_LOGE(TAG, "settings_save failed: %s", esp_err_to_name(save_err));
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "text/plain; charset=utf-8");
        httpd_resp_set_hdr(req, "Connection", "close");
        return httpd_resp_sendstr(req, "保存失败");
    }
    esp_err_t response_err = send_save_ok(req);
    if (wifi_changed) {
        esp_err_t wifi_err = wifi_apply_config();
        if (wifi_err != ESP_OK) {
            ESP_LOGE(TAG, "wifi_apply_config failed after response: %s", esp_err_to_name(wifi_err));
        }
    }

    return response_err;
}

static esp_err_t handle_test_abs(httpd_req_t *req) {
    uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_runtime.manual_abs_test_until_ms = now_ms + 1200;
    xSemaphoreGive(s_state_mutex);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t handle_test_tc(httpd_req_t *req) {
    uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_runtime.manual_tc_test_until_ms = now_ms + 1200;
    xSemaphoreGive(s_state_mutex);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t http_start() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 8;
    ESP_RETURN_ON_ERROR(httpd_start(&s_http_server, &config), TAG, "httpd_start");

    httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = handle_root, .user_ctx = nullptr};
    httpd_uri_t save_get = {.uri = "/save", .method = HTTP_GET, .handler = handle_save, .user_ctx = nullptr};
    httpd_uri_t save = {.uri = "/save", .method = HTTP_POST, .handler = handle_save, .user_ctx = nullptr};
    httpd_uri_t test_abs = {.uri = "/test-abs", .method = HTTP_POST, .handler = handle_test_abs, .user_ctx = nullptr};
    httpd_uri_t test_tc = {.uri = "/test-tc", .method = HTTP_POST, .handler = handle_test_tc, .user_ctx = nullptr};
    httpd_uri_t status = {.uri = "/status", .method = HTTP_GET, .handler = handle_status, .user_ctx = nullptr};

    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &root), TAG, "register /");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &save_get), TAG, "register /save get");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &save), TAG, "register /save");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &test_abs), TAG, "register /test-abs");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &test_tc), TAG, "register /test-tc");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_http_server, &status), TAG, "register /status");
    return ESP_OK;
}

static void build_full64(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude, uint8_t out[64]) {
    memset(out, 0, 64);
    out[0] = 0xF1;
    out[1] = 0xEC;
    out[2] = channel;
    out[3] = state;
    out[4] = frequency;
    out[5] = amplitude;
}

static void build_ridf1(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude, uint8_t out[63]) {
    memset(out, 0, 63);
    out[0] = 0xEC;
    out[1] = channel;
    out[2] = state;
    out[3] = frequency;
    out[4] = amplitude;
}

static esp_err_t fan_pwm_set_pct(float pct) {
    uint32_t duty = static_cast<uint32_t>(roundf(clampf(pct, 0.0f, 100.0f) * FAN_PWM_MAX_DUTY / 100.0f));
    ESP_RETURN_ON_ERROR(ledc_set_duty(FAN_PWM_MODE, FAN1_PWM_CHANNEL, duty), TAG, "fan1 set duty");
    ESP_RETURN_ON_ERROR(ledc_update_duty(FAN_PWM_MODE, FAN1_PWM_CHANNEL), TAG, "fan1 update duty");
    ESP_RETURN_ON_ERROR(ledc_set_duty(FAN_PWM_MODE, FAN2_PWM_CHANNEL, duty), TAG, "fan2 set duty");
    ESP_RETURN_ON_ERROR(ledc_update_duty(FAN_PWM_MODE, FAN2_PWM_CHANNEL), TAG, "fan2 update duty");
    return ESP_OK;
}

static esp_err_t fan_pwm_start() {
    ledc_timer_config_t timer = {};
    timer.speed_mode = FAN_PWM_MODE;
    timer.duty_resolution = FAN_PWM_RESOLUTION;
    timer.timer_num = FAN_PWM_TIMER;
    timer.freq_hz = FAN_PWM_FREQ_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "fan timer");

    ledc_channel_config_t ch1 = {};
    ch1.gpio_num = FAN1_PWM_PIN;
    ch1.speed_mode = FAN_PWM_MODE;
    ch1.channel = FAN1_PWM_CHANNEL;
    ch1.intr_type = LEDC_INTR_DISABLE;
    ch1.timer_sel = FAN_PWM_TIMER;
    ch1.duty = 0;
    ch1.hpoint = 0;
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch1), TAG, "fan1 channel");

    ledc_channel_config_t ch2 = ch1;
    ch2.gpio_num = FAN2_PWM_PIN;
    ch2.channel = FAN2_PWM_CHANNEL;
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch2), TAG, "fan2 channel");

    return fan_pwm_set_pct(0.0f);
}

static uint32_t pack_command(uint8_t state, uint8_t frequency, uint8_t amplitude) {
    return static_cast<uint32_t>(state) |
           (static_cast<uint32_t>(frequency) << 8) |
           (static_cast<uint32_t>(amplitude) << 16);
}

static void hpr_send_if_changed(uint8_t channel, uint8_t state, uint8_t frequency, uint8_t amplitude) {
    hid_host_device_handle_t handle = nullptr;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    handle = s_p1000_handle;
    xSemaphoreGive(s_state_mutex);

    if (handle == nullptr) {
        s_last_hpr_command[0] = 0xffffffffUL;
        s_last_hpr_command[1] = 0xffffffffUL;
        s_last_hpr_command[2] = 0xffffffffUL;
        return;
    }
    if (channel > 2) {
        return;
    }

    uint32_t packed = pack_command(state, frequency, amplitude);
    if (packed == s_last_hpr_command[channel]) {
        return;
    }
    s_last_hpr_command[channel] = packed;

    uint8_t full64[64];
    uint8_t ridf1[63];
    build_full64(channel, state, frequency, amplitude, full64);
    build_ridf1(channel, state, frequency, amplitude, ridf1);
    esp_err_t err = hid_class_request_set_report(handle, HID_REPORT_TYPE_FEATURE, 0x00, full64, sizeof(full64));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_report 0x00 failed: %s", esp_err_to_name(err));
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(HPR_PHASE2_DELAY_MS));
    err = hid_class_request_set_report(handle, HID_REPORT_TYPE_FEATURE, 0xF1, ridf1, sizeof(ridf1));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "set_report 0xF1 failed: %s", esp_err_to_name(err));
    }
}

static bool command_stronger(uint8_t state_a, uint8_t freq_a, uint8_t amp_a,
                             uint8_t state_b, uint8_t freq_b, uint8_t amp_b) {
    if (state_a == 0) {
        return false;
    }
    if (state_b == 0) {
        return true;
    }
    if (amp_a != amp_b) {
        return amp_a > amp_b;
    }
    return freq_a >= freq_b;
}

static void hid_host_interface_callback(hid_host_device_handle_t hid_device_handle,
                                        const hid_host_interface_event_t event,
                                        void *arg) {
    (void)arg;
    if (event == HID_HOST_INTERFACE_EVENT_DISCONNECTED) {
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        if (s_p1000_handle == hid_device_handle) {
            s_p1000_handle = nullptr;
        }
        xSemaphoreGive(s_state_mutex);
        ESP_LOGI(TAG, "P1000 disconnected");
        hid_host_device_close(hid_device_handle);
    }
}

static void hid_host_device_callback(hid_host_device_handle_t hid_device_handle,
                                     const hid_host_driver_event_t event,
                                     void *arg) {
    app_event_t evt = {};
    evt.group = APP_EVENT_HID_DRIVER;
    evt.hid.handle = hid_device_handle;
    evt.hid.event = event;
    evt.hid.arg = arg;
    if (s_app_queue != nullptr) {
        xQueueSend(s_app_queue, &evt, 0);
    }
}

static void usb_lib_task(void *arg) {
    usb_host_config_t host_config = {};
    host_config.skip_phy_setup = false;
    host_config.intr_flags = ESP_INTR_FLAG_LEVEL1;
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    ESP_LOGI(TAG, "usb_host_install ok");
    xTaskNotifyGive((TaskHandle_t)arg);

    while (true) {
        uint32_t event_flags = 0;
        ESP_ERROR_CHECK(usb_host_lib_handle_events(portMAX_DELAY, &event_flags));
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_ERROR_CHECK(usb_host_device_free_all());
            break;
        }
    }
    ESP_ERROR_CHECK(usb_host_uninstall());
    vTaskDelete(nullptr);
}

static void handle_hid_connected(hid_host_device_handle_t handle) {
    hid_host_dev_params_t dev_params = {};
    hid_host_dev_info_t dev_info = {};
    hid_host_device_config_t dev_config = {};
    dev_config.callback = hid_host_interface_callback;
    dev_config.callback_arg = nullptr;

    ESP_ERROR_CHECK(hid_host_device_get_params(handle, &dev_params));
    ESP_ERROR_CHECK(hid_host_get_device_info(handle, &dev_info));
    ESP_LOGI(TAG, "hid connected addr=%u iface=%u proto=%u vid=0x%04x pid=0x%04x",
             dev_params.addr, dev_params.iface_num, dev_params.proto, dev_info.VID, dev_info.PID);

    ESP_ERROR_CHECK(hid_host_device_open(handle, &dev_config));
    ESP_ERROR_CHECK(hid_host_device_start(handle));

    if (dev_info.VID == DEVICE_VIDS[s_settings.device_type] && dev_info.PID == DEVICE_PIDS[s_settings.device_type]) {
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_p1000_handle = handle;
        xSemaphoreGive(s_state_mutex);
        s_last_hpr_command[0] = 0xffffffffUL;
        s_last_hpr_command[1] = 0xffffffffUL;
        s_last_hpr_command[2] = 0xffffffffUL;
        ESP_LOGI(TAG, "%s connected and ready", DEVICE_NAMES[s_settings.device_type]);
    }
}

static void network_task(void *) {
    int sock = -1;
    uint32_t last_heartbeat_ms = 0;
    char ps5_ip[32] = {};
    uint16_t recv_port = GT7_RECV_PORT;
    uint16_t send_port = GT7_SEND_PORT;

    uint8_t rx[512];
    uint8_t decrypted[512];

    while (true) {
        Settings settings;
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        settings = s_settings;
        xSemaphoreGive(s_state_mutex);

        bool config_changed = strcmp(ps5_ip, settings.ps5_ip) != 0 || recv_port != GT7_RECV_PORT || send_port != GT7_SEND_PORT;
        if (!s_wifi_sta_connected || settings.ps5_ip[0] == '\0') {
            if (sock >= 0) {
                close(sock);
                sock = -1;
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (sock < 0 || config_changed) {
            if (sock >= 0) {
                close(sock);
            }
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
            if (sock < 0) {
                ESP_LOGW(TAG, "socket failed");
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            sockaddr_in bind_addr = {};
            bind_addr.sin_family = AF_INET;
            bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
            bind_addr.sin_port = htons(GT7_RECV_PORT);
            if (bind(sock, reinterpret_cast<sockaddr *>(&bind_addr), sizeof(bind_addr)) != 0) {
                ESP_LOGW(TAG, "bind failed");
                close(sock);
                sock = -1;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            timeval tv = {.tv_sec = 0, .tv_usec = 100000};
            setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            strncpy(ps5_ip, settings.ps5_ip, sizeof(ps5_ip) - 1);
            recv_port = GT7_RECV_PORT;
            send_port = GT7_SEND_PORT;
            last_heartbeat_ms = 0;
            ESP_LOGI(TAG, "GT7 UDP ready for PS5 %s", ps5_ip);
        }

        uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
        sockaddr_in dst = {};
        dst.sin_family = AF_INET;
        dst.sin_port = htons(send_port);
        inet_pton(AF_INET, ps5_ip, &dst.sin_addr);
        if (last_heartbeat_ms == 0 || now_ms - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
            char heartbeat = 'A';
            sendto(sock, &heartbeat, 1, 0, reinterpret_cast<sockaddr *>(&dst), sizeof(dst));
            last_heartbeat_ms = now_ms;
        }

        int len = recv(sock, rx, sizeof(rx), 0);
        if (len > 0 && decrypt_gt7_packet(rx, len, decrypted)) {
            Telemetry telemetry = {};
            if (parse_telemetry(decrypted, len, &telemetry)) {
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_runtime.latest = telemetry;
                s_runtime.last_packet_ms = now_ms;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }
}

static void control_task(void *) {
    EffectState abs_state = {};
    AbsGateState abs_gate = {};
    EffectState tc_state = {};
    AbsGateState tc_gate = {};
    EffectState rpm_state = {};
    AbsGateState rpm_gate = {};
    float fan_output_pct = 0.0f;
    uint64_t last_tick_us = esp_timer_get_time();

    while (true) {
        uint64_t now_us = esp_timer_get_time();
        float dt = static_cast<float>(now_us - last_tick_us) / 1000000.0f;
        last_tick_us = now_us;

        Settings settings;
        RuntimeState runtime;
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        settings = s_settings;
        runtime = s_runtime;
        xSemaphoreGive(s_state_mutex);

        uint32_t now_ms = static_cast<uint32_t>(now_us / 1000ULL);
        bool packet_fresh = runtime.last_packet_ms != 0 &&
                            (now_ms - runtime.last_packet_ms) <= PACKET_TIMEOUT_MS;
        bool fan_telemetry_active = packet_fresh &&
                                    s_wifi_sta_connected &&
                                    runtime.latest.in_race &&
                                    !runtime.latest.is_paused;
        float fan_pct = 0.0f;

        uint8_t abs_state_cmd = 0;
        uint8_t abs_freq = 0;
        uint8_t abs_amp = 0;
        uint8_t tc_state_cmd = 0;
        uint8_t tc_freq = 0;
        uint8_t tc_amp = 0;
        uint8_t rpm_state_cmd = 0;
        uint8_t rpm_freq = 0;
        uint8_t rpm_amp = 0;

        if (runtime.manual_abs_test_until_ms > static_cast<uint32_t>(now_us / 1000ULL)) {
            abs_state_cmd = 1;
            abs_freq = settings.abs_freq_max;
            abs_amp = settings.abs_amp_max;
            abs_state.output_pct = 100.0f;
            abs_gate.latched = true;
            tc_state = {};
            tc_gate = {};
            rpm_state = {};
            rpm_gate = {};
        } else if (runtime.manual_tc_test_until_ms > static_cast<uint32_t>(now_us / 1000ULL)) {
            tc_state_cmd = 1;
            tc_freq = settings.tc_freq_max;
            tc_amp = settings.tc_amp_max;
            tc_state.output_pct = 100.0f;
            tc_gate.latched = true;
            abs_state = {};
            abs_gate = {};
            rpm_state = {};
            rpm_gate = {};
        } else if (packet_fresh && s_wifi_sta_connected) {
            update_abs_gate(&abs_gate, &runtime.latest, &settings, true, dt);
            update_effect(&abs_state, abs_gate.latched ? runtime.latest.abs_raw_pct : 0.0f,
                          abs_gate.latched, !abs_gate.latched, dt, settings.abs_pulse_hz, now_us);
            update_tc_gate(&tc_gate, &runtime.latest, &settings, true, dt);
            update_effect(&tc_state, tc_gate.latched ? runtime.latest.tc_raw_pct : 0.0f,
                          tc_gate.latched, !tc_gate.latched, dt, settings.tc_pulse_hz, now_us);
            update_rpm_gate(&rpm_gate, &runtime.latest, &settings, true, dt);
            float rpm_limit = 0.0f;
            if (runtime.latest.rpm_alert_max > 100) {
                rpm_limit = static_cast<float>(runtime.latest.rpm_alert_max);
            } else if (runtime.latest.rpm_alert_min > 100) {
                rpm_limit = static_cast<float>(runtime.latest.rpm_alert_min);
            }
            float rpm_trigger = rpm_limit * (settings.rpm_trigger_pct / 100.0f);
            float rpm_raw_pct = 0.0f;
            if (settings.rpm_enable != 0 && rpm_limit > 100.0f && runtime.latest.rpm >= rpm_trigger) {
                rpm_raw_pct = 45.0f + (55.0f * clamp01((runtime.latest.rpm - rpm_trigger) / std::max(120.0f, rpm_limit - rpm_trigger)));
                if (runtime.latest.rev_limiter_flashing) {
                    rpm_raw_pct = 100.0f;
                }
            }
            update_rpm_effect(&rpm_state, rpm_gate.latched ? rpm_raw_pct : 0.0f,
                              rpm_gate.latched, !rpm_gate.latched, dt, settings.rpm_pulse_hz, now_us);
            make_abs_command(abs_state.output_pct, &settings, &abs_state_cmd, &abs_freq, &abs_amp);
            make_tc_command(tc_state.output_pct, &settings, &tc_state_cmd, &tc_freq, &tc_amp);
            make_rpm_command(rpm_state.output_pct, &settings, &rpm_state_cmd, &rpm_freq, &rpm_amp);
        } else {
            abs_state = {};
            abs_gate = {};
            tc_state = {};
            tc_gate = {};
            rpm_state = {};
            rpm_gate = {};
        }

        if (fan_telemetry_active) {
            fan_pct = fan_curve_output(&settings, runtime.latest.speed_kph);
        } else if (packet_fresh &&
                   s_wifi_sta_connected &&
                   runtime.latest.in_race &&
                   !runtime.latest.is_paused &&
                   runtime.last_packet_ms != 0 &&
                   (now_ms - runtime.last_packet_ms) <= FAN_SIGNAL_HOLD_MS) {
            // Briefly hold the previous fan level through telemetry hiccups.
            fan_pct = fan_output_pct;
        } else {
            fan_pct = 0.0f;
        }

        if (settings.fan_response_ms == 0) {
            fan_output_pct = fan_pct;
        } else {
            float alpha = clamp01((dt * 1000.0f) / static_cast<float>(settings.fan_response_ms));
            fan_output_pct = lerpf(fan_output_pct, fan_pct, alpha);
        }

        uint8_t channel_state[3] = {0, 0, 0};
        uint8_t channel_freq[3] = {0, 0, 0};
        uint8_t channel_amp[3] = {0, 0, 0};

        if (command_stronger(abs_state_cmd, abs_freq, abs_amp,
                             channel_state[settings.abs_channel], channel_freq[settings.abs_channel], channel_amp[settings.abs_channel])) {
            channel_state[settings.abs_channel] = abs_state_cmd;
            channel_freq[settings.abs_channel] = abs_freq;
            channel_amp[settings.abs_channel] = abs_amp;
        }
        if (tc_state_cmd != 0) {
            if (channel_state[settings.tc_channel] == 0 || tc_amp > channel_amp[settings.tc_channel] ||
                (tc_amp == channel_amp[settings.tc_channel] && tc_freq > channel_freq[settings.tc_channel])) {
                channel_state[settings.tc_channel] = tc_state_cmd;
                channel_freq[settings.tc_channel] = tc_freq;
                channel_amp[settings.tc_channel] = tc_amp;
            }
        }
        if (rpm_state_cmd != 0) {
            if (channel_state[settings.rpm_channel] == 0 ||
                rpm_amp > channel_amp[settings.rpm_channel] ||
                (rpm_amp == channel_amp[settings.rpm_channel] && rpm_freq > channel_freq[settings.rpm_channel])) {
                channel_state[settings.rpm_channel] = rpm_state_cmd;
                channel_freq[settings.rpm_channel] = rpm_freq;
                channel_amp[settings.rpm_channel] = rpm_amp;
            }
        }

        for (uint8_t channel = 0; channel < 3; ++channel) {
            hpr_send_if_changed(channel, channel_state[channel], channel_freq[channel], channel_amp[channel]);
        }
        ESP_ERROR_CHECK(fan_pwm_set_pct(fan_output_pct));

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_runtime.abs_output_pct = abs_state.output_pct;
        s_runtime.abs_latched = abs_gate.latched;
        s_runtime.tc_output_pct = tc_state.output_pct;
        s_runtime.tc_latched = tc_gate.latched;
        s_runtime.rpm_output_pct = rpm_state.output_pct;
        s_runtime.rpm_latched = rpm_gate.latched;
        s_runtime.fan_output_pct = fan_output_pct;
        xSemaphoreGive(s_state_mutex);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void gpio_quit_isr(void *) {
    app_event_t evt = {};
    evt.group = APP_EVENT_QUIT;
    BaseType_t task_woken = pdFALSE;
    xQueueSendFromISR(s_app_queue, &evt, &task_woken);
    if (task_woken) {
        portYIELD_FROM_ISR();
    }
}

extern "C" void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    s_app_queue = xQueueCreate(APP_EVENT_QUEUE_LEN, sizeof(app_event_t));
    s_state_mutex = xSemaphoreCreateMutex();
    assert(s_app_queue != nullptr && s_state_mutex != nullptr);

    ESP_ERROR_CHECK(settings_load());

    gpio_config_t quit_pin_config = {};
    quit_pin_config.pin_bit_mask = BIT64(APP_QUIT_PIN);
    quit_pin_config.mode = GPIO_MODE_INPUT;
    quit_pin_config.pull_up_en = GPIO_PULLUP_ENABLE;
    quit_pin_config.intr_type = GPIO_INTR_NEGEDGE;
    ESP_ERROR_CHECK(gpio_config(&quit_pin_config));
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_LEVEL1));
    ESP_ERROR_CHECK(gpio_isr_handler_add(APP_QUIT_PIN, gpio_quit_isr, nullptr));

    ESP_ERROR_CHECK(wifi_start());
    ESP_ERROR_CHECK(http_start());
    ESP_ERROR_CHECK(fan_pwm_start());

    BaseType_t task_created = xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, xTaskGetCurrentTaskHandle(), 2, nullptr, 0);
    assert(task_created == pdTRUE);
    ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(2000));

    hid_host_driver_config_t hid_cfg = {};
    hid_cfg.create_background_task = true;
    hid_cfg.task_priority = 5;
    hid_cfg.stack_size = 4096;
    hid_cfg.core_id = 0;
    hid_cfg.callback = hid_host_device_callback;
    hid_cfg.callback_arg = nullptr;
    ESP_ERROR_CHECK(hid_host_install(&hid_cfg));
    ESP_LOGI(TAG, "hid_host_install ok");

    xTaskCreate(network_task, "gt7_net", 8192, nullptr, 4, nullptr);
    xTaskCreate(control_task, "gt7_ctl", 6144, nullptr, 4, nullptr);

    ESP_LOGI(TAG, "ready: AP=%s STA=%s PS5=%s", s_wifi_ap_ip, s_wifi_sta_connected ? s_wifi_sta_ip : "-", s_settings.ps5_ip);

    while (true) {
        app_event_t evt;
        if (xQueueReceive(s_app_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (evt.group == APP_EVENT_QUIT) {
            break;
        }
        if (evt.group == APP_EVENT_HID_DRIVER && evt.hid.event == HID_HOST_DRIVER_EVENT_CONNECTED) {
            handle_hid_connected(evt.hid.handle);
        }
    }

    ESP_ERROR_CHECK(hid_host_uninstall());
}
