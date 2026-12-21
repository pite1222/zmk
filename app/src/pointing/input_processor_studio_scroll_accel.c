/*
 * Copyright (c) 2025 The Conductor Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * Dynamic scroll-acceleration input processor for ZMK Studio.
 *
 * Applies a speed-dependent gain to relative X/Y trackball motion on the
 * scroll layer, before those deltas are mapped to wheel events. The gain
 * curve, velocity proxy, one-poll lag, and per-axis remainder tracking match
 * input_processor_studio_accel.c; runtime parameters are a separate set of
 * globals (studio_scroll_accel_*) so cursor and scroll acceleration stay
 * independent.
 *
 * Place this processor on the scroll layer pipeline before
 * zip_xy_to_scroll_mapper so it scales X/Y by trackball speed.
 *
 * Usage in devicetree:
 *   studio_scroll_accel: studio_scroll_accel {
 *       compatible = "zmk,input-processor-studio-scroll-accel";
 *       #input-processor-cells = <0>;
 *       codes = <INPUT_REL_X INPUT_REL_Y>;
 *   };
 */

#define DT_DRV_COMPAT zmk_input_processor_studio_scroll_accel

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <drivers/input_processor.h>

#include <zmk/keymap.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/*
 * External globals set by pointing_subsystem.c.
 * These are the dynamic scroll acceleration parameters.
 */
extern volatile int32_t studio_scroll_accel_enabled;
extern volatile int32_t studio_scroll_accel_max_milli;  /* max gain x1000 (1800 = 1.8x) */
extern volatile int32_t studio_scroll_accel_threshold;  /* counts/poll where accel starts */
extern volatile int32_t studio_scroll_accel_range;      /* counts/poll span to reach max gain */
extern volatile int32_t studio_scroll_accel_min_milli;  /* low-speed gain x1000 (1000 = off) */
extern volatile int32_t studio_scroll_accel_slow_range; /* counts/poll span of min->1.0x ramp */

/* Q8 fixed point: 256 == 1.0x */
#define SCROLL_ACCEL_GAIN_UNITY 256

struct studio_scroll_accel_config {
    uint8_t type;
    int16_t bypass_layer; /* layer that disables accel while active; -1 = none */
    size_t codes_len;
    uint16_t codes[];
};

struct studio_scroll_accel_data {
    int16_t remainder_x;
    int16_t remainder_y;
    int32_t frame_mag; /* L1 magnitude accumulated over the current frame */
    uint16_t gain_q8;  /* gain applied to the CURRENT frame (one-poll lag) */
};

/* Fast-zone gain: 1.0x up to `threshold`, then linear up to max gain over
 * `range` additional counts. */
static int32_t fast_gain_q8(int32_t magnitude, int32_t threshold, int32_t range,
                            int32_t max_milli) {
    if (magnitude <= threshold) {
        return SCROLL_ACCEL_GAIN_UNITY;
    }
    int32_t over = magnitude - threshold;
    if (over > range) {
        over = range;
    }
    int32_t max_q8 = (max_milli * SCROLL_ACCEL_GAIN_UNITY) / 1000;
    return SCROLL_ACCEL_GAIN_UNITY + ((max_q8 - SCROLL_ACCEL_GAIN_UNITY) * over) / range;
}

/* Speed -> gain curve. Same continuous / output-monotonic curve as
 * studio_accel; see input_processor_studio_accel.c for the derivation. */
static uint16_t compute_gain_q8(int32_t magnitude) {
    if (studio_scroll_accel_enabled == 0) {
        return SCROLL_ACCEL_GAIN_UNITY;
    }

    int32_t threshold = studio_scroll_accel_threshold;
    int32_t range = studio_scroll_accel_range;
    int32_t max_milli = studio_scroll_accel_max_milli;

    if (range <= 0) {
        range = 1;
    }
    if (max_milli < 1000) {
        max_milli = 1000; /* never attenuate below 1.0x in the fast zone */
    }

    int32_t fast = fast_gain_q8(magnitude, threshold, range, max_milli);

    int32_t min_milli = studio_scroll_accel_min_milli;
    int32_t slow_end = studio_scroll_accel_slow_range;
    if (slow_end > threshold) {
        slow_end = threshold;
    }
    if (min_milli == 1000 || min_milli <= 0 || slow_end <= 0) {
        return (uint16_t)fast;
    }

    int32_t min_q8 = (min_milli * SCROLL_ACCEL_GAIN_UNITY) / 1000;
    if (magnitude <= slow_end) {
        return (uint16_t)min_q8;
    }

    if (min_q8 > SCROLL_ACCEL_GAIN_UNITY) {
        int32_t boost =
            SCROLL_ACCEL_GAIN_UNITY + ((min_q8 - SCROLL_ACCEL_GAIN_UNITY) * slow_end) / magnitude;
        return (uint16_t)(boost > fast ? boost : fast);
    }

    int32_t ramp_end = slow_end < threshold ? threshold : threshold + range;
    int32_t ramp = SCROLL_ACCEL_GAIN_UNITY;
    if (magnitude < ramp_end) {
        ramp = min_q8 + ((SCROLL_ACCEL_GAIN_UNITY - min_q8) * (magnitude - slow_end)) /
                            (ramp_end - slow_end);
    }
    return (uint16_t)((fast * ramp) / SCROLL_ACCEL_GAIN_UNITY);
}

static int16_t scale_with_remainder(int16_t value, uint16_t gain_q8, int16_t *remainder) {
    int32_t v = (int32_t)value * (int32_t)gain_q8 + (int32_t)(*remainder);
    int32_t scaled = v / SCROLL_ACCEL_GAIN_UNITY; /* truncates toward zero */
    *remainder = (int16_t)(v - scaled * SCROLL_ACCEL_GAIN_UNITY);
    return (int16_t)scaled;
}

static int studio_scroll_accel_handle_event(const struct device *dev, struct input_event *event,
                                            uint32_t param1, uint32_t param2,
                                            struct zmk_input_processor_state *state) {
    const struct studio_scroll_accel_config *cfg = dev->config;
    struct studio_scroll_accel_data *data = dev->data;

    if (event->type != cfg->type) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool matched = false;
    for (int i = 0; i < cfg->codes_len; i++) {
        if (cfg->codes[i] == event->code) {
            matched = true;
            break;
        }
    }
    if (!matched) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* Bypass entirely while the configured layer is active. Also drop the
     * gain back to 1.0x so motion resumes unaccelerated (and re-ramps) when
     * that layer is left, instead of inheriting a stale gain for one frame. */
    if (cfg->bypass_layer >= 0 && zmk_keymap_layer_active((uint8_t)cfg->bypass_layer)) {
        data->frame_mag = 0;
        data->remainder_x = 0;
        data->remainder_y = 0;
        data->gain_q8 = SCROLL_ACCEL_GAIN_UNITY;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (data->gain_q8 == 0) {
        data->gain_q8 = SCROLL_ACCEL_GAIN_UNITY; /* first event after boot */
    }

    int16_t orig = event->value;
    if (event->code == 0x00 /* INPUT_REL_X */) {
        event->value = scale_with_remainder(orig, data->gain_q8, &data->remainder_x);
    } else if (event->code == 0x01 /* INPUT_REL_Y */) {
        event->value = scale_with_remainder(orig, data->gain_q8, &data->remainder_y);
    } else {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    data->frame_mag += abs(orig);

    /* The last event of a poll carries sync regardless of axis (the driver
     * omits zero-delta axes, so X-only and Y-only frames are normal). Latch
     * the gain for the NEXT frame from this frame's combined magnitude at
     * that boundary (L1 norm is cheap and adequate). */
    if (event->sync) {
        data->gain_q8 = compute_gain_q8(data->frame_mag);
        LOG_DBG("studio_scroll_accel: mag=%d -> next gain_q8=%u", data->frame_mag, data->gain_q8);
        data->frame_mag = 0;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api studio_scroll_accel_driver_api = {
    .handle_event = studio_scroll_accel_handle_event,
};

#define STUDIO_SCROLL_ACCEL_INST(n)                                                                \
    static struct studio_scroll_accel_data studio_scroll_accel_data_##n = {                        \
        .gain_q8 = SCROLL_ACCEL_GAIN_UNITY,                                                        \
    };                                                                                             \
    static const struct studio_scroll_accel_config studio_scroll_accel_config_##n = {              \
        .type = DT_INST_PROP_OR(n, type, INPUT_EV_REL),                                            \
        .bypass_layer = DT_INST_PROP_OR(n, bypass_layer, -1),                                      \
        .codes_len = DT_INST_PROP_LEN(n, codes),                                                   \
        .codes = DT_INST_PROP(n, codes),                                                           \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, &studio_scroll_accel_data_##n,                            \
                          &studio_scroll_accel_config_##n, POST_KERNEL,                            \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &studio_scroll_accel_driver_api);

DT_INST_FOREACH_STATUS_OKAY(STUDIO_SCROLL_ACCEL_INST)
