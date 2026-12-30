#!/usr/bin/python3 -IS
"""Tuning of the Moto G60s cameras for libcamera (IPA mtkisp50).

The output is made from files of the manufacturer on the phone it is for, and stays there.

    camera-tuning.py <folder with the original files> <output folder>

The original files are the camera libraries on the vendor partition of Android (lib64). They are searched below the
first folder and only read: nothing in them is executed. The output is

    ov64b40.yaml (main), ov16a1q.yaml (front), s5k5e9.yaml (macro), s5k4h7.yaml (ultra wide)
    reference.json  what the calibration of the single camera module on the phone starts from

An output file is replaced as a whole and only with complete data, after an error the old one stays.

Only files with a known checksum are taken (SOURCES). The place of every value has been checked with them; for another
version that has to be done again.
"""

import hashlib
import json
import math
import os
import re
import struct
import sys

# Goes up when the files get other content.
EXPORT = 1

MAIN, FRONT, MACRO, WIDE = "ov64b40", "ov16a1q", "s5k5e9", "s5k4h7"

LIBRARY = "mot_lisbon_%s_mipi_raw_tuning.so"
TABLES = "libCamera_motlisbon%smipiraw_%s.so"
SYMBOL = "motlisbon%smipiraw_%s_%04d"

# Files for each camera and their checksums: first the library, then the files with the tables
SOURCES = {
    MAIN: {
        LIBRARY % MAIN:
            "ec00f25647a0c9417a309d327f6635e9bed6b3e6f5a1fc268598392da6569277",
        TABLES % (MAIN, "Scene_Capture"):
            "31a4650fb628b6224b3c84a0508c05010b073383e6eca35252bae1943b9b2e5d",
        TABLES % (MAIN, "Scene_Preview"):
            "b7ea93b708478ddb4213f329633d4b4f9500ce053b0d2002849207a30df1f12c",
        TABLES % (MAIN, "Video_1080"):
            "19daf9164c279f18f3f5fb7a5afa448221d0d72eaba721b9a71af0a346678ef6",
        TABLES % (MAIN, "Video_4k"):
            "8eb399ef56f4692c64ce632d5d81fc638f6c169b20f90997077f0347a1a14410",
    },
    FRONT: {
        LIBRARY % FRONT:
            "209866abfe2ec9b6b1cafeb1ee3bf9e96b6574ff18301128b68ee04bf475d7e9",
        TABLES % (FRONT, "Capture_4cell"):
            "f1bd95280ce430f0c132051cbe2eaeb03b51f6b0b566721386076f2fa3d53719",
        TABLES % (FRONT, "Capture_Face_4cell"):
            "82044021da45c67e9de540e05b463ac05136c3af4cb4af37320ff094fd152b37",
        TABLES % (FRONT, "Preview"):
            "300f85f0fb8736aed62f3359ae5e621205b01d9bfbaeadae2bec3912cd5a547c",
        TABLES % (FRONT, "Preview_Face"):
            "e5f699315edd56e8a3745ff53dbf3ff5fc2b595688031f860e9ae25d2fa9a88b",
        TABLES % (FRONT, "Video_Normal"):
            "3e8c6404b69149191c58edf011fd1a27fcae41893d236f89d7770d2757168057",
    },
    MACRO: {
        LIBRARY % MACRO:
            "ed81a021c5638c07a46bfc4f239d521edcebaf33661f03814926cc5d954ff32f",
        TABLES % (MACRO, "Scene_Capture"):
            "68547cfa98d1f8e76cccad063aabecb7fb3492c37abb6fd30b852d764ea02b17",
        TABLES % (MACRO, "Scene_Capture_4cell"):
            "1d0c988209f5cd1114cc543203c41592a5f3dd5a3cf2e8f9db79c9b2abfd7811",
        TABLES % (MACRO, "Scene_Preview"):
            "bd84f343042bdb28f270095c058d99eb1e423b38b7c8d5ac75e35973bce8052a",
        TABLES % (MACRO, "Video_1080"):
            "b509b56524ce5623e8412a991db4b892a314f2c74caa1406d714c58ee7cfea92",
    },
    WIDE: {
        LIBRARY % WIDE:
            "dba7e4df95cceadfce10ce1eb7b3a89dee56aea58971fcb112369556eecc6419",
        TABLES % (WIDE, "Scene_Capture"):
            "bb0e156ada7fb75da5e72c66cdcda8127f692a5804313042106e75ca12068fc1",
        TABLES % (WIDE, "Scene_Preview"):
            "daf1333ac7de41b76b67c3d92578eb8192356f439fec2d97ae2595cc847a056e",
        TABLES % (WIDE, "Video_1080"):
            "cd0aee56aa3b8fef6a0dcdd0905caa26bb8d383b4052e1ea34921fb0d3f8cd37",
    },
}


class Unusable(Exception):
    pass


def expect(condition, what):
    """The files have to look like the ones this was written for"""
    if not condition:
        raise Unusable("unexpected content: " + what)


# ----------------------------------------------------------------------------------------------------------------------
# Fields of the image processor, named as in its parameters (kernel header mtk-dip-mt6785.h)
#
# Each table is a list of 32 bit words. A field is <word>.<lowest bit>:<number of bits>, several of them are a list.
# ----------------------------------------------------------------------------------------------------------------------

SHARPEN = {
    "band_offset": "0.0:8 0.8:8 0.16:8",
    "band_slope": "1.0:8 1.8:8 1.16:8",
    "band_ratio": "1.24:5",
    "band_core_th": "2.0:8 2.8:8 2.16:8",
    "core_th": "2.24:8",
    "band_gain": "3.0:5 3.8:5 3.16:5",
    "luma_gain": "4.0:9 4.10:9 4.20:9 5.0:9 5.10:9 5.20:9 6.22:9",
    "radial_gain": "6.0:8 6.8:8",
    "radial_response_ratio": "6.16:5",
    "gain_curve_radial": "6.21:1",
    "gain_curve_x": "7.8:8 8.8:8 9.8:8 10.8:8",
    "gain_curve_y": "7.16:10 8.16:10 9.16:10 10.16:10",
    "gain_curve_aux": "11.16:10",
    "gain_curve_th_over": "12.0:8",
    "gain_curve_th_under": "12.8:8",
    "gain_curve_th_min": "12.16:8",
    "response_smooth": "13.0:3",
    "overshoot_clip": "13.4:3",
    "dot_reduction": "13.8:8",
    "dot_th": "13.16:8",
    "response_clip": "14.0:8",
    "response_clip_luma_th": "14.8:8",
    "response_clip_luma_lower": "14.16:8",
    "response_clip_luma_upper": "14.24:8",
    "master_gain_neg": "15.0:8",
    "master_gain_pos": "15.8:8",
    "strength_upper": "16.0:8",
    "strength_lower": "16.8:8",
    "strength_edge_slope": "17.0:8",
    "strength_edge_offset": "17.8:8",
    "strength_response_slope": "17.16:8",
    "strength_response_offset": "17.24:8",
    "luma_limit_diff": "18.0:8",
    "luma_contrast_level": "18.8:3",
    "luma_min_sel": "18.12:3",
    "luma_max_sel": "18.16:3",
    "chroma_contrast_level": "18.20:3",
    "chroma_min_sel": "18.24:2",
    "chroma_max_sel": "18.28:2",
    "chroma_boost_limit_upper": "19.0:8",
    "chroma_boost_limit_lower": "19.8:8",
    "chroma_boost_gain": "19.16:8",
    "chroma_boost_enable": "19.24:1",
    "chroma_boost_y_const": "20.0:8",
    "chroma_boost_y_offset": "20.8:8",
    "chroma_boost_y_offset_sel": "20.16:2",
    "regions_enable": "21.31:1",
    "region_enable": "21.30:1 24.30:1 27.30:1",
    "region_radius_slope2": "21.20:10 24.20:10 27.20:10",
    "region_radius_slope": "21.8:10 24.8:10 27.8:10",
    "region_radius_range": "21.0:6 24.0:6 27.0:6",
    "region_angle_slope": "22.0:10 25.0:10 28.0:10",
    "region_angle_range": "22.10:6 25.10:6 28.10:6",
    "region_angle_center": "22.16:8 25.16:8 28.16:8",
    "region_radius_center": "22.24:8 25.24:8 28.24:8",
    "region_lowpass_gain": "23.0:6 26.0:6 29.0:6",
    "region_lowpass_enable": "23.6:1 26.6:1 29.6:1",
    "region_edge_enable": "23.7:1 26.7:1 29.7:1",
    "region_edge_slope": "23.8:6 26.8:6 29.8:6",
    "region_edge_th": "23.14:6 26.14:6 29.14:6",
    "region_confidence_gain": "23.20:4 26.20:4 29.20:4",
    "region_gain": "23.24:8 26.24:8 29.24:8",
}

DENOISE = {
    "chroma_enable": "0.0:1",
    "luma_enable": "0.1:1",
    "luma_filter_sel": "0.4:1 0.6:1 0.8:2 0.10:2",
    "radial_link": "0.24:1",
    "filter_mode": "1.0:2",
    "chroma_smooth_edge": "1.8:2",
    "chroma_filter": "1.12:1",
    "chroma_smooth_edge_th": "1.24:3",
    "center_gain_lo_th": "2.0:5",
    "center_gain_hi_th": "2.8:5",
    "luma_slope_v_th": "2.16:8",
    "luma_slope_h_th": "2.24:8",
    "luma_vert_act_th": "3.0:5",
    "luma_aux_gain_th": "3.8:5",
    "luma_vert_sigma": "3.16:8",
    "luma_scale_x": "4.0:8 4.8:8 4.16:8 4.24:8 43.0:8 43.8:8 43.16:8 43.24:8",
    "luma_scale_y": "5.0:5 5.8:5 5.16:5 5.24:5 44.0:5 44.8:5 44.16:5 44.24:5 46.0:5",
    "luma_scale_slope": "6.0:5 6.8:5 6.16:5 6.24:5 45.0:5 45.8:5 45.16:5 45.24:5 46.8:5",
    "chroma_scale_x": "7.0:8 7.8:8 7.16:8",
    "chroma_scale_y": "8.0:5 8.8:5 8.16:5 8.24:5",
    "chroma_scale_slope": "9.0:5 9.8:5 9.16:5 9.24:5",
    "luma_act_y": "10.0:8 10.8:8 10.16:8 10.24:8",
    "luma_act_slope": "11.0:6 11.8:6 11.16:6 11.24:6",
    "luma_act_x": "47.0:8 47.8:8 47.16:8",
    "radial_x": "12.0:8 12.8:8 12.16:8",
    "radial_y": "13.0:6 13.8:6 13.16:6 13.24:6",
    "radial_slope": "14.0:6 14.8:6 14.16:6 14.24:6",
    "radial_chroma_gain": "18.0:4",
    "radial_scale_gain": "18.4:3",
    "luma_range_v":
        "15.0:8 15.8:8 15.16:8 15.24:8 17.0:8 17.8:8 17.16:8 17.24:8 19.0:8 19.8:8 19.16:8 19.24:8 20.0:8 "
        "20.8:8 20.16:8 20.24:8",
    "chroma_aux_gain_th": "16.8:5",
    "chroma_luma_diff_th": "16.16:8",
    "luma_range_h":
        "21.0:8 21.8:8 21.16:8 21.24:8 22.0:8 22.8:8 22.16:8 22.24:8 23.0:8 23.8:8 23.16:8 23.24:8 28.0:8 "
        "28.8:8 28.16:8 28.24:8",
    "act_radial_gain": "27.0:4",
    "act_diff_hi_th": "27.8:5",
    "act_diff_gain": "27.20:4",
    "act_diff_lo_th": "27.24:5",
    "chroma_range_v": "29.0:8 29.8:8 29.16:8 29.24:8",
    "luma_act_center_offset": "30.0:6",
    "luma_act_center_gain": "30.8:6",
    "luma_act_center_th": "30.16:6",
    "chroma_range_h": "31.0:8 31.8:8 31.16:8 31.24:8",
    "luma_range_ratio_th": "32.0:4 32.4:4 32.8:4 32.12:4",
    "luma_range_ratio_slope": "32.16:2 32.20:2 32.24:2 32.28:2",
    "luma_hf_weight": "33.0:5 33.8:5 33.16:5 33.24:5",
    "luma_hf_core_th": "34.0:8",
    "luma_hf_core_slope": "34.8:2",
    "luma_hf_clip": "34.16:8",
    "hf_balance_mode": "34.24:2",
    "luma_hf_act_x": "35.0:8 35.8:8 35.16:8 35.24:8",
    "luma_hf_act_y": "36.0:7 36.8:7 36.16:7 36.24:7 39.0:7",
    "luma_hf_act_slope": "40.0:6 40.8:6 40.16:6 40.24:6 39.8:6",
    "act_blend_base": "37.8:7",
    "chroma_dither": "37.16:5 37.24:5",
    "center_gain_lo_th_lpf": "38.0:5",
    "center_gain_hi_th_lpf": "38.8:5",
    "luma_hf_luma_x": "41.0:8 41.8:8",
    "luma_hf_luma_y": "41.16:7 41.24:7 42.0:7",
    "luma_hf_luma_slope": "42.8:5 42.16:5 42.24:5",
}

DEMOSAIC = {
    "color_diff_gain_slope": "0.0:4",
    "color_diff_gain_offset": "0.4:8",
    "color_diff_gain_ratio": "0.12:5",
    "color_diff_kernel": "0.17:1",
    "offset_a": "1.0:8",
    "level_slope": "1.8:4 2.20:4 2.8:4",
    "level_offset": "1.12:8 2.24:8 2.12:8",
    "color_diff_slope_luma": "1.20:5",
    "color_diff_slope_chroma": "1.25:5",
    "offset_b": "2.0:8",
    "luma_weight": "3.18:9 3.9:9 3.0:9 4.18:9 4.9:9 4.0:9",
    "radial_enable": "5.0:1",
    "radial_ratio2": "5.1:5",
    "radial_gain": "5.14:8 5.6:8",
    "core_th": "6.0:8 9.0:8",
    "gain_a": "6.13:5 6.8:5 16.0:6",
    "gain_b": "6.23:5 6.18:5",
    "noise_strength": "7.10:5 7.5:5 7.0:5",
    "crosstalk_slope": "7.15:4",
    "crosstalk_offset": "7.19:8",
    "crosstalk_ratio": "7.27:5",
    "noise_gain": "8.0:4",
    "noise_slope": "8.4:4",
    "noise_offset": "8.24:8 8.16:8 8.8:8",
    "ratio_a": "9.8:4",
    "band_gain": "9.22:5 9.17:5 9.12:5",
    "band_strength": "9.27:5",
    "band_upper": "10.16:8 10.0:8 11.8:8",
    "band_lower": "10.24:8 10.8:8 11.16:8",
    "band_slope_left": "11.0:4",
    "band_slope_right": "11.4:4",
    "clip_th": "12.0:8",
    "undershoot_th": "12.8:8",
    "overshoot_th": "12.16:8",
    "ratio_b": "13.0:5",
    "radial_ratio": "13.5:5",
    "mode_a": "13.10:1",
    "bound_upper": "14.0:8",
    "bound_lower": "14.8:8",
    "ratio_c": "15.0:4",
    "gain_c": "16.6:6",
    "clip_flag": "17.0:1",
    "bound_blend": "17.1:5",
    "threshold_a": "18.0:4",
    "threshold_b": "18.4:4",
    "gain_pos": "19.0:5",
    "gain_neg": "19.5:5",
}

DENOISE2 = {
    "luma_enable": "0.1:1",
    "scale_mode": "0.4:2",
    "chroma_ref_luma": "0.8:1",
    "radial_link": "0.24:1",
    "chroma_smooth_edge": "1.8:2",
    "chroma_filter": "1.12:1",
    "chroma_threshold": "2.28:4",
    "luma_scale_x": "3.0:8 3.8:8 3.16:8",
    "luma_scale_y": "4.0:5 4.8:5 4.16:5 4.24:5",
    "luma_scale_slope": "5.0:5 5.8:5 5.16:5 5.24:5",
    "radial_x": "6.0:8 6.8:8 6.16:8",
    "radial_y": "7.0:6 7.8:6 7.16:6 7.24:6",
    "radial_slope": "8.0:6 8.8:6 8.16:6 8.24:6",
    "aux_v_gain": "9.0:4",
    "aux_gain_th": "9.8:5",
    "chroma_luma_diff_th": "9.16:8",
    "chroma_mode": "9.24:1",
    "aux_th": "10.0:8 10.8:8 10.16:8 10.24:8",
    "radial_chroma_gain": "11.0:4",
    "luma_weight": "11.16:4",
    "core_th": "12.0:5",
    "core_slope": "12.8:3",
    "diff_th": "12.12:5",
    "diff_slope": "12.20:3",
    "class_th": "12.24:8 13.12:6 14.0:8",
    "class_slope": "13.0:3 13.20:3 14.8:3",
    "class_level": "13.4:5 13.24:5 14.12:5",
    "class_offset": "16.0:8 16.8:6 16.16:8",
    "variance": "14.20:3",
    "strength": "14.24:6 15.0:6 15.8:6 15.16:6 15.24:6",
    "act_blend_base": "17.8:7",
    "chroma_dither": "17.16:5 17.24:5",
}

TEMPORAL = {
    "luma_enable": "1.31:1",
    "chroma_enable": "1.30:1",
    "strength_max": "2.6:6",
    "blend_ratio": "2.27:5 2.22:5 2.17:5 2.12:5",
    "noise_level": "3.26:6",
    "noise_slope": "3.20:6",
    "small_diff_th": "4.10:6",
    "motion_penalty_th": "4.16:6",
    "motion_penalty_weight": "4.22:4",
    "block_diff_th": "4.26:4",
    "block_luma": "5.26:6 5.20:6 5.14:6 5.8:6 5.2:6 6.26:6 6.20:6 6.14:6",
    "block_chroma": "6.8:6 6.2:6 7.26:6 7.20:6 7.14:6 7.8:6 7.2:6 8.26:6",
    "texture_level": "8.20:6 8.14:6 8.8:6 8.2:6 9.26:6 9.20:6 9.14:6 9.8:6",
    "detail_base": "9.2:6 10.26:6 10.20:6 10.14:6 10.8:6 10.2:6 11.26:6 11.20:6",
    "texture_base": "11.14:6 11.8:6 11.2:6 12.26:6 12.20:6 12.14:6 12.8:6 12.2:6",
    "motion_curve": "13.26:6 13.20:6 13.14:6 13.8:6 13.2:6 14.26:6 14.20:6 14.14:6",
    "variance_weight": "14.8:6 14.2:6 15.26:6 15.20:6 15.14:6 15.8:6 15.2:6 16.26:6",
    "smooth_weight": "16.20:6 16.14:6 16.8:6 16.2:6 17.26:6 17.20:6 17.14:6 17.8:6",
    "diff_level": "18.26:6 18.20:6 18.14:6 18.8:6 18.2:6 19.26:6 19.20:6 19.14:6 19.8:6",
    "pattern_mode": "20.0:2",
    "pattern_cycle": "20.20:6 20.14:6 20.8:6 20.2:6",
    "pattern_texture_th": "21.26:6 21.20:6 21.14:6 21.8:6",
    "pattern_texture_offset": "21.2:6",
}

# The part of the raw noise reduction that has a table. The rest is in RAW_NOISE_REST.
RAW_NOISE = {
    "ratio": "0.0:9",
    "noise_offset": "1.0:9 1.9:9 1.18:9",
    "noise_slope": "2.0:9 2.9:9 2.18:9",
    "radial_gain": "6.11:10 6.1:10",
    "eps": "0.9:8",
    "range": "3.0:6 3.6:6 3.12:6 3.18:6",
    "median_ratio": "4.0:7",
    "profile_ratio": "4.7:7",
    "radius": "4.14:3",
    "th_right": "4.17:6",
    "th_left": "4.23:6",
    "flat_mode": "5.0:1",
    "gradient_ratio": "5.1:6",
    "lowpass_ratio": "5.7:8",
    "intensity_offset": "5.15:8",
    "radial_enable": "6.0:1",
    "level_th": "7.24:8 7.8:8",
    "level_slope": "7.16:8 7.0:8",
}

BLEND = {
    "luma_enable": "0.4:1",
    "chroma_enable": "0.6:1",
    "weight_to_base": "0.0:1",
    "luma_pass_base": "0.5:1",
    "chroma_pass_base": "0.7:1",
    "weight_min": "0.8:8",
    "weight_max": "0.16:8",
    "slope": "0.24:8",
    "map_start": "1.0:8",
    "map_end": "1.16:8",
}


def fields(layout, words):
    result = {}
    for name, places in layout.items():
        values = []
        for place in places.split():
            word, bit, width = map(int, re.split("[.:]", place))
            values.append(words[word] >> bit & (1 << width) - 1)
        result[name] = values if len(values) > 1 else values[0]
    return result


def signed(value, bits=32):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> bits - 1 else value


# ----------------------------------------------------------------------------------------------------------------------
# What is known about each camera
# ----------------------------------------------------------------------------------------------------------------------

# Tables with a set for each of the 20 steps of the ISO: number of the first one, for each use
#   preview, video, still, burst: a frame of a burst before it is merged
# "iso": place of the steps in the library
# "light": the matrices for 2856 K (incandescent), 4000 K (fluorescent), 6500 K (daylight)
# "colour": first of the tables for brightness and colour temperature
# "shading": place of the head, and which of the four tables is which colour; "native": pixels it is made for
CAMERAS = {
    MAIN: dict(
        iso=0xCA554, light=(0, 2, 4), matrix=0, curve=4, exposure=4, colour=0, burst=0, merge=0, blend=0,
        sharpen=dict(preview=240, video=260, still=0),
        denoise=dict(preview=320, video=340, still=0, burst=20),
        demosaic=dict(preview=160, video=180, still=0, burst=20),
        temporal=dict(preview=80, video=120),
        shading=0xE2A74, channels=dict(r=3, gr=2, gb=1, b=0), size=(4624, 3472), native=(9248, 6944), aperture=1.7),
    FRONT: dict(
        iso=0xCA1A4, light=(0, 3, 4), matrix=6, curve=3, exposure=1, colour=60, burst=0, merge=0, blend=0,
        sharpen=dict(preview=180, video=200, still=60),
        denoise=dict(preview=220, video=240, still=80, burst=20),
        demosaic=dict(preview=140, video=160, still=40, burst=20),
        temporal=dict(preview=100, video=80),
        shading=0xE26C4, channels=dict(r=3, gr=2, gb=1, b=0), size=(2304, 1728), native=(4608, 3456), aperture=2.2),
    # The sensor corrects the shading by itself
    MACRO: dict(
        iso=0x1C7500, light=(0, 3, 4), matrix=0, curve=2, exposure=0, colour=0, burst=1, merge=20, blend=20,
        sharpen=dict(preview=140, video=160, still=0),
        denoise=dict(preview=180, video=200, still=0, burst=20),
        demosaic=dict(preview=100, video=120, still=0, burst=20),
        temporal=dict(preview=60),
        shading=None, aperture=2.4),
    WIDE: dict(
        iso=0xC6E02, light=(0, 2, 4), matrix=0, curve=2, exposure=0, colour=0, burst=0, merge=0, blend=0,
        sharpen=dict(preview=120, video=140, still=0),
        denoise=dict(preview=160, video=180, still=0, burst=20),
        demosaic=dict(preview=80, video=100, still=0, burst=20),
        temporal=dict(preview=40),
        shading=0xDF324, channels=dict(r=1, gr=0, gb=3, b=2), size=(3264, 2448), native=(3264, 2448), aperture=2.2),
}

# Exposure times and gains over the brightness, in the library of the main camera and used for all of them: tables of
# 200 rows for 60 Hz and 200 rows for 50 Hz light, a row is time in us, analogue gain, digital gain (1024 = 1), flags
PROGRAMS, PROGRAM_ROWS = 0x1CBC18, 200
PROGRAM = dict(preview=0, still=1, video=2)

# The second noise reduction where a camera has no usable table: the one of the main camera with this number
DENOISE2_USUAL = 34


# ----------------------------------------------------------------------------------------------------------------------
# Values that are not from the files: found by measuring and by looking at pictures
# ----------------------------------------------------------------------------------------------------------------------

LIGHT = 2856, 4000, 6500
ISO = 100, 400, 800, 1200, 1600, 2400, 3200, 4800, 6400, 9600, 12800

# In the preview the tables alone have hardly any effect on the noise over time: from this ISO on other values
CALM = {
    2000: dict(noise_level=40),
    4800: dict(noise_level=63, block_luma=[32] * 8, block_chroma=[32] * 8, motion_curve=[0, 0, 0, 0, 0, 0, 20, 32]),
    8000: dict(motion_curve=[0, 0, 0, 0, 0, 0, 0, 8]),
}

# Weight over the distance from the centre
RADIAL = dict(center_x=2301, center_y=1731, radius=[855, 1710, 2280], weight=[0, 64, 128, 192, 255],
              slope=[4906, 4906, 7358, 6963])
RAW_NOISE_REST = dict(norm_gain=[1630, 512, 561], norm_offset=[0, 0, 0], black_gain=4368)

FOCUS = dict(
    map=[0.1, 468, 10.0, 775], default=0.4, range=[-0.8, 10.5], step=1.25, window=0.67, mode="continuous",
    monitorInterval=2, search="climb", climbStep=1.6, region=0.25, settleFrames=2, sceneChangeFrames=20,
    targetedRange=[-0.8, 17.5],
    pd=dict(slope=21.5, offset=-0.8, minConfidence=50, grid=[3, 3], region=0.3, tapSize=0.2, maxShift=8, deadband=12,
            agreement=16, confirmFrames=3, startFrames=2, waitFrames=6, holdFrames=15, maxJumps=2, fineRange=32,
            maxBias=30, minLevel=30, fineStep=8))


# ----------------------------------------------------------------------------------------------------------------------
# The original files
# ----------------------------------------------------------------------------------------------------------------------


class Files:
    def __init__(self, folder):
        self.found, self.data, self.symbols = {}, {}, {}
        names = {name for files in SOURCES.values() for name in files}
        for place, folders, files in os.walk(folder):
            folders.sort()
            for name in names.intersection(files):
                self.found.setdefault(name, []).append(os.path.join(place, name))

    def read(self, sensor, name):
        if name not in self.data:
            if name not in self.found:
                raise Unusable("%s not found" % name)
            for path in self.found[name]:
                with open(path, "rb") as f:
                    data = f.read()
                if hashlib.sha256(data).hexdigest() == SOURCES[sensor][name]:
                    break
            else:
                raise Unusable("%s is of another version, it has to be checked first" % self.found[name][0])
            self.data[name] = data
        return self.data[name]

    def library(self, sensor):
        return self.read(sensor, LIBRARY % sensor)

    def words(self, sensor, table, number):
        """A table by its number, from the file that has it"""
        if sensor not in self.symbols:
            self.symbols[sensor] = {}
            for name in SOURCES[sensor]:
                if name != LIBRARY % sensor:
                    data = self.read(sensor, name)
                    for symbol, place in symbols(data):
                        self.symbols[sensor][symbol] = data, place
        name = SYMBOL % (sensor, table, number)
        expect(name in self.symbols[sensor], name)
        data, (offset, size) = self.symbols[sensor][name]
        return struct.unpack_from("<%dI" % (size // 4), data, offset)


def symbols(data):
    """Name and place of everything the file offers (ELF, 64 bit, little endian)"""
    expect(data[:6] == b"\x7fELF\x02\x01", "not a library")
    (start,), (size, count) = struct.unpack_from("<Q", data, 40), struct.unpack_from("<HH", data, 58)
    sections = [struct.unpack_from("<IIQQQQIIQQ", data, start + i * size) for i in range(count)]
    for _, kind, _, _, table, length, link, _, _, step in sections:
        if kind != 11:
            continue
        names = sections[link][4]
        for entry in range(table, table + length, step):
            name, info, _, section, address, size = struct.unpack_from("<IBBHQQ", data, entry)
            if info & 15 != 1 or not 0 < section < count or not size:
                continue
            _, kind, _, base, offset, _, _, _, _, _ = sections[section]
            if kind != 8:
                name = data[names + name : data.index(b"\0", names + name)].decode("ascii", "replace")
                yield name, (offset + address - base, size)


# ----------------------------------------------------------------------------------------------------------------------
# Colour
# ----------------------------------------------------------------------------------------------------------------------


def matrices(files, sensor):
    """For each light the gains of red and blue that make it white, and the colour matrix"""
    camera = CAMERAS[sensor]
    words = files.words(sensor, "CCM", camera["matrix"])
    expect(words[0] == 5, "number of colour matrices")
    result = {}
    for light, number in zip(LIGHT, camera["light"]):
        matrix = []
        for row in range(3):
            two, one = words[4 + 6 * number + 2 * row :][:2]
            values = [signed(x, 13) for x in (two, two >> 16, one)]
            expect(abs(sum(values) - 512) <= 2, "colour matrix")
            matrix += [x / 512 for x in values]
        red, green, blue = words[64 + 3 * number :][:3]
        expect(green == 512, "gains of a light")
        result[light] = (red / green, blue / green), matrix
    return result


def white_balance(files, sensor):
    points = {light: gains for light, (gains, _) in matrices(files, sensor).items()}

    def extend(light, first, second):
        """Straight on in 1/temperature and 1/gain"""
        weight = (1e6 / light - 1e6 / first) / (1e6 / second - 1e6 / first)
        return [1 / (1 / a + weight * (1 / b - 1 / a)) for a, b in zip(points[first], points[second])]

    points[2300], points[8000] = extend(2300, 2856, 4000), extend(8000, 4000, 6500)
    result = dict(
        algorithm="bayes",
        speed=0.5,
        colourGains=[dict(ct=light, gains=[round(x, 4) for x in points[light]]) for light in sorted(points)],
        priors=[dict(lux=0, ct=[2000, 8000], probability=[1.0, 1.0])],
        AwbMode=dict(
            AwbAuto=dict(lo=2300, hi=8000),
            AwbIncandescent=dict(lo=2300, hi=3200),
            AwbFluorescent=dict(lo=3500, hi=4500),
            AwbDaylight=dict(lo=5000, hi=6600)),
        transversePos=0.02,
        transverseNeg=0.02,
        colourError="whitepoint",
        minSnr=4.0,
        lowSnr=1.5,
        blackError=0.25,
        window=4,
        startTemperature=4000,
        preference=dict(
            ct=[2300, 2850, 3500, 4500],
            lv=[5.0, 10.0],
            rg=[[1.38, 1.28, 1.12, 1.0], [1.18, 1.13, 1.06, 1.0]],
            bg=[[0.62, 0.73, 0.88, 1.0], [0.78, 0.85, 0.94, 1.0]],
            fNumber=CAMERAS[sensor]["aperture"]))
    if sensor == MAIN:
        result.update(speed=0.7, window=2, transversePos=0.06, transverseNeg=0.06, maxZoneLevel=0.6,
                      rendering=dict(band=30, speed=0.1, switch=60), sensitivity=[1.0, 1.0])
    return result


def colour_matrix(files, sensor):
    return dict(ccms=[dict(ct=light, ccm=matrix) for light, (_, matrix) in matrices(files, sensor).items()],
                strength=dict(iso=[800, 3200, 12800], value=[1.0, 0.85, 0.7]))


def saturation(files, sensor):
    """Tables for 6 steps of brightness, of which the fourth is light value 5 and the last 12, and 10 temperatures"""
    camera = CAMERAS[sensor]
    steps = struct.unpack_from("<10h", files.library(sensor), camera["iso"] + 40)
    expect(steps[0] == 2000 and steps[-1] == 6500 and list(steps) == sorted(steps), "steps of the temperature")

    def value(level, light):
        upper = next(i for i, x in enumerate(steps) if x >= light)
        lower = upper if steps[upper] == light else upper - 1
        low, high = (files.words(sensor, "COLOR", camera["colour"] + 10 * level + i)[49] & 1023 for i in (lower, upper))
        if low == high:
            return high / 128
        # whole numbers in 1/temperature, rounded to the nearest
        at, start, end = (1000000 // x for x in (light, steps[upper], steps[lower]))
        change = (abs(low - high) * (at - start) + (end - start) // 2) // (end - start)
        return (high + change if low > high else high - change) / 128

    lights = [2900, 4000, 6500]
    values = [[round(value(level, light), 4) for light in lights] for level in (3, 5)]
    # not above normal in little light
    values[0] = [min(x, 1.0) for x in values[0]]
    return dict(saturation=dict(lv=[5.0, 12.0], ct=lights, values=values, fNumber=camera["aperture"]))


def tone_curve(files, sensor):
    words = files.words(sensor, "GMA", CAMERAS[sensor]["curve"])[:192]
    expect(all(x >> 20 == x >> 10 & 1023 == x & 1023 for x in words), "tone curve")
    points = []
    for i, word in enumerate(words):
        x = 2 * i if i < 64 else 4 * i - 128 if i < 96 else 8 * i - 512
        points += [round(x / 1024, 9), round((word & 1023) / 1023, 9)]
    expect(points[1::2] == sorted(points[1::2]), "tone curve")
    return dict(points=points, shadowLift=0.0)


# ----------------------------------------------------------------------------------------------------------------------
# Exposure
# ----------------------------------------------------------------------------------------------------------------------


def program(files, number):
    """Longest times with the highest gain that belongs to each, for 50 Hz light"""
    place = PROGRAMS + (2 * number + 1) * PROGRAM_ROWS * 16
    rows = list(struct.iter_unpack("<4i", files.library(MAIN)[place : place + PROGRAM_ROWS * 16]))
    expect(rows[0][0] > 0 and all(0 <= time <= 200000 and 0 <= a <= 1 << 20 for time, a, _, _ in rows), "exposure")
    highest = {}
    for time, analogue, digital, _ in rows:
        if time >= 9900:
            time = round(time / 100) * 100
            highest[time] = max(highest.get(time, 0), analogue * digital / 1024 / 1024)
    result = []
    for time, gain in highest.items():
        # each step has to be brighter than the one before
        if not result or time * gain > result[-1][0] * result[-1][1]:
            result.append([time, round(gain, 4)])
    return result


def exposure(files, sensor):
    own = files.words(sensor, "AE", CAMERAS[sensor]["exposure"])
    words = files.words(MAIN, "AE", CAMERAS[MAIN]["exposure"])
    expect(own[71] == own[72] and 20 <= own[71] <= 120, "target of the exposure")
    expect(words[0x1620 // 4] == 4 and words[0x68C // 4] == 0, "exposure")
    steps = {use: program(files, number) for use, number in PROGRAM.items()}
    result = dict(
        proportionalGain=0.2,
        maxStep=0.3,
        minGainStep=0.02,
        maxExposureFactor=3.03,
        extensionGain=8.0,
        exposureTarget=round(own[71] / 256, 4),
        maxDigitalGain=8.0,
        exposureSpeed=0.6,
        maxExposureStep=2.0,
        exposureTolerance=0.05,
        metering="zones",
        channelWeights=list(words[0x668 // 4 :][:3]),
        colourGains=True,
        zoneWeights=list(words[0x690 // 4 :][:25]),
        fNumber=CAMERAS[sensor]["aperture"],
        program=dict(preview=steps["preview"], video=steps["video"], still=steps["still"]),
        targetCurve=dict(bv=[-5.6, -4.7, -4.0, -2.2, 1.0, 4.0], stops=[0.45, 0.47, 0.97, 2.0, 1.0, 0.5]),
        highlight=dict(
            fraction=words[0x1E8 // 4] / 1000,
            bv=[signed(x) / 1000 for x in words[0x1624 // 4 :][:4]],
            limit=list(words[0x1644 // 4 :][:4]),
            strength=2.4,
            maxStops=1.3))
    if sensor == MAIN:
        result["afFrameRate"] = True
        result["highlight"]["limit"][0] = 105
        result["highlight"]["maxStops"] = 2.0
    else:
        result.update(meteringShading=True, meteringScale=1.015)
    if sensor in (MAIN, WIDE):
        result["program"]["handheld"] = [30000, 128.0]
    if sensor == MACRO:
        # used as a magnifier: always 30 pictures per second
        preview = result["program"]["preview"]
        result["program"]["preview"] = [x for x in preview if x[0] < 33333] + [[33333, max(x[1] for x in preview)]]
    return result


# ----------------------------------------------------------------------------------------------------------------------
# Shading of the lens
# ----------------------------------------------------------------------------------------------------------------------


def spline(places, values, wanted):
    """Natural cubic spline through the values"""
    count = len(places)
    width = [b - a for a, b in zip(places, places[1:])]
    rise = [(b - a) / w for a, b, w in zip(values, values[1:], width)]
    # second derivatives, from equations with three unknowns each
    factor, right = [0.0] * count, [0.0] * count
    for i in range(1, count - 1):
        pivot = 2 * (width[i - 1] + width[i]) - width[i - 1] * factor[i - 1]
        factor[i] = width[i] / pivot
        right[i] = (6 * (rise[i] - rise[i - 1]) - width[i - 1] * right[i - 1]) / pivot
    bend = [0.0] * count
    for i in range(count - 2, 0, -1):
        bend[i] = right[i] - factor[i] * bend[i + 1]
    result = []
    for x in wanted:
        x = min(max(x, places[0]), places[-1])
        i = max(i for i in range(count - 1) if i == 0 or places[i] <= x)
        w = width[i]
        t = (x - places[i]) / w
        result.append(values[i] + t * (w * rise[i] - w * w * (2 * bend[i] + bend[i + 1]) / 6
                                       + t * (w * w * bend[i] / 2 + t * w * w * (bend[i + 1] - bend[i]) / 6)))
    return result


def shading(files, sensor):
    """The table of the manufacturer for a typical module, at the corners of 16 x 16 blocks"""
    camera = CAMERAS[sensor]
    result = dict(enable=True, strength=0.4)
    if camera["shading"] is None:
        result.update({name: [1.0] * 289 for name in ("r", "gr", "gb", "b")})
        return result
    data, place = files.library(sensor), camera["shading"]
    grid, _, last = struct.unpack_from("<3I", data, place + 16)
    columns, rows = (grid >> 28) + 2, (grid >> 12 & 15) + 2
    expect(columns == rows == 15, "size of the shading table")

    def knots(count, step, rest):
        end = step * (count - 2) + rest
        return end, [i * step / end for i in range(count - 1)] + [1.0]

    width, across = knots(columns, grid >> 16 & 4095, last >> 16)
    height, down = knots(rows, grid & 4095, last & 65535)
    expect((2 * width, 2 * height) == camera["size"], "size of the picture for the shading")
    corners = [[2 * (size // 32) * i / size for i in range(16)] + [1.0] for size in camera["size"]]
    gains = struct.unpack_from("<%dH" % (4 * columns * rows), data, place + 32)
    for name, channel in camera["channels"].items():
        table = [[x / 8192 for x in gains[4 * columns * row + channel :: 4][:columns]] for row in range(rows)]
        table = [spline(across, line, corners[0]) for line in table]
        table = [spline(down, line, corners[1]) for line in zip(*table)]
        result[name] = [round(x, 4) for line in zip(*table) for x in line]
    return result


# ----------------------------------------------------------------------------------------------------------------------
# Sharpness and noise
# ----------------------------------------------------------------------------------------------------------------------


def iso_steps(files, sensor):
    steps = struct.unpack_from("<20h", files.library(sensor), CAMERAS[sensor]["iso"])
    expect(set(ISO) <= set(steps) and list(steps) == sorted(steps), "steps of the ISO")
    return steps


def sharpness(words):
    result = fields(SHARPEN, words)
    # The end of the gain curve, from the last inner point and the slope behind it in 1/16
    slope = signed(words[11], 8)
    rise = slope * (255 - result["gain_curve_x"][3])
    rise = (rise + 8) // 16 if slope >= 0 else -((8 - rise) // 16)
    result["gain_curve_y_end"] = math.trunc(result["gain_curve_y"][3] + rise + 0.5)
    points = result["gain_curve_x"] + [255]
    return result if all(a < b for a, b in zip(points, points[1:])) else None


def denoise2(files, sensor, number):
    result = fields(DENOISE2, files.words(sensor, "NBC2_ANR2", number))
    # The processor stops with the other scales
    if result["scale_mode"] < 2:
        result = fields(DENOISE2, files.words(MAIN, "NBC2_ANR2", DENOISE2_USUAL))
    return result


def noise(files, sensor):
    camera, steps = CAMERAS[sensor], iso_steps(files, sensor)

    def points(use):
        result = []
        for iso in ISO:
            step, point = steps.index(iso), dict(iso=iso)
            if use in camera["sharpen"]:
                sharpen = sharpness(files.words(sensor, "EE", camera["sharpen"][use] + step))
                if sharpen:
                    point["ee"] = sharpen
            number = camera["denoise"][use] + step
            denoise = fields(DENOISE, files.words(sensor, "NBC_ANR", number))
            if denoise["luma_enable"] or denoise["chroma_enable"]:
                point["ycnr"] = denoise
            point["demosaic"] = fields(DEMOSAIC, files.words(sensor, "UDM", camera["demosaic"][use] + step))
            point["nbc2"] = denoise2(files, sensor, number)
            result.append(point)
        return result

    raw = fields(RAW_NOISE, files.words(MAIN, "RNR", 0))
    raw.update(RAW_NOISE_REST)
    result = dict(isoPerGain=100.0, hysteresis=0.25, radial=RADIAL, rnr=raw, points=points("preview"),
                  video=dict(points=points("video")), still=dict(points=points("still")),
                  multiFrameInput=dict(points=points("burst")))
    if sensor == MAIN:
        result["referenceWidth"] = 1440
    return result


def noise_over_time(files, sensor):
    steps = iso_steps(files, sensor)

    def points(use, first):
        result = []
        for i, iso in enumerate(steps):
            words = files.words(sensor, "NR3D", first + i)
            point = dict(iso=iso, radial_link=0 if words[0] >> 20 & 1 else 1)
            point.update(fields(TEMPORAL, words))
            if sensor == MAIN:
                # less smear behind slow movement
                point["motion_curve"] = [0] * 4 + curve[4:]
            if use == "preview" and sensor != MACRO:
                for start, values in CALM.items():
                    if iso >= start:
                        point.update(values)
            result.append(point)
        return dict(points=result)

    uses = CAMERAS[sensor]["temporal"]
    curve = fields(TEMPORAL, files.words(sensor, "NR3D", uses["preview"]))["motion_curve"]
    result = dict(isoPerGain=100.0, sceneStops=1.0,
                  restart=dict(exposureStops=0.5, colourGain=0.1, lensSteps=1, frames=3))
    result.update({use: points(use, first) for use, first in uses.items()})
    return result


def burst(files, sensor):
    camera, steps = CAMERAS[sensor], iso_steps(files, sensor)
    words = files.words(sensor, "MFNR", camera["burst"])
    frames = [list(x) for x in zip(words[10:15], words[15:20])]
    expect(frames == sorted(frames) and all(1 < n < 10 for _, n in frames), "number of pictures of a burst")
    return dict(
        minIso=200,
        frames=frames,
        blend=dict(points=[dict(iso=iso, words=list(files.words(sensor, "MFB", camera["merge"] + i)[:13]))
                           for i, iso in enumerate(steps)]),
        mix=dict(points=[dict(iso=iso, **fields(BLEND, files.words(sensor, "MIXER3", camera["blend"] + i)))
                         for i, iso in enumerate(steps)]))


# ----------------------------------------------------------------------------------------------------------------------
# Output
# ----------------------------------------------------------------------------------------------------------------------


def model(files, sensor):
    result = dict(
        BlackLevel=dict(blackLevel=4096),
        Awb=white_balance(files, sensor),
        Ccm=colour_matrix(files, sensor),
        Adjust=saturation(files, sensor),
        Agc=exposure(files, sensor))
    if sensor == MAIN:
        result["Af"] = FOCUS
    result.update(
        ToneCurve=tone_curve(files, sensor),
        LensShadingCorrection=shading(files, sensor),
        NoiseReduction=noise(files, sensor),
        TemporalNoiseReduction=noise_over_time(files, sensor),
        MultiFrame=burst(files, sensor))
    return result


def flat(value):
    return not isinstance(value, dict) and (not isinstance(value, list) or all(flat(x) for x in value))


def inline(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, list):
        return "[" + ", ".join([inline(x) for x in value]) + "]"
    return str(value)


def lines(value, indent, out):
    """YAML with lists of numbers in one line"""
    space = "  " * indent
    if isinstance(value, dict):
        for key, x in value.items():
            if flat(x):
                out.append("%s%s: %s\n" % (space, key, inline(x)))
            else:
                out.append("%s%s:\n" % (space, key))
                lines(x, indent + 1, out)
    else:
        for x in value:
            start = len(out)
            lines(x, indent + 1, out)
            out[start] = space + "- " + out[start][len(space) + 2 :]


def tuning(files, sensor):
    out = ["# camera-tuning: export %d\n%%YAML 1.1\n---\nversion: 1\n" % EXPORT]
    lines(dict(statistics=dict(intervalSettled=8)), 0, out)
    out.append("algorithms:\n")
    lines([{name: values} for name, values in model(files, sensor).items()], 1, out)
    return "".join(out) + "...\n"


def calibration(files):
    """What is computed on the phone from the memory of each camera module needs these values"""
    result = {}
    for sensor, camera in CAMERAS.items():
        result[sensor] = dict(light_gains=[[x, list(gains)] for x, (gains, _) in matrices(files, sensor).items()])
        if camera["shading"] is not None:
            result[sensor].update(shading_size=camera["size"], shading_native=camera["native"])
    return json.dumps(dict(format=2, sensors=result), indent=1, sort_keys=True) + "\n"


def replace(path, content):
    """Returns whether something has been written"""
    try:
        with open(path, encoding="utf-8") as f:
            if f.read() == content:
                return False
    except (OSError, UnicodeDecodeError):
        pass
    folder, name = os.path.split(path)
    os.makedirs(folder or ".", exist_ok=True)
    temporary = os.path.join(folder, ".%s.new" % name)
    try:
        with open(temporary, "w", encoding="utf-8") as f:
            f.write(content)
            f.flush()
            os.fchmod(f.fileno(), 0o644)
            os.fsync(f.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
        raise
    return True


def main(args):
    if len(args) != 2 or args[0].startswith("-"):
        print(__doc__, file=sys.stderr)
        return 2
    if not os.path.isdir(args[0]):
        print("no folder: " + args[0], file=sys.stderr)
        return 2
    files, failed = Files(args[0]), 0
    outputs = {sensor + ".yaml": lambda sensor=sensor: tuning(files, sensor) for sensor in CAMERAS}
    outputs["reference.json"] = lambda: calibration(files)
    for name, make in outputs.items():
        output = os.path.join(args[1], name)
        try:
            try:
                content = make()
            except (Unusable, OSError, MemoryError):
                raise
            except Exception as e:
                raise Unusable("unexpected content: %r" % e) from e
            print("%s %s" % (output, "written" if replace(output, content) else "is up to date"))
        except (Unusable, OSError, MemoryError) as e:
            print("%s not written: %s" % (output, e), file=sys.stderr)
            failed = 1
    return failed


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
