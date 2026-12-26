"""Offline mirror of the periodic feedforward in the low-speed, full-gain range."""
import hashlib
import math
import re

import numpy as np


CPR = 16384
LEAD_S = 130e-6 + 1 / (math.tau * 800)
DAMPING_GAIN = 1.06
PROFILE = ("extra_lead_s", "phase_lead_counts", "sixth_a_per_rev_s")


def validate_table(table, poles=11):
    values = np.asarray(table, dtype=float)
    if (values.shape != (64,) or not np.isfinite(values).all() or abs(values.mean()) > 64 or
            not 1 <= poles <= 32 or abs(values).max() * poles > 64 * CPR / math.tau or
            abs(values - np.roll(values, 1)).max() > 256 * 64 // 5):
        raise ValueError("Invalid encoder table")
    return values


def map_info(path):
    data = path.read_bytes()
    source = data.decode("utf8")
    meta = {}
    for key in ("gain", "direction", "reference_offset", "pole_pairs", *PROFILE):
        match = re.search(rf"\b{key} = ([-.\d]+)", source)
        if not match and key not in PROFILE:
            raise ValueError(f"Map is missing {key}")
        meta[key] = float(match[1]) if match else 0.
    table = re.search(r"current_100ua\{\{(.*?)\}\};", source, re.S)
    codes = [int(x) for x in re.findall(r"-?\d+", table[1])] if table else []
    if (len(codes) != 1024 or not 0 < meta["gain"] <= 1 or meta["direction"] not in (-1, 1) or
            not 1 <= meta["pole_pairs"] <= 32 or not all(-32768 <= x <= 32767 for x in codes)):
        raise ValueError("Expected a 1024-element int16 map with positive gain")
    meta["sha256"] = hashlib.sha256(data).hexdigest()
    meta["sha256_lf"] = hashlib.sha256(data.replace(b"\r\n", b"\n")).hexdigest()
    return meta, np.asarray(codes, dtype=float) * (1e-4 * meta["gain"])


def quantize(requested, scale, limit):
    """Bound the peak and exclude any DC component, including rounding error."""
    if not np.isfinite(requested).all() or not 0 < limit < 32768 or not 0 < scale <= 1.e-4:
        raise ValueError("Invalid table or quantizer bounds")
    units = requested / scale
    left, right = min(units), max(units)
    for _ in range(48):
        shift = (left + right) / 2
        precise = np.clip(units-shift, -limit, limit)
        if precise.mean() > 0:
            left = shift
        else:
            right = shift
    codes = np.rint(precise).astype(int)
    bias = int(codes.sum())
    if bias:
        sign = np.sign(bias)
        free = np.flatnonzero(codes*sign > -limit)
        order = np.argsort(((precise-codes)*sign)[free], kind="stable")
        codes[free[order[:abs(bias)]]] -= sign
    if codes.sum() or np.max(abs(codes)) > limit:
        raise ValueError("Cannot quantize a bounded zero-mean correction")
    return codes


def profile_lines(profile):
    return [f"inline constexpr float {key} = {profile.get(key, 0.):.9f}F;" for key in PROFILE]


def predict(table, model, profile):
    """Both the signed SSI phase and speed are expressed in output turns."""
    p, v = model["position"], model["velocity"]
    extra, counts, sixth = (profile.get(key, 0.) for key in PROFILE)
    if extra or counts or sixth:
        if not model["modern"] or np.max(abs(v)) >= 2/3:
            raise ValueError("Variable feedforward requires raw low-speed data in the flat schedule")
    phase = (p + v * (model["lead_s"] + extra) + np.clip(10*v, -1, 1) * (counts / CPR)) % 1
    gain = model["gain"]
    applied = gain * np.interp(phase * len(table), np.arange(len(table)), table, period=len(table))
    if sixth:
        # Only the sixth electrical order follows the corrected rotor angle.
        # The periodic current table continues to follow uncorrected SSI.
        if model["sixth_cosine"] is None:
            raise ValueError("Sixth-order replay needs the encoder table used by the drive")
        applied += sixth * np.clip(v, -.6, .6) * model["sixth_cosine"]
        peak = gain * np.max(abs(table))
        applied = np.clip(applied, -peak, peak)
    return phase, applied


def sixth_cosine(codes, v, state, correction):
    poles = state["pole_pairs"]
    q6 = validate_table(correction, poles)
    error = np.interp(codes / 256, np.arange(64), q6, period=64) / 64
    p = (codes + error) * (state["direction"] / CPR)
    return np.cos(6 * ((p + 31e-6 * v) * math.tau * poles - state["offset"]))
