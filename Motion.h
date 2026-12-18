#pragma once
#include <math.h>
#include "Config.h"

namespace rover {
inline float bound(float value, float lo, float hi) {
    return value < lo ? lo : (value > hi ? hi : value);
}
struct Wheels { float left, right; };  // signed duty fractions
struct Input {
    int rx = 0, ry = 0, ly = 0, rt = 0, lt = 0;
    bool pair = false, single = false, stop = false;
    bool rearButton = false, orderButton = false, dpadHeld = false;
    bool invert = false, line = false, background = false, stripe = false, sweep = false;
};
inline float stick(int raw, float curve = 1.0f) {
    const float x = bound(fabsf(float(raw)) / 511.0f, 0, 1);
    const float z = cfg::STICK_DEADZONE;
    if (x <= z) return 0;
    return copysignf(powf((x - z) / (1 - z), curve), float(raw));
}
inline float trigger(int raw, float curve) {
    const float z = cfg::TRIGGER_DEADZONE;
    return powf(bound((raw / 1023.0f - z) / (1 - z), 0, 1), curve);
}
inline float speedLimit(const Input& p) {
    const float lt = trigger(p.lt, cfg::LT_CURVE);
    const float rt = trigger(p.rt, cfg::RT_CURVE);
    // LT has priority so the driver can always reduce speed.
    if (lt > 0) return 0.01f * (cfg::BASE_PERCENT - lt * (cfg::BASE_PERCENT - cfg::LT_MIN_PERCENT));
    return 0.01f * (cfg::BASE_PERCENT + rt * (cfg::RT_MAX_PERCENT - cfg::BASE_PERCENT));
}
inline bool driveCentered(const Input& p) { return !stick(p.rx) && !stick(p.ry); }
inline bool neutral(const Input& p) {
    return driveCentered(p) && !stick(p.ly) && !trigger(p.lt, 1) && !trigger(p.rt, 1)
        && !p.stop && !p.rearButton && !p.orderButton && !p.dpadHeld && !p.invert && !p.line && !p.background && !p.stripe && !p.sweep && !p.pair && !p.single;
}
inline Wheels mix(float forward, float turn, float limit) {
    const float a = forward + turn, b = forward - turn;
    const float scale = bound(limit, 0, 1) / fmaxf(1, fmaxf(fabsf(a), fabsf(b)));
    return {a * scale, b * scale};
}
inline Wheels manual(const Input& p, bool inverted, bool rearFirst = false) {
    float v = -stick(p.ry, cfg::DRIVE_CURVE);
    float yaw = cfg::TURN_GAIN * stick(p.rx, cfg::TURN_CURVE);
    if (cfg::REVERSE_STICK_X) yaw = -yaw;
    // Facing the opposite end swaps wheel roles and reverses their signs.
    // Equivalent to (L,R) -> (-R,-L): reverse travel, keep the same yaw.
    if (rearFirst || inverted) v = -v;
    if (inverted && !rearFirst && cfg::INVERT_TURN_TOO) yaw = -yaw;
    return mix(v, yaw, speedLimit(p));
}

// Per-wheel dead time. A brief zero command cannot bypass the reversal pause.
struct ReversalGuard {
    int lastSign = 0;
    uint32_t zeroSince = 0;
    bool stopped = true;
    float apply(float request, uint32_t now) {
        int sign = (request > 0) - (request < 0);
        if (sign != lastSign && !stopped) { zeroSince = now; stopped = true; }
        if (!sign) return 0;
        if (lastSign && sign != lastSign && now - zeroSince < cfg::REVERSE_PAUSE_MS)
            return 0;
        lastSign = sign;
        stopped = false;
        return request;
    }
};
inline float approach(float x, float target, float step) {
    return x + bound(target - x, -step, step);
}
struct Servos {
    float a = cfg::PAIR_HOME, single = cfg::SINGLE_HOME, arm = cfg::ARM_START;
    bool pairActive = false, singleActive = false;

    void buttons(const Input& p, const Input& prev) {
        if (!cfg::PAIR_TOGGLE) pairActive = p.pair;
        else if (p.pair && !prev.pair) pairActive = !pairActive;
        if (!cfg::SINGLE_TOGGLE) singleActive = p.single;
        else if (p.single && !prev.single) singleActive = !singleActive;
    }
    void tick(const Input& p, float dt) {
        const float step = cfg::SMALL_DEG_PER_SEC * dt;
        a = approach(a, pairActive ? cfg::PAIR_ACTIVE : cfg::PAIR_HOME, step);
        single = approach(single, singleActive ? cfg::SINGLE_ACTIVE : cfg::SINGLE_HOME, step);
        const float rate = (cfg::ARM_REVERSED ? 1 : -1) * stick(p.ly) * cfg::ARM_DEG_PER_SEC;
        arm = bound(arm + rate * dt, cfg::ARM_MIN, cfg::ARM_MAX);
    }
    float angle(int i) const {
        return i == 0 ? a : (i == 1 ? 180.0f - a : (i == 2 ? single : arm));
    }
    int pulse(int i) const {
        const float fraction = bound(angle(i), 0, 180) / 180.0f;
        return int(lroundf(cfg::PULSE_0_US[i] + fraction * (cfg::PULSE_180_US[i] - cfg::PULSE_0_US[i])));
    }
};
} // namespace rover
