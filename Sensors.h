#pragma once
#include <algorithm>
#include "Motion.h"
#include "RearBar.h"

namespace rover {
inline int magnitude(int x) { return x < 0 ? -x : x; }

// Versioned NVS record. Keep pin order in the record so a wiring edit
// cannot silently reuse the wrong channel's floor / line references.
struct Calibration {
    uint32_t version = 0x524F5602u;
    uint8_t pins[8] = {};
    uint16_t floor[8] = {}, line[8] = {}, floorWidth[8] = {}, lineWidth[8] = {};
    uint8_t unstable = 0;
    Calibration() {
        for (int i = 0; i < 8; ++i) pins[i] = cfg::SENSOR_PIN[i];
    }
    int span(int i) const { return magnitude(int(line[i])-int(floor[i])); }
    // Only called with a valid calibration, so the denominator is nonzero.
    float strength(int i, uint16_t raw) const {
        return bound((int(raw)-int(floor[i]))/float(int(line[i])-int(floor[i])),0,1);
    }
    int spread(int i) const { return std::max(floorWidth[i], lineWidth[i]); }
    const char* fault(int i) const {
        if (pins[i] != cfg::SENSOR_PIN[i]) return "PIN-ORDER";
        if (floor[i] > 4095 || line[i] > 4095 || spread(i) > 4095) return "RANGE";
        if (unstable & (0x80 >> i)) return "SWEEP";
        if (span(i) < cfg::MIN_ADC_SPAN) return "LOW";
        if (span(i) < cfg::MIN_NOISE_RATIO * spread(i)) return "NOISY";
        return nullptr;
    }
    int badChannel() const {
        for (int i = 0; i < 8; ++i) if (fault(i)) return i;
        return -1;
    }
    bool valid() const { return version == 0x524F5602u && badChannel() < 0; }
    bool nearRail(int i) const {
        return floor[i] <= 12 || floor[i] >= 4083 || line[i] <= 12 || line[i] >= 4083;
    }
};

struct Band { uint16_t median, width; };
inline Band summarize(uint16_t* a, int n) {
    std::sort(a, a+n);
    // Central 80% width measures noise and movement without depending on single spikes.
    return {uint16_t((int(a[(n-1)/2]) + int(a[n/2]) + 1)/2),
            uint16_t(a[(9*n)/10] - a[n/10])};
}

// Accumulate time windows instead of trusting a min/max spike as the tape.
// Each channel must see a repeatable, stable response away from its floor.
struct Calibrator {
    uint16_t data[8][cfg::CAL_SAMPLES] = {};
    Band windows[8][cfg::SWEEP_WINDOWS] = {};
    int used = 0, blocks = 0;
    void reset() { used = blocks = 0; }
    bool add(const uint16_t raw[8], Calibration& c, bool floor, bool sweep) {
        for (int i=0; i<8; ++i) data[i][used] = raw[i];
        if (++used < (sweep ? cfg::SWEEP_WINDOW : cfg::CAL_SAMPLES)) return false;
        for (int i=0; i<8; ++i) {
            const Band b = summarize(data[i],used);
            if (sweep) windows[i][blocks] = b;
            else if (floor) { c.floor[i] = b.median; c.floorWidth[i] = b.width; }
            else { c.line[i] = b.median; c.lineWidth[i] = b.width; }
        }
        used = 0;
        if (!sweep) return true;
        if (++blocks < cfg::SWEEP_WINDOWS) return false;
        for (int i=0; i<8; ++i) estimateTape(c,i);
        return true;
    }
    void estimateTape(Calibration& c, int i) {
        Band* a = windows[i];
        const int base = c.floor[i];
        int n = 0;
        for (int k=0; k<blocks; ++k) {
            const int delta = magnitude(int(a[k].median) - base);
            if (delta >= cfg::MIN_ADC_SPAN &&
                delta >= cfg::MIN_NOISE_RATIO * int(a[k].width)) a[n++] = a[k];
        }
        if (n < 3) {
            c.line[i] = base;
            c.unstable |= (0x80 >> i);
            return;
        }
        std::sort(a,a+n,[](const Band& x,const Band& y){ return x.median < y.median; });
        // Third most extreme stable window on each side. One or two bright
        // glitches cannot become an endpoint. Reject substantial two-sided drift.
        const int dark = std::max(0,base-int(a[2].median));
        const int light = std::max(0,int(a[n-3].median)-base);
        const int index = light > dark ? n-3 : 2;
        const Band b = a[index];
        c.line[i]=b.median;
        c.lineWidth[i]=b.width;
        const int span = c.span(i);
        int agreeing=0;
        for(int k=0;k<n;++k)
            if (magnitude(int(a[k].median) - int(b.median)) <= span/5) ++agreeing;
        if (agreeing < 3 || std::min(dark,light) > span/2) c.unstable |= (0x80 >> i);
    }
};

struct Frame {
    uint8_t mask = 0, count = 0;
    bool fullBar = false;  // strict raw consensus, independent of hysteresis memory
    float strength[8] = {};
    float error = 0;
    bool contiguous() const {
        unsigned m = mask;
        if (!m) return false;
        while (!(m & 1)) m >>= 1;
        return (m & (m+1)) == 0;
    }
    bool narrow() const { return count <= 4 && contiguous(); }
};

struct SensorFilter {
    float smooth[8] = {};
    bool primed = false;
    uint8_t previousStrong = 0, previousPair = 0;
    void reset() { primed = false; }
    Frame read(const Calibration& c, const uint16_t raw[8], uint8_t prevMask, uint32_t dt, const BarMap* order=nullptr) {
        Frame f;
        if (!c.valid()) { reset(); return f; }
        const float ms = float(dt ? dt : cfg::SCAN_MS);
        const bool fresh = !primed || dt > cfg::MAX_SCAN_GAP_MS;
        uint8_t strong = 0;
        const float alpha = fresh ? 1.0f :
                            ms / (ms + cfg::SENSOR_TAU_MS);
        float moment = 0, sum = 0;
        f.fullBar = true;
        for (int i=0;i<8;++i) {
            const uint8_t bit = 0x80 >> i;
            const int ch=order ? order->channel[i] : i;
            const float s=c.strength(ch,raw[ch]);
            if (s < cfg::BAR_LEVEL) f.fullBar = false;
            smooth[i] += alpha * (s - smooth[i]);
            f.strength[i] = smooth[i];
            if (s >= cfg::ON_LEVEL) strong |= bit;
            // A single spike on a mildly reflective patch can cross the IIR
            // threshold. Require two strong readings to add a new channel.
            const bool held = !fresh && (prevMask & bit);
            const bool turnOn = (strong & bit) && (fresh || (previousStrong & bit));
            if (held ? smooth[i] >= cfg::OFF_LEVEL : (turnOn && smooth[i] >= cfg::ON_LEVEL)) {
                f.mask |= bit; ++f.count;
            }
        }
        previousStrong = strong;
        primed = true;
        // Between two elements a narrow stripe can split its response 50/50.
        // Allow exactly one adjacent pair with a clean background. This never
        // contributes to the separate raw eight-channel T decision.
        uint8_t weakPair = 0;
        if (!f.mask) {
            uint8_t pair = 0;
            int parts = 0;
            bool clean = true;
            for (int i=0; i<8; ++i) {
                if (smooth[i] >= cfg::PAIR_MIN) { pair |= 0x80 >> i; ++parts; }
                else if (smooth[i] > cfg::PAIR_BACKGROUND_MAX) clean = false;
            }
            if (clean && parts == 2 && (pair & (pair >> 1))) {
                weakPair = pair;
                if (!fresh && weakPair == previousPair) {
                    f.mask = pair;
                    f.count = 2;
                }
            }
        }
        previousPair = weakPair;
        // Only include the active region and adjacent shoulders. Distant
        // sub-threshold reflections cannot pull the centroid off the stripe.
        const uint8_t support = uint8_t(f.mask | (f.mask<<1) | (f.mask>>1));
        for (int i=0;i<8;++i) if (support & (0x80>>i)) {
            const int ch=order ? order->channel[i] : i;
            const float noise = float(c.floorWidth[ch]) / c.span(ch);
            const float cutoff = fmaxf(cfg::STRIPE_CUTOFF,noise);
            const float weight = fmaxf(0, (smooth[i]-cutoff)/(1-cutoff));
            moment += weight * (i*3000.0f);
            sum += weight;
        }
        if (sum > 0) f.error = bound((moment/sum-10500.0f)/10500.0f,-1,1);
        return f;
    }
};
// Instantaneous decode for bench checks and unit tests.
inline Frame decode(const Calibration& c,const uint16_t raw[8],uint8_t prevMask) {
    SensorFilter f;
    // Supply the requested hysteresis history, with no temporal smoothing.
    if (c.valid()) {
        for(int i=0;i<8;++i)
            f.smooth[i]=bound((int(raw[i])-int(c.floor[i])) / float(int(c.line[i])-int(c.floor[i])),0,1);
        f.primed=true;
        f.previousStrong=0xff;
    }
    return f.read(c,raw,prevMask,cfg::SCAN_MS);
}
} // namespace rover
