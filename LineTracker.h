#pragma once
#include "Sensors.h"

namespace rover {
enum class Phase { Manual, Waiting, Departing, Tracking, Finished, Lost, ExitFault, TimeFault,
                   ScanFault, SensorFault, Ambiguous, NoStart };
inline const char* label(Phase s) {
    switch (s) {
        case Phase::Manual:    return "MANUAL";
        case Phase::Waiting:   return "CHECKING START";
        case Phase::Departing: return "LEAVING START T";
        case Phase::Tracking:  return "FOLLOWING";
        case Phase::Finished:  return "FINISHED";
        case Phase::Lost:      return "STOP - LINE LOST";
        case Phase::ExitFault: return "STOP - START NOT CLEARED";
        case Phase::TimeFault: return "STOP - RUN TIME LIMIT";
        case Phase::SensorFault: return "STOP - ADC READ ERROR";
        case Phase::Ambiguous: return "STOP - CHECK STRIPE / SENSOR ORDER";
        case Phase::ScanFault: return "STOP - SCAN GAP";
        case Phase::NoStart:   return "STOP - NO STABLE START";
    }
    return "STOP";
}
struct Stable {
    bool active = false;
    uint32_t since = 0;
    bool held(bool condition, uint32_t now, uint32_t duration) {
        if (!condition) { active = false; return false; }
        if (!active) { active = true; since = now; }
        return now - since >= duration;
    }
};
// Straight-line, small-angle model for a TRAILING sensor.
// Right is positive. x is the chassis center's lateral displacement, psi
// the nose heading relative to the line, L the rear offset and s half-span.
// The observed error y = -x/s + q, where q = L*psi/s. A right turn can
// initially make y MORE positive as the tail swings left. Use heading
// feedback to unwind the turn before the rear of the car reaches the line.
//
// In distance units dD=v*dt/L, dq=G*u*dD, dy=dq-q*dD, u=(L-R)/(L+R).
// A reduced-order observer estimates q from previous drive and the innovation
// in y. This is dead reckoning corrected by the stripe, not measured odometry.
struct RearSteering {
    bool primed=false;
    float bias=0, q=0, previous=0, meanDuty=0, turn=0;
    void reset() { *this=RearSteering(); }
    Wheels follow(float y,float dt,float limit) {
        const float L=cfg::REAR_OFFSET_MM;
        const float G=4*L*L*cfg::TURN_EFFICIENCY/(cfg::BAR_SPAN_MM*cfg::TRACK_MM);
        if (primed) {
            const float speed=cfg::CRUISE_MM_S*meanDuty/(cfg::AUTO_MAX_PERCENT*0.01f);
            const float dD=bound(dt*speed/L,0,0.25f);
            // Bounded leaky integral per unit of estimated travel, for persistent
            // motor imbalance. Do not wind up at steering saturation.
            if ((turn+cfg::AUTO_TRIM)*y<=0 || fabsf(turn+cfg::AUTO_TRIM)<cfg::MAX_AUTO_TURN-1e-5f)
                bias=bound(bias+(cfg::BIAS_GAIN*y-0.2f*bias)*dD,-0.55f,0.55f);
            const float dq=G*turn*dD;
            const float residual=(y-previous)-(dq-q*dD);
            q=bound(q+dq-cfg::OBSERVER_GAIN*residual,-1.5f,1.5f);
        }
        previous=y;
        primed=true;
        const float u=(bias+cfg::POSITION_GAIN*y-cfg::HEADING_GAIN*q)/G;
        const float command=bound(u+cfg::AUTO_TRIM,-cfg::MAX_AUTO_TURN,cfg::MAX_AUTO_TURN);
        turn=command-cfg::AUTO_TRIM; // trim compensates the nominal straight bias
        const Wheels w=mix(1,cfg::REVERSE_AUTO_STEERING ? -command : command,limit);
        meanDuty=0.5f*(w.left+w.right);
        return w;
    }
};

struct LineTracker {
    Phase phase = Phase::Manual;
    Stable startBar, clearPath, missing;
    RearSteering steering;
    uint32_t startTime = 0, lastScan = 0;
    int fullScans = 0;
    bool recentStripe = false, sawSplit = false;
    void off() { *this = LineTracker(); }
    void arm(uint32_t now) {
        off();
        phase = Phase::Waiting;
        startTime = lastScan = now;
    }
    bool running() const { return phase == Phase::Departing || phase == Phase::Tracking; }
    Wheels halt(Phase reason) { phase = reason; return {0, 0}; }
    Wheels recover(const Frame& f,float limit,uint32_t now) {
        // No blind pivot with the sensors behind the axles. A wide patch
        // and a gap share a deadline, even if their masks alternate.
        steering.reset();
        if (!missing.active) sawSplit=false;
        sawSplit |= f.mask!=0;
        if (missing.held(true,now,cfg::LOST_MS))
            return halt(sawSplit ? Phase::Ambiguous : Phase::Lost);
        if (!recentStripe || phase!=Phase::Tracking) return {0,0};
        const uint32_t age=now-missing.since;
        const bool wide=f.count>=5 && f.count<=7 && f.contiguous();
        if (f.mask==0xff || age >= (wide ? cfg::WIDE_MS : cfg::GAP_HOLD_MS)) {
            recentStripe=false;
            return {0,0};
        }
        const float slow=fminf(limit,0.01f*(wide ? cfg::WIDE_PERCENT : cfg::GAP_PERCENT));
        return {slow,slow};
    }

    Wheels step(const Frame& f, float requested, uint32_t now) {
        const uint32_t gap = now - lastScan;
        lastScan = now;
        const float dt = 0.001f * float(gap ? gap : cfg::SCAN_MS);
        const float limit = fminf(requested, cfg::AUTO_MAX_PERCENT * 0.01f);
        const float rollout = fminf(limit, cfg::EXIT_PERCENT * 0.01f);
        const bool stripe = !f.fullBar && f.narrow();
        if (phase == Phase::Waiting) {
            if (now - startTime >= cfg::ACQUIRE_MS) return halt(Phase::NoStart);
            if (gap > cfg::MAX_SCAN_GAP_MS) startBar.active = clearPath.active = false;
            const bool centered = stripe && (f.mask & 0x18) && fabsf(f.error) <= 0.45f;
            const bool onStripe = clearPath.held(centered,now,cfg::START_CONFIRM_MS);
            const bool onT = startBar.held(cfg::ALLOW_START_T && f.fullBar,now,cfg::START_CONFIRM_MS);
            if (!onStripe && !onT) return {0,0};
            phase = onT ? Phase::Departing : Phase::Tracking;
            startTime = now;
            clearPath.active = false;
            return onT ? Wheels{rollout,rollout} : steering.follow(f.error,dt,limit);
        }
        if (!running()) return {0,0};
        if (gap > cfg::MAX_SCAN_GAP_MS) return halt(Phase::ScanFault);
        if (now - startTime >= cfg::RUN_TIMEOUT_MS) return halt(Phase::TimeFault);

        if (phase == Phase::Departing) {
            if (now - startTime >= cfg::EXIT_TIMEOUT_MS) return halt(Phase::ExitFault);
            if (clearPath.held(stripe,now,cfg::CLEAR_MS)) {
                phase = Phase::Tracking;
            } else if (f.fullBar || (f.count > 4 && f.contiguous())) {
                missing.active = recentStripe = false;
                steering.reset();
                return {rollout,rollout};
            }
        }
        if (phase == Phase::Tracking && f.fullBar) {
            // Stop immediately. Only consecutive true 8/8 frames latch FINISHED.
            steering.reset();
            missing.active = recentStripe = false;
            if (++fullScans >= cfg::FINISH_SCANS) return halt(Phase::Finished);
            return {0,0};
        }
        fullScans = 0;
        if (!stripe) return recover(f,limit,now);
        if (missing.active && now-missing.since>=cfg::LOST_MS)
            return halt(sawSplit ? Phase::Ambiguous : Phase::Lost);
        missing.active = false;
        recentStripe = true;
        return steering.follow(f.error,dt,phase==Phase::Departing ? rollout : limit);
    }
};
} // namespace rover
