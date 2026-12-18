#pragma once
#include "LineTracker.h"

namespace rover {
enum class Capture { Idle, Floor, WaitForLine, Line, Sweep, Verify, Order };
enum class Event { None, Ready, Stop, Stale, Invert, RearFirst, NeedCenter, NeedCal, Arm,
                   StartOrder, SweepOrder, OrderSaved, OrderFailed,
                   StartFloor, PlaceOnLine, StartLine, StartSweep, StartCheck, EndCheck, BadContrast, Save, ReadError };

// Both the USB monitor and the Xbox buttons use the same calibration state.
struct Rover {
    Input pad;
    Servos servos;
    LineTracker tracker;
    Calibration cal, candidate;
    Calibrator sampler;
    BarMap order;
    OrderLearner learner;
    SensorFilter filter;
    Frame frame;
    Capture capture = Capture::Idle;
    Wheels wheels = {0,0};
    bool enabled = false, inverted = false, rearFirst = false;
    bool supervised = false; // set only by the verified Bluetooth link monitor
    uint32_t lastReport = 0, lastRequest = 0;
    uint8_t adcFaults = 0;
    uint16_t masks[256] = {};
    uint16_t bars = 0, stripes = 0;
    float errorSum = 0, errorSq = 0;
    Event check(const uint16_t raw[8]) {
        ++masks[frame.mask];
        if (frame.fullBar) ++bars;
        if (frame.narrow() && !frame.fullBar) {
            ++stripes;
            errorSum += frame.error;
            errorSq += frame.error * frame.error;
        }
        // Reuse the stationary sample buffer without editing the live calibration.
        if (!sampler.add(raw,candidate,true,false)) return Event::None;
        disarm();
        return Event::EndCheck;
    }
    void disarm() {
        wheels = {0,0};
        enabled = false;
        pad = Input();
        tracker.off();
        capture = Capture::Idle;
    }
    void disconnect() { disarm(); supervised = inverted = rearFirst = false; }
    bool needsReports() const {
        if (!enabled || capture != Capture::Idle || supervised) return false;
        // While parked in manual with every control released, no old command
        // can move the rover. Do not poll a sleeping pad or lose the next input.
        return tracker.phase != Phase::Manual || !neutral(pad) || wheels.left || wheels.right;
    }
    Event watchdog(uint32_t now) {
        if (now - lastReport >= cfg::PAD_TIMEOUT_MS && needsReports()) {
            disarm();
            return Event::Stale;
        }
        return Event::None;
    }
    Event servicePad(const Input* fresh, uint32_t now) {
        // A report already available at the deadline wins. A late non-neutral
        // report after a stall cannot bypass the stop and neutral interlock.
        if (!fresh) return watchdog(now);
        if (now - lastReport > cfg::PAD_TIMEOUT_MS && needsReports()) return watchdog(now);
        return report(*fresh,now);
    }
    bool refreshDue(uint32_t now) {
        const uint32_t age=now-lastReport;
        if (!cfg::XBOX_REFRESH || age < cfg::PAD_REFRESH_MS || age >= cfg::PAD_TIMEOUT_MS ||
            now-lastRequest < cfg::PAD_REFRESH_MS || !needsReports()) return false;
        lastRequest=now;  // never touch lastReport here
        return true;
    }
    Event beginOrder(uint32_t now) {
        if (tracker.phase!=Phase::Manual || capture!=Capture::Idle) return Event::None;
        const bool parked=driveCentered(pad) && !wheels.left && !wheels.right;
        disarm();
        if (!parked) return Event::NeedCenter;
        if (adcFaults) return Event::ReadError;
        if (!cal.valid()) return Event::NeedCal;
        learner.start(now);
        capture=Capture::Order;
        return Event::StartOrder;
    }
    Event learnOrder(const uint16_t raw[8],uint32_t now) {
        float signal[8];
        for (int i=0;i<8;++i) signal[i]=cal.strength(i,raw[i]);
        const Learn result=learner.step(signal,now,order);
        if (result==Learn::Ready) return Event::SweepOrder;
        if (result!=Learn::Complete && result!=Learn::Failed) return Event::None;
        disarm();
        frame=Frame();
        filter.reset();
        return result==Learn::Complete ? Event::OrderSaved : Event::OrderFailed;
    }
    Event beginCapture(Capture next) {
        if (tracker.phase != Phase::Manual || capture==Capture::Order || next==Capture::Order)
            return Event::None;
        if (next == Capture::Verify && capture != Capture::Idle) return Event::None;
        if (next != Capture::Floor && next != Capture::Verify && capture != Capture::WaitForLine)
            return Event::None;
        if (adcFaults) { disarm(); return Event::ReadError; }
        if (!driveCentered(pad)) { disarm(); return Event::NeedCenter; }
        wheels = {0,0};
        sampler.reset();
        capture = next;
        if (next == Capture::Verify) {
            for (auto& freq : masks) freq=0;
            bars = stripes = 0;
            errorSum = errorSq = 0;
            return Event::StartCheck;
        }
        if (next == Capture::Floor) { candidate = Calibration(); return Event::StartFloor; }
        return next == Capture::Sweep ? Event::StartSweep : Event::StartLine;
    }
    Event report(const Input& p, uint32_t now) {
        lastReport = lastRequest = now;
        const Input old = pad;
        if (capture != Capture::Idle) {
            if (p.stop) { disarm(); return Event::Stop; }
            pad = p;
            if (capture == Capture::WaitForLine) {
                if (p.stripe && !old.stripe) return beginCapture(Capture::Line);
                if (p.sweep && !old.sweep) return beginCapture(Capture::Sweep);
            }
            return Event::None;
        }
        if (!enabled) {
            if (!neutral(p)) return Event::None;
            enabled = true;
            pad = p;
            servos.buttons(p,p);
            return Event::Ready;
        }
        if (p.stop) { disarm(); return Event::Stop; }
        pad = p;
        // One direction per press. Rolling through a diagonal cannot also
        // enter line mode. Wait for a complete D-pad release between choices.
        const bool newDirection = !old.dpadHeld && !old.line && !old.invert && !old.rearButton && !old.orderButton;
        if (newDirection && p.orderButton && !p.invert && !p.line && !p.rearButton)
            return beginOrder(now);
        if (newDirection && p.line && !p.invert && !p.rearButton && !p.orderButton) {
            if (tracker.phase != Phase::Manual) { disarm(); return Event::Stop; }
            if (!driveCentered(p)) { disarm(); return Event::NeedCenter; }
            if (adcFaults) { disarm(); return Event::ReadError; }
            if (!cal.valid()) { disarm(); return Event::NeedCal; }
            wheels = {0,0};
            frame = Frame();
            filter.reset();
            tracker.arm(now);
            return Event::Arm;
        }
        if (tracker.phase == Phase::Manual) {
            // The two manual modes are exclusive so two toggles never
            // silently cancel each other's forward/reverse command.
            if (newDirection && !p.orderButton && p.rearButton && !p.invert && !p.line) {
                rearFirst = !rearFirst;
                inverted = false;
                disarm();  // output zero until a fresh neutral report
                return Event::RearFirst;
            }
            if (newDirection && !p.orderButton && p.invert && !p.rearButton && !p.line) {
                inverted = !inverted;
                rearFirst = false;
                disarm();
                return Event::Invert;
            }
            if (p.background && !old.background) return beginCapture(Capture::Floor);
            // The first centered report zeros drive immediately, even with
            // LT/RT or a bumper still held. No sensor scan is needed to stop.
            wheels=manual(p,inverted,rearFirst);
        }
        servos.buttons(p,old);
        return Event::None;
    }
    Event sampleCal(const uint16_t raw[8]) {
        if (capture == Capture::WaitForLine) return Event::None;
        if (!sampler.add(raw,candidate,capture==Capture::Floor,capture==Capture::Sweep))
            return Event::None;
        if (capture == Capture::Floor) {
            capture = Capture::WaitForLine;
            return Event::PlaceOnLine;
        }
        disarm();
        if (!candidate.valid()) return Event::BadContrast;
        cal = candidate;
        frame = Frame();
        filter.reset();
        return Event::Save;
    }
    Event scan(const uint16_t raw[8], uint32_t now, uint32_t dtMs, uint8_t faults=0) {
        Event timeout = watchdog(now);
        adcFaults = faults;
        if (faults) {
            frame = Frame();
            filter.reset();
            if (capture != Capture::Idle) { disarm(); return Event::ReadError; }
            if (tracker.phase == Phase::Waiting || tracker.running()) {
                wheels = tracker.halt(Phase::SensorFault);
                return Event::ReadError;
            }
        } else {
            if (capture==Capture::Order) return learnOrder(raw,now);
            frame = filter.read(cal,raw,frame.mask,dtMs,&order);
            // USB calibration works without pairing and cannot start the rover.
            if (capture == Capture::Verify) return check(raw);
            if (capture != Capture::Idle) return sampleCal(raw);
        }
        if (!enabled) { wheels = {0,0}; return timeout; }
        servos.tick(pad,0.001f * float(dtMs > 40 ? 40 : dtMs));
        if (tracker.phase == Phase::Manual) wheels = manual(pad,inverted,rearFirst);
        else wheels = tracker.step(frame,speedLimit(pad),now);
        return Event::None;
    }
};
} // namespace rover
