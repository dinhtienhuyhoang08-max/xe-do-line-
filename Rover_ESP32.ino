// V2.5: forward toward the gripper, with the sensor bar behind both axles.
// D-pad up learns the rear sensor order from a single left-to-right sweep.

// D-pad down = rear first, left = legacy inversion, right = line following.
// Classic 38-pin ESP32-WROOM-32U/32UE. Select ESP32 Dev Module under
// "ESP32 + Bluepad32 Arduino" (esp32_bluepad32 4.1.0). Settings in Config.h.
// Adapted from the supplied STM32_PID_8SS.ino. Verify custom GPIO assignments in Config.h.
#include <Arduino.h>
#include <Bluepad32.h>
#include <esp_system.h>
#include "XboxRefresh.h"
#include "XboxLink.h"
#include <Preferences.h>
#include "RoverControl.h"
#include "AnalogArray.h"

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error This GPIO map requires the original ESP32, not an S2/S3/C3.
#endif

using namespace rover;
Rover car;
XboxRefresh xbox;
XboxLink& radioLink=XboxLink::instance();
bool driveLive = false;
uint32_t reports = 0, lastDrivePrint = 0;
AnalogArray arrayIO;
ControllerPtr gamepad = nullptr;
Preferences storage;
bool storageOK = false;
bool diagnostic = false;
uint16_t rawADC[8] = {};
uint32_t lastTick = 0, lastSample = 0, lastPrint = 0, scanMs = 0;

class Motor {
    const uint8_t en, fwd, rev, channel;
    const bool flipped;
    ReversalGuard guard;
    int direction = 0, signedDuty = 0;
public:
    Motor(uint8_t e, uint8_t a, uint8_t b, uint8_t ch, bool flip)
        : en(e), fwd(a), rev(b), channel(ch), flipped(flip) {}
    bool begin() {
        pinMode(en, OUTPUT); digitalWrite(en, LOW);
        pinMode(fwd, OUTPUT); digitalWrite(fwd, LOW);
        pinMode(rev, OUTPUT); digitalWrite(rev, LOW);
        if (!ledcSetup(channel, cfg::MOTOR_HZ, 10)) return false;
        ledcWrite(channel, 0);
        ledcAttachPin(en, channel);
        return true;
    }
    int pwm() const { return signedDuty; }
    void set(float demand, uint32_t now) {
        float out = guard.apply(flipped ? -demand : demand, now);
        int duty = int(lroundf(1023 * bound(fabsf(out), 0, 1)));
        int sign = duty == 0 ? 0 : (out > 0 ? 1 : -1);
        if (sign != direction) {
            ledcWrite(channel, 0);
            digitalWrite(fwd, LOW);
            digitalWrite(rev, LOW);
            if (sign > 0) digitalWrite(fwd, HIGH);
            if (sign < 0) digitalWrite(rev, HIGH);
            direction = sign;
        }
        ledcWrite(channel, duty);
        signedDuty=sign*duty;
    }
};

// LEDC 0/1 share timer 0 at 2 kHz. 4/5 and 6/7 use separate 50 Hz timers.
Motor leftDrive(cfg::ENA_PIN, cfg::IN1_PIN, cfg::IN2_PIN, 0, cfg::FLIP_LEFT_MOTOR);
Motor rightDrive(cfg::ENB_PIN, cfg::IN3_PIN, cfg::IN4_PIN, 1, cfg::FLIP_RIGHT_MOTOR);

void applyDrive(uint32_t now) {
    leftDrive.set(car.wheels.left, now);
    rightDrive.set(car.wheels.right, now);
}
void writeServos() {
    static int last[4] = {};
    for (int i = 0; i < 4; ++i) {
        int us = car.servos.pulse(i);
        if (us == last[i]) continue;
        // 50 Hz = 20,000 us per frame. 16-bit duty on the classic ESP32.
        ledcWrite(4 + i, (uint32_t(us) * 65536u + 10000u) / 20000u);
        last[i] = us;
    }
}
bool beginServos() {
    for (int i = 0; i < 4; ++i) {
        if (cfg::PULSE_0_US[i] < 400 || cfg::PULSE_180_US[i] > 2600 ||
            cfg::PULSE_0_US[i] >= cfg::PULSE_180_US[i]) return false;
        if (!ledcSetup(4 + i, 50, 16)) return false;
        ledcWrite(4 + i, 0);
        ledcAttachPin(cfg::SERVO_PIN[i], 4 + i);
    }
    writeServos();
    return true;
}

bool learnedOrder=false;
void reportOrder() {
    Serial.print(learnedOrder ? "Learned" : "Default - verify or use o.");
    Serial.print(" GPIO from LEFT to RIGHT looking toward gripper:");
    for (int i=0;i<8;i++) Serial.printf(" %u",unsigned(cfg::SENSOR_PIN[car.order.channel[i]]));
    Serial.println();
}
void loadCalibration() {
    storageOK = storage.begin("rover8", false);
    if (storageOK && storage.getBytesLength("surfacesV2") == sizeof(Calibration)) {
        Calibration saved;
        if (storage.getBytes("surfacesV2", &saved, sizeof(saved)) == sizeof(saved) && saved.valid())
            car.cal = saved;
    }
    if (storageOK && storage.getBytesLength("rearMapV1")==sizeof(BarMap)) {
        BarMap saved;
        if (storage.getBytes("rearMapV1",&saved,sizeof(saved))==sizeof(saved) && saved.valid()) {
            car.order=saved;
            learnedOrder=true;
        }
    }
    reportOrder();
    if (!storageOK) Serial.println("NVS unavailable. Calibration will be temporary.");
    Serial.println(car.cal.valid() ? "V2 calibration loaded. Send r for report." : "No valid V2 calibration. Send x on floor, then y on full tape or w to sweep.");
}
void reportCal(const rover::Calibration& data) {
    Serial.println("Sensor GPIO  Floor  Tape  Span  FloorNoise TapeNoise  Result");
    for (int pos=0; pos<8; ++pos) {
        const int i=car.order.channel[pos];
        const char* fault=data.fault(i);
        Serial.printf("S%d      %2d   %4d  %4d  %4d     %4d       %4d      %s%s\n",
                      pos+1,cfg::SENSOR_PIN[i],data.floor[i],data.line[i],data.span(i),
                      data.floorWidth[i],data.lineWidth[i],fault ? fault : "PASS",
                      data.nearRail(i) ? " RAIL" : "");
    }
    Serial.printf("Required span >= %d and >= %dx the larger noise width. RAIL = check voltage.\n",
                  cfg::MIN_ADC_SPAN,cfg::MIN_NOISE_RATIO);
}
void helpText() {
    Serial.println("115200 USB | m motor / Xbox live | s sensors | r active references | v stationary test | ! stop");
    Serial.println("With motors OFF: x bare floor, wait, y full tape OR w sweep. Xbox X then Y or A.");
    Serial.println("Then o or D-pad UP on bare floor. Wait for ORDER READY, sweep LEFT to RIGHT once.");
}
void reportCheck() {
    const bool ready = car.cal.valid();
    Serial.println("Stationary test. S   GPIO   Median   P90-P10   Noise/span");
    for (int pos=0;pos<8;++pos) {
        const int i=car.order.channel[pos];
        const int noise = car.candidate.floorWidth[i];
        Serial.printf("                 S%d    %2d     %4d     %4d",pos+1,
                      cfg::SENSOR_PIN[i],car.candidate.floor[i],noise);
        if (ready) Serial.printf("       %.1f%%",100.0f*noise/car.cal.span(i));
        Serial.println();
    }
    if (!ready) { Serial.println("Raw readings only. Send x to calibrate."); return; }
    int common=0;
    for (int m=1;m<256;++m) if (car.masks[m]>car.masks[common]) common=m;
    Serial.print("Most frequent mask=");
    for (int k=7;k>=0;--k) Serial.print((common>>k)&1);
    const float pct=100.0f/cfg::CAL_SAMPLES;
    Serial.printf(" stable=%.1f%% bar=%.1f%% narrow=%.1f%%",pct*car.masks[common],
                  pct*car.bars,pct*car.stripes);
    if (car.stripes) {
        const float mean=car.errorSum/car.stripes;
        Serial.printf(" eMean=%+.3f eSD=%.3f",mean,
                      sqrtf(fmaxf(0,car.errorSq/car.stripes - mean*mean)));
    }
    Serial.println();
}
void announce(rover::Event e) {
    switch (e) {
        case Event::None: return;
        case Event::Ready:
            Serial.println(car.rearFirst ? "READY - manual, REAR FIRST" :
                           car.inverted ? "READY - manual, INVERTED" : "READY - manual, FRONT FIRST");
            break;
        case Event::RearFirst:
            Serial.println(car.rearFirst ? "REAR FIRST - release controls and center sticks." :
                                           "FRONT FIRST - release controls and center sticks.");
            break;
        case Event::Stop: Serial.println("STOP - release controls and center sticks"); break;
        case Event::Stale:
            Serial.printf("STOP - no fresh gamepad data. age=%lums reads=%u last=%s. Center controls.\n",
                          (unsigned long)(millis()-car.lastReport),xbox.attempts,xbox.status()); break;
        case Event::Invert:
            Serial.println(car.inverted ? "Manual inversion ON. Center controls." :
                                         "Manual inversion OFF. Center controls."); break;
        case Event::NeedCenter: Serial.println("STOP - center right stick and try again."); break;
        case Event::NeedCal: Serial.println("STOP - no valid calibration. Use X then Y or A."); break;
        case Event::Arm:
            if (!learnedOrder) Serial.println("Using default GPIO order. B to stop, o to learn.");
            Serial.println(cfg::ALLOW_START_T ? "AUTO GRIPPER FIRST - hold on centered stripe or T. B cancels."
                                             : "AUTO GRIPPER FIRST - hold on centered stripe. B cancels."); break;
        case Event::StartOrder:
            Serial.println("ORDER - keep all 8 on bare floor. Wait for ORDER READY. B or ! cancels."); break;
        case Event::SweepOrder:
            Serial.println("ORDER READY - move thin stripe LEFT to RIGHT once, then clear all 8."); break;
        case Event::OrderFailed:
            Serial.println("ORDER FAILED - previous mapping unchanged. Retry o, single pass in 4-8 s."); break;
        case Event::OrderSaved: {
            learnedOrder=true;
            BarMap check;
            const bool ok=storageOK &&
                storage.putBytes("rearMapV1",&car.order,sizeof(car.order))==sizeof(car.order) &&
                storage.getBytes("rearMapV1",&check,sizeof(check))==sizeof(check) &&
                check.valid() && memcmp(&check,&car.order,sizeof(check))==0;
            Serial.println(ok ? "ORDER SAVED + VERIFIED. Send s to check." :
                                "ORDER IN RAM ONLY. Check again after reset.");
            reportOrder();
            break;
        }
        case Event::StartFloor:
            Serial.println("FLOOR - hold all eight over bare floor until prompted."); break;
        case Event::PlaceOnLine:
            Serial.println("FLOOR CAPTURED. Y or serial y on FULL tape. A or serial w for a narrow-line sweep."); break;
        case Event::StartLine:
            Serial.println("TAPE - hold all eight over tape until the report."); break;
        case Event::StartSweep:
            Serial.println("SWEEP - pass the stripe under S1 to S8 and back, slowly. Continue until report."); break;
        case Event::StartCheck: Serial.printf("CHECK - hold still for %d scans.\n",cfg::CAL_SAMPLES); break;
        case Event::EndCheck: reportCheck(); break;
        case Event::BadContrast:
            reportCal(car.candidate);
            Serial.println("REJECTED. Prior calibration unchanged. Correct all failed channels and retry X."); break;
        case Event::ReadError:
            Serial.print("ADC ERROR. Check channel configuration and disable Wi-Fi. Failed:");
            for (int i=0;i<8;++i) if (car.adcFaults & (0x80>>i))
                Serial.printf(" GPIO%d",cfg::SENSOR_PIN[i]);
            Serial.println();
            break;
        case Event::Save: {
            reportCal(car.cal);
            Calibration check;
            bool ok = storageOK && storage.putBytes("surfacesV2",&car.cal,sizeof(car.cal))==sizeof(car.cal)
                && storage.getBytes("surfacesV2",&check,sizeof(check))==sizeof(check)
                && check.valid() && memcmp(&check,&car.cal,sizeof(check))==0;
            if (ok) Serial.println("SAVED + VERIFIED. Use o to learn left-to-right order. Send s to check.");
            else Serial.println("SAVE NOT VERIFIED. Using RAM. Recheck calibration after reset.");
            break;
        }
    }
}
void connected(ControllerPtr ctl) {
    if (gamepad) { ctl->disconnect(); return; }
    gamepad = ctl;
    radioLink.reset();
    xbox.reset();
    reports=0;
    car.disconnect();
    applyDrive(millis());
    Serial.printf("Connected: %s. Release controls and center sticks.\n", ctl->getModelName().c_str());
}
void disconnected(ControllerPtr ctl) {
    if (gamepad != ctl) return;
    gamepad = nullptr;
    radioLink.reset();
    xbox.reset();
    reports=0;
    car.disconnect();
    applyDrive(millis());
    Serial.println("STOP - controller disconnected");
}
rover::Input readPad(ControllerPtr ctl) {
    rover::Input p;
    p.rx = ctl->axisRX(); p.ry = ctl->axisRY(); p.ly = ctl->axisY();
    p.rt = ctl->throttle(); p.lt = ctl->brake();
    p.pair = ctl->r1();
    p.single = cfg::SINGLE_ON_R3 ? ctl->thumbR() : ctl->l1();
    p.stop = ctl->b();
    const uint8_t direction = ctl->dpad();
    p.dpadHeld = direction != 0;
    p.line = direction == DPAD_RIGHT;
    p.invert = direction == DPAD_LEFT;
    p.rearButton = direction == DPAD_DOWN;
    p.orderButton = direction == DPAD_UP;
    p.background = ctl->x(); p.stripe = ctl->y(); p.sweep = ctl->a();
    return p;
}
void printDrive() {
    // Signed 10-bit PWM written after the per-wheel reversal guard. This is
    // an output command, not a wheel-speed sensor. Available without calibration.
    Serial.printf("M %s link=%d armed=%d guard=%s age=%lums reports=%lu reads=%u last=%s "
                  "RX=%d RY=%d PWM_L=%+d PWM_R=%+d\n",
                  label(car.tracker.phase),gamepad && gamepad->isConnected(),car.enabled,
                  car.supervised ? "LINK" : "HID",
                  (unsigned long)(reports ? millis()-car.lastReport : 0),
                  (unsigned long)reports,xbox.attempts,xbox.status(),
                  car.pad.rx,car.pad.ry,leftDrive.pwm(),rightDrive.pwm());
}
void printSensors() {
    char mask[9] = {};
    for (int i=0;i<8;++i) mask[i] = (car.frame.mask & (0x80>>i)) ? '1' : '0';
    Serial.printf("%s dt=%lums raw(L-R)",label(car.tracker.phase),(unsigned long)scanMs);
    for (int pos=0;pos<8;++pos) {
        const int i=car.order.channel[pos];
        if (car.adcFaults & (0x80>>i)) Serial.print(" ERR");
        else Serial.printf(" %d",rawADC[i]);
    }
    if (car.adcFaults) { Serial.println(" | ADC ERROR"); return; }
    if (!car.cal.valid()) { Serial.println(" | UNCALIBRATED"); return; }
    Serial.print(" | %");
    for (float x : car.frame.strength) Serial.printf(" %d",int(lroundf(100*x)));
    Serial.printf(" | %s bar=%d e=%+.3f q=%+.3f L=%+.0f%% R=%+.0f%% pad=%lums\n",
                  mask,car.frame.fullBar,car.frame.error,car.tracker.steering.q,100*car.wheels.left,
                  100*car.wheels.right,(unsigned long)(millis()-car.lastReport));
}
void usbCommand(int ch,uint32_t now) {
    if (ch=='\r' || ch=='\n' || ch==' ') return;
    if (ch>='A' && ch<='Z') ch += 'a'-'A';
    if (ch=='!') { car.disarm(); applyDrive(now); announce(Event::Stop); return; }
    if (ch=='m') {
        driveLive=!driveLive;
        Serial.println(driveLive ? "MOTOR LIVE ON | signed PWM +/-1023" : "MOTOR LIVE OFF");
        if (driveLive) { printDrive(); lastDrivePrint=now; }
        return;
    }
    if (ch=='s') { diagnostic=!diagnostic; Serial.println(diagnostic?"LIVE ON":"LIVE OFF"); return; }
    if (car.tracker.phase!=Phase::Manual || car.wheels.left || car.wheels.right) {
        Serial.println("Stop with ! first."); return;
    }
    if (ch=='r') {
        reportOrder();
        if (car.cal.valid()) reportCal(car.cal);
        else Serial.println("No V2 calibration. Send x over bare floor.");
        return;
    }
    Event e = Event::None;
    if (ch=='o') e=car.beginOrder(now);
    else if (ch=='v') e=car.beginCapture(Capture::Verify);
    else if (ch=='x') e=car.beginCapture(Capture::Floor);
    else if (ch=='y') e=car.beginCapture(Capture::Line);
    else if (ch=='w') e=car.beginCapture(Capture::Sweep);
    else { helpText(); return; }
    applyDrive(now);
    if (e==Event::None) Serial.println("Wait for the current capture, or send ! to cancel. Use x before y/w.");
    else announce(e);
}
void setup() {
    Serial.setTxBufferSize(1024); // avoid long sensor reports blocking scan timing
    Serial.begin(115200);
    const auto reason=esp_reset_reason();
    Serial.printf("BOOT Rover V2.5 rear sensor / gripper first reset=%d%s\n",int(reason),
                  reason==ESP_RST_BROWNOUT ? " BROWNOUT - check supply voltage" : "");
    bool leftOK = leftDrive.begin();
    bool rightOK = rightDrive.begin();
    if (!leftOK || !rightOK || !beginServos()) {
        Serial.println("PWM configuration error. Motors disabled.");
        for (;;) delay(1000);
    }
    arrayIO.begin();
    Serial.printf("AUTO cap=%.0f%%, rear=%.0f mm, track=%.0f mm, span=%.0f mm, speed estimate=%.0f mm/s\n",
                  cfg::AUTO_MAX_PERCENT,cfg::REAR_OFFSET_MM,cfg::TRACK_MM,cfg::BAR_SPAN_MM,cfg::CRUISE_MM_S);
    loadCalibration();
    BP32.setup(&connected, &disconnected);
    BP32.enableVirtualDevice(false);
    helpText();
    lastTick = lastSample = millis();
}
void loop() {
    const bool updated = BP32.update();
    uint32_t now = millis();
    if (gamepad && (!gamepad->isConnected() || radioLink.disconnected())) disconnected(gamepad);
    car.supervised=gamepad && radioLink.check(gamepad->getProperties(),now);
    const bool fresh=updated && gamepad && gamepad->hasData() && gamepad->isGamepad();
    rover::Input input;
    if (fresh) {
        input=readPad(gamepad);
        ++reports;
    }
    Event event=car.servicePad(fresh ? &input : nullptr,now);
    if (event!=Event::None || (fresh && car.tracker.phase==Phase::Manual)) {
        applyDrive(now);
        announce(event);
    }
    if (gamepad && car.refreshDue(now)) xbox.request(gamepad->getProperties());
    if (Serial.available()) usbCommand(Serial.read(), now);

    if (now - lastTick >= cfg::SCAN_MS) {
        lastTick = now;  // schedule start-to-start without cumulative conversion delay
        const uint8_t faults = arrayIO.read(rawADC);
        now = millis();
        const Phase before = car.tracker.phase;
        scanMs = now - lastSample;
        lastSample = now;
        event = car.scan(rawADC, now, scanMs, faults);
        applyDrive(now);
        writeServos();
        announce(event);  // NVS writes occur only with wheels stopped
        if (before != car.tracker.phase) {
            Serial.println(label(car.tracker.phase));
            // Capture the actual stop frame even when live streaming is off.
            if (!car.tracker.running() && car.tracker.phase != Phase::Manual) {
                printSensors();
                lastPrint=now;
            }
        }
        if (car.capture==Capture::Sweep && car.sampler.used==0 && car.sampler.blocks%10==0)
            Serial.printf("Sweep %d%%\n",100*car.sampler.blocks/cfg::SWEEP_WINDOWS);
        if (driveLive && now-lastDrivePrint >= 100) {
            lastDrivePrint=now;
            printDrive();
        }
        if (diagnostic && car.capture==Capture::Idle && now - lastPrint >= 150) {
            lastPrint = now;
            printSensors();
        }
    }
    delay(1);  // yield to Bluetooth and the OS, no motion or calibration delays
}
