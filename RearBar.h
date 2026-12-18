#pragma once
#include "Config.h"

namespace rover {
// All left/right labels use the view from behind the car toward the gripper.
// Calibration stays in original GPIO order. Only the geometry uses this map.
struct BarMap {
    uint32_t tag=0x42415201u;
    uint8_t pins[8]={}, channel[8]={};
    BarMap() {
        for (int i=0;i<8;++i) {
            pins[i]=cfg::SENSOR_PIN[i];
            channel[i]=cfg::FIRST_PIN_ON_RIGHT ? 7-i : i;
        }
    }
    bool valid() const {
        if (tag!=0x42415201u) return false;
        unsigned used=0;
        for(int i=0;i<8;++i) {
            if (pins[i]!=cfg::SENSOR_PIN[i] || channel[i]>=8) return false;
            used|=1u<<channel[i];
        }
        return used==255;
    }
};

enum class Learn { Waiting, Ready, Reading, Complete, Failed };

// With motors disabled, sweep one thin stripe once across the stationary
// bar from physical left to physical right. Detect each channel independently,
// so the wiring may be reversed or interleaved. Never infer order from a T.
struct OrderLearner {
    uint32_t started=0, clearAt=0;
    uint32_t first[8]={}, last[8]={};
    uint8_t highCount[8]={}, lowCount[8]={};
    uint8_t visited=0, ended=0;
    bool ready=false, clear=false;
    void start(uint32_t now) { *this=OrderLearner(); started=now; }
    Learn step(const float signal[8],uint32_t now,BarMap& output) {
        const uint32_t t=now-started;
        if (t>=cfg::ORDER_TIMEOUT_MS) return Learn::Failed;
        int on=0;
        bool bare=true;
        for (int i=0;i<8;i++) {
            if(signal[i]>=cfg::ON_LEVEL) ++on;
            if(signal[i]>cfg::OFF_LEVEL) bare=false;
        }
        if (!bare) clear=false;
        else if(!clear){ clear=true; clearAt=t; }
        if (!ready) {
            if (!clear || t-clearAt<200) return Learn::Waiting;
            ready=true;
            return Learn::Ready;
        }
        if (on>4) return Learn::Failed;
        for (int i=0;i<8;i++) {
            const uint8_t bit=1u<<i;
            if (signal[i]>=cfg::ON_LEVEL) {
                if(highCount[i]<4) ++highCount[i];
            } else highCount[i]=0;
            if (signal[i]<=cfg::OFF_LEVEL) {
                if(lowCount[i]<8) ++lowCount[i];
            } else lowCount[i]=0;
            if(highCount[i]==4) {
                if(ended&bit) return Learn::Failed; // second pass
                if(!(visited&bit)) { first[i]=t; visited|=bit; }
                last[i]=t;
            }
            if((visited&bit) && lowCount[i]==8) ended|=bit;
        }
        if (ended!=255 || !clear || t-clearAt<200) return Learn::Reading;
        BarMap sorted;
        for(int i=0;i<8;i++) {
            if(last[i]-first[i]<20) return Learn::Failed;
            int k=i;
            while(k>0 && first[sorted.channel[k-1]]>first[i]) {
                sorted.channel[k]=sorted.channel[k-1]; --k;
            }
            sorted.channel[k]=i;
        }
        for(int k=1;k<8;k++) {
            const int a=sorted.channel[k-1], b=sorted.channel[k];
            // Both edges must travel in one direction with measurable spacing.
            if(first[b]<first[a]+20 || last[b]<last[a]+20) return Learn::Failed;
        }
        output=sorted;
        return Learn::Complete;
    }
};
} // namespace rover
