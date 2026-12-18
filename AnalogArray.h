#pragma once
#include <driver/adc.h>
#include "Config.h"

// Classic ESP32, Arduino-ESP32 2.0.17 inside the Bluepad32 4.1.0 platform.
// Use the IDF oneshot calls directly. analogRead() on this core can return
// zero on an ADC2 error, which is indistinguishable from a real dark reading.
class AnalogArray {
    struct Channel {
        int index = -1;
        bool second = false;
        bool setup(uint8_t pin) {
            gpio_num_t gpio;
            for (int n=0; n<ADC1_CHANNEL_MAX; ++n) {
                auto ch = static_cast<adc1_channel_t>(n);
                if (adc1_pad_get_io_num(ch,&gpio)==ESP_OK && int(gpio)==pin) {
                    index=n;
                    return adc1_config_channel_atten(ch,ADC_ATTEN_DB_12)==ESP_OK;
                }
            }
            for (int n=0; n<ADC2_CHANNEL_MAX; ++n) {
                auto ch = static_cast<adc2_channel_t>(n);
                if (adc2_pad_get_io_num(ch,&gpio)==ESP_OK && int(gpio)==pin) {
                    index=n; second=true;
                    return adc2_config_channel_atten(ch,ADC_ATTEN_DB_12)==ESP_OK;
                }
            }
            return false;
        }
        int one() const {
            if (!second) return adc1_get_raw(static_cast<adc1_channel_t>(index));
            int value;
            const auto status = adc2_get_raw(static_cast<adc2_channel_t>(index),
                                              ADC_WIDTH_BIT_12,&value);
            return status==ESP_OK ? value : -1;
        }
        bool read(uint16_t& out) const {
            // Discard the first conversion after switching inputs.
            if (one()<0) return false;
            int a[5];
            for (int i=0;i<5;++i) {
                const int v = one();
                if (v < 0 || v > 4095) return false;
                int j=i;
                while(j && a[j-1]>v) { a[j]=a[j-1]; --j; }
                a[j]=v;
            }
            out=uint16_t(a[2]);
            return true;
        }
    } ch[8];
    uint8_t initFaults = 0;
public:
    void begin() {
        if (adc1_config_width(ADC_WIDTH_BIT_12)!=ESP_OK) { initFaults=0xff; return; }
        for (int i=0;i<8;++i) {
            for (int j=0;j<i;++j) if (cfg::SENSOR_PIN[i]==cfg::SENSOR_PIN[j])
                initFaults |= 0x80 >> i;
            if (!ch[i].setup(cfg::SENSOR_PIN[i])) initFaults |= 0x80 >> i;
        }
    }
    uint8_t read(uint16_t raw[8]) const {
        uint8_t faults=initFaults;
        for (int i=0;i<8;++i) {
            const uint8_t bit = 0x80 >> i;
            if ((faults & bit) || !ch[i].read(raw[i])) {
                raw[i]=0;
                faults |= bit;
            }
        }
        return faults;
    }
};
