#include "Eris.h"
#include "adc.h"

static const uint8_t pins[ADC_NUMCHANNELS] = { PIN_ADC_0, PIN_ADC_1, PIN_ADC_2, PIN_ADC_3 };

// Four analog inputs at ADC_FREQUENCY_HZ, in volts. analogReadMilliVolts()
// applies the chip's factory ADC calibration, which raw analogRead() does not.
ERIS_SENSOR(ADC, ADCSample_t, ADC_FREQUENCY_HZ) {
  for (uint8_t i = 0; i < ADC_NUMCHANNELS; i++) {
    s.ch[i] = analogReadMilliVolts(pins[i]) / 1000.0f;
  }
  return true;
}
