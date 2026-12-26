#include "Eris.h"
#include "streaming.h"
#include "adc.h"

#include <modules/sinewave.h>
#include <eris_features.h>

// Feature names accepted by S_F. The same names label the DESC schema, so the
// web page and the Python driver key their data by them. The table generates
// Streaming::AddFunction / ClearFunctions / Stream (eris_features.h).
ERIS_FEATURE_TABLE(
    ERIS_FEATURE("SINE", floatSample_t, SineWave::buffer),
    ERIS_FEATURE("ADC",  ADCSample_t,   ADC::buffer)
)
