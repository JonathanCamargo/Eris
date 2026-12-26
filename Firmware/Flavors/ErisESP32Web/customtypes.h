#ifndef CUSTOMTYPES_H
#define CUSTOMTYPES_H

#include <stdint.h>
#include <eris_customtypes.h>
#include "configuration.h"

// float timestamp; float ch[ADC_NUMCHANNELS]; (volts). Already described:
// eris_customtypes.h generates the DESC schema for every AnalogSample<N>, so
// the web page and the Python driver decode it with no extra code.
typedef AnalogSample<ADC_NUMCHANNELS> ADCSample_t;

#endif
