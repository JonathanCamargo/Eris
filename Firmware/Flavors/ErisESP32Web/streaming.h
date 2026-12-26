#ifndef STREAMING_H
#define STREAMING_H

#include <Arduino.h>
#include "Eris.h"

// Implemented by ERIS_FEATURE_TABLE in streaming.cpp.
namespace Streaming {
bool AddFunction(char * arg);
void ClearFunctions();
void Stream();
}

#endif
