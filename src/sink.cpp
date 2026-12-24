// sink.cpp -- Sink::printf formats at the call site and hands the va_list
// to the outlet's log(); the virtual is where a capture sink intercepts.
#include "sink.h"

void Sink::printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    log(fmt, ap);
    va_end(ap);
}
