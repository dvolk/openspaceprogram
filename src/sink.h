// sink.h -- the log outlet (#1685 P1): the caller supplies it and the tick
// path writes through it; remaining direct-printing TUs migrate on touch.
#pragma once

#include <cstdarg>
#include <cstdio>

/* The sim's log outlet (#1685 P1): the caller supplies it -- stdout in
   play, a capture in a test -- so the tick path never touches stdout
   directly. printf formats at the call site as before; log carries it. */
class Sink {
public:
    virtual ~Sink() = default;
    void printf(const char *fmt, ...);

    virtual void log(const char *fmt, va_list ap) = 0;
};

/* The play outlet: bytes to stdout, byte-identical to a direct printf. */
struct StdoutSink : Sink {
    void log(const char *fmt, va_list ap) override { std::vprintf(fmt, ap); }
};
