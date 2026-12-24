// worldstamp.h -- the world-generation stamp (#1685 P0). Pure data: no SDL, no
// Bullet, no GL, so a test pins it without the physics chain (the buildingair.h
// pattern).
//
// The stamp answers "which world was this value measured on?": the body's
// generator seed (WHICH world) plus the body's built generation (WHETHER the
// world has been measured -- 0 until AttachRoot, the #1641 law). A world-derived
// value carries the stamp it was measured under; the seam that owns the value
// asserts the stamp still agrees on read, and reporting rows print value+stamp
// so a bed can assert stamps AGREE instead of pinning a number that a generator
// change will move (#1683/#1658/#1680/#1678 are one shape wearing five faces).
#pragma once

struct WorldStamp {
    /* WHICH generator: the body's authored noise-domain seed, finite by the loader's law
       (system.cpp refuses non-finite). 0 is the shared default for a body that authors
       none, so identity rests on `built` (unique per body), not on the seed alone. */
    double seed = 0.0;
    /* WHETHER the world was measured: the body's measure generation, 0 until
       AttachRoot has run (#1641). A derived value from an unbuilt world is not
       stale-but-current, it is unbaked-ground -- so 0 never agrees with a build. */
    int built = 0;

    bool operator==(const WorldStamp &o) const { return seed == o.seed && built == o.built; }
    bool operator!=(const WorldStamp &o) const { return !(*this == o); }
    // True once the named world has been measured; the built half of the law.
    bool builtOk() const { return built != 0; }
};
