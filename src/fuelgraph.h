// fuelgraph.h -- the ONE drain-layer walk over a fuel-group graph: which groups feed
// an engine's group, bucketed by hop distance, furthest first. The flight drain
// (Vehicle::fuelDrainLayers) and the staging preview (staging.cpp) share it (#965),
// so the two cannot disagree about what a tank is reachable from.

#pragma once

#include <cassert>
#include <vector>

/* One group's drain layers, flat: layer li owns groupOf[layerStart[li] ..
   layerStart[li+1]), furthest layer first. Flat because a vector-of-vectors pays an
   allocation per layer, per cached group, per staging pass (#963). */
struct FuelLayers {
    std::vector<int> groupOf;
    std::vector<int> layerStart;   // nLayers + 1 entries, [0] = 0
};

/* Fill `out` with the layers reachable from `group`.
   `rev[Y] = { X : X feeds Y }`, indexed by group id, at least nGroups long. Group ids
   are dense from 0 -- partitionFuelGroups' contract on both sides.
   `out` is the caller's (a cache slot) and is fully overwritten. */
void drainLayersFor(const std::vector<std::vector<int> > &rev, int group,
                    int nGroups, FuelLayers &out);

/* The one bucketed index (a CSR) in the tree: bucket b owns items[start[b] ..
   start[b+1]); `key(i)` says which bucket item i belongs to, or -1 to leave it out.
   Both passes go through the SAME key -- a histogram that accepts an item the fill
   rejects writes `items` past its end unnoticed. `items` is sized to nItems, so a
   two-pass disagreement can mislay an entry but cannot write outside it. */
template <class Key>
void buildBuckets(int nBuckets, int nItems, const Key &key,
                  std::vector<int> &start, std::vector<int> &items) {
    start.assign((size_t)nBuckets + 1, 0);
    for(int i = 0; i < nItems; i++) {
        const int b = key(i);
        assert(b < nBuckets);            // a bucket id outside the table is a bug
        if(b >= 0) { start[(size_t)b + 1]++; }
    }
    for(int b = 0; b + 1 < (int)start.size(); b++) {
        start[(size_t)b + 1] += start[(size_t)b];
    }
    items.assign((size_t)nItems, 0);
    /* thread_local per INSTANTIATION, not per call site: nesting a buildBuckets call
       inside a key() closure of the same key type would share this cursor and corrupt
       the outer fill -- and that is the only nesting there is, the body calling nothing
       but key(), asserts and vector ops. Assigned rather than rebuilt: only growth costs. */
    static thread_local std::vector<int> cursor;
    cursor = start;
    for(int i = 0; i < nItems; i++) {
        const int b = key(i);
        if(b < 0) { continue; }
        items[(size_t)cursor[(size_t)b]++] = i;
    }
    // Per bucket: the cursor ran where the count said it would. A key that answers
    // differently in the two passes trips this when the change moves an item in or out
    // of a COUNT; a straight swap between buckets cannot be caught this way.
    for(int b = 0; b < nBuckets; b++) {
        assert(cursor[(size_t)b] == start[(size_t)b + 1]);
    }
}
