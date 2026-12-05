// fuelgraph.cpp -- the drain-layer walk shared by the live fuel drain and the staging
// preview (#965). See fuelgraph.h.

#include "fuelgraph.h"

#include <algorithm>
#include <cassert>
#include <vector>

/* Group buckets by reverse-hop distance, furthest first: outer groups drain first.
   Group ids are dense from 0 (partitionFuelGroups' contract), so the hop table is a
   vector and the layers a count-then-fill CSR. Each layer lists ASCENDING group ids:
   computeRates sums a layer's fuel in that order, and the sort is cheap insurance. */
void drainLayersFor(const std::vector<std::vector<int> > &rev, int group,
                    int nGroups, FuelLayers &out) {
    /* These three ride between calls (#963): every one is overwritten before it is
       read, and the body calls nothing but vector ops and asserts. Since #965 the
       preview and the flight drain SHARE this scratch set -- reentrancy would
       corrupt the outer walk's hop table; neither path does it today. */
    static thread_local std::vector<int> dist;   // group -> hops, -1 = not reachable
    static thread_local std::vector<int> queue;  // reachable groups, ascending on use
    static thread_local std::vector<int> cnt;    // per layer: count, then write cursor
    assert(group >= 0 && group < nGroups);
    assert(rev.size() >= (size_t)nGroups);   // the caller grows it to the numbering
    /* The exit leaves dist ALL -1 again, so there is no clear pass: the walk is
       O(reachable), not O(nGroups). A grown tail must start unseen -- a 0 would
       leak into the next call reading as "this group IS the lit one". */
    const size_t had = dist.size();
    if(had < (size_t)nGroups) {
        dist.resize((size_t)nGroups);
        std::fill(dist.begin() + had, dist.end(), -1);
    }
    queue.clear();
    dist[group] = 0;
    queue.push_back(group);
    int maxDist = 0;
    for(size_t qi = 0; qi < queue.size(); qi++) {
        const int u = queue[qi];
        const std::vector<int> &feed = rev[(size_t)u];   // empty unless something feeds u
        for(size_t i = 0; i < feed.size(); i++) {
            const int v = feed[i];
            assert(v >= 0 && v < nGroups);
            if(dist[v] != -1) { continue; }
            dist[v] = dist[u] + 1;
            if(dist[v] > maxDist) { maxDist = dist[v]; }
            queue.push_back(v);
        }
    }
    /* Every hop count 0..maxDist has a group, so there are exactly maxDist + 1 layers
       and none is empty; layer li carries the groups maxDist - li hops out. */
    const size_t nLayers = (size_t)maxDist + 1;
    std::sort(queue.begin(), queue.end());
    cnt.assign(nLayers, 0);
    for(size_t k = 0; k < queue.size(); k++) { cnt[(size_t)(maxDist - dist[queue[k]])]++; }
    out.layerStart.resize(nLayers + 1);
    out.layerStart[0] = 0;
    for(size_t li = 0; li < nLayers; li++) {
        out.layerStart[li + 1] = out.layerStart[li] + cnt[li];
    }
    out.groupOf.resize(queue.size());
    assert(out.layerStart[nLayers] == (int)queue.size());   // each reachable group once
    for(size_t li = 0; li < nLayers; li++) { cnt[li] = out.layerStart[li]; }
    for(size_t k = 0; k < queue.size(); k++) {
        const int g = queue[k];                       // ascending: the layer's order
        const size_t li = (size_t)(maxDist - dist[g]);
        out.groupOf[(size_t)cnt[li]++] = g;
    }
    for(size_t k = 0; k < queue.size(); k++) { dist[queue[k]] = -1; }
}
