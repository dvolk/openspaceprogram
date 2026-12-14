// terrainaudit.h -- one-shot geometry-budget probe over every loaded body.

#pragma once

#include <string>

struct System;

int runTerrainAudit(System &sys);

/* One body's height signal: NAME[,CIRCLES][,SAMPLES][,len=][,step=][,policy k=v].
   Full detail and as each depth of a ladder bakes it, so the gap between them is a
   measurement rather than an impression. */
int runTerrainTransect(System &sys, const std::string &spec);
