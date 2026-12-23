// terrainaudit.h -- one-shot geometry-budget probe over every loaded body.

#pragma once

#include <string>
#include <vector>

struct System;
struct TerrainBody;

int runTerrainAudit(System &sys);

/* --terrain-mesh: the patch tree a live camera left standing, one row per depth,
   with REAL patch widths at that depth. The transect rig sizes a depth from the
   nominal cell; these rows say how far the real ones are from it. */
void logTerrainMesh(const TerrainBody *b, double t, double cam_r, double deep_off);

/* One body's height signal: NAME[,CIRCLES][,SAMPLES][,len=][,step=][,policy k=v].
   Full detail and as each depth of a ladder bakes it, so the gap between them is a
   measurement rather than an impression. */
int runTerrainTransect(System &sys, const std::string &spec);

/* BODY or "*" -- a body's height distribution on the census grid, cos-lat weighted, as
   elev above the MEAN radius: the quantile row is the datum a target water share needs
   (#1720); the share row is the census's ocean bucket on a wet world, the drown-fraction on a dry one. */
int runTerrainStats(System &sys, const std::string &want, int width);

/* BODY,LON,LAT[,ASL] -- the colour the painter puts on one point, split into the height
   ramp, the latitude ramp and the weight between them. Facts, not judgements. */
int runGroundColour(System &sys, const std::vector<std::string> &specs);

/* BODY,LON,LAT[,LEVELS] -- the same point as the mesh holds it, per detail level: baked
   colour digest vs today's re-bake vs the colour law at the point (#1638). */
int runGroundMesh(System &sys, const std::vector<std::string> &specs);
