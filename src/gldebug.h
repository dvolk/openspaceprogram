#pragma once

#include <stddef.h>

/* glGetError() drains flush the command buffer on several drivers, serialising
   CPU against GPU, and most call sites sit in the draw path -- so gated on a
   runtime flag, compiled in always (enable without a rebuild). Boot sets it from
   --gl-debug / --gl-error-checks; e2e turns it on for cases carrying FORBID GL_. */
void set_gl_error_checks(bool on);
bool gl_error_checks_on();

void _check_gl_error(const char *file, int line);
#define check_gl_error() \
    do { if(gl_error_checks_on()) _check_gl_error(__FILE__, __LINE__); } while(0)

/* Mesh uploads drain UNGATED: an empty VBO from a failed upload is a hole the game
   draws around in silence, and a gated check never reports on a player's box (#1687).
   One glGetError per patch build, not per frame. `ctx`+`bytes` name what died. */
void _check_gl_error_ctx(const char *file, int line, const char *ctx, size_t bytes);
#define check_gl_upload(ctx, bytes) \
    _check_gl_error_ctx(__FILE__, __LINE__, ctx, (size_t)(bytes))

void openglCallbackFunction(unsigned int source,
                            unsigned int type,
                            unsigned int id,
                            unsigned int severity,
                            int length,
                            const char* message,
                            const void* userParam);
