#include "gldebug.h"
#include <stdio.h>
#include <stdlib.h>
#include <GL/glew.h>
#include <iostream>

static bool g_gl_error_checks = false;

void set_gl_error_checks(bool on) { g_gl_error_checks = on; }
bool gl_error_checks_on() { return g_gl_error_checks; }

static const char *glErrorName(GLenum err) {
    switch(err) {
    case GL_INVALID_OPERATION:              return "INVALID_OPERATION";
    case GL_INVALID_ENUM:                   return "INVALID_ENUM";
    case GL_INVALID_VALUE:                  return "INVALID_VALUE";
    case GL_OUT_OF_MEMORY:                  return "OUT_OF_MEMORY";
    case GL_INVALID_FRAMEBUFFER_OPERATION:  return "INVALID_FRAMEBUFFER_OPERATION";
    default:                                return "UNKNOWN_ERROR";
    }
}

void _check_gl_error(const char *file, int line) {
    _check_gl_error_ctx(file, line, NULL, 0);
}

void _check_gl_error_ctx(const char *file, int line, const char *ctx, size_t bytes) {
    GLenum err;
    int drained = 0;

    // Bounded drain: some stacks return the same error from EVERY glGetError
    // call with no usable context; unbounded would spin at 100% CPU.
    while((err = glGetError()) != GL_NO_ERROR) {
        if(ctx != NULL) {
            fprintf(stdout, "GL_%s - %s:%d after %s %zu B\n",
                    glErrorName(err), file, line, ctx, bytes);
        } else {
            fprintf(stdout, "GL_%s - %s:%d\n", glErrorName(err), file, line);
        }
        fflush(stdout);
        if(++drained >= 16) {
            fprintf(stdout,
                    "error drain capped at %d (no usable context or "
                    "misbehaving driver?) - %s:%d\n", drained, file, line);
            fflush(stdout);
            break;
        }
    }
}

using namespace std;

void openglCallbackFunction(unsigned int source,
                            unsigned int type,
                            unsigned int id,
                            unsigned int severity,
                            int length,
                            const char* message,
                            const void* userParam)
{
    cout << "---------------------opengl-callback-start------------" << endl;
    cout << "message: "<< message << endl;
    cout << "type: ";
    switch (type) {
    case GL_DEBUG_TYPE_ERROR:
        cout << "ERROR";
        break;
    case GL_DEBUG_TYPE_DEPRECATED_BEHAVIOR:
        cout << "DEPRECATED_BEHAVIOR";
        break;
    case GL_DEBUG_TYPE_UNDEFINED_BEHAVIOR:
        cout << "UNDEFINED_BEHAVIOR";
        break;
    case GL_DEBUG_TYPE_PORTABILITY:
        cout << "PORTABILITY";
        break;
    case GL_DEBUG_TYPE_PERFORMANCE:
        cout << "PERFORMANCE";
        break;
    case GL_DEBUG_TYPE_OTHER:
        cout << "OTHER";
        break;
    }
    cout << endl;

    cout << "id: " << id << endl;
    cout << "severity: ";
    switch (severity){
    case GL_DEBUG_SEVERITY_LOW:
        cout << "LOW";
        break;
    case GL_DEBUG_SEVERITY_MEDIUM:
        cout << "MEDIUM";
        break;
    case GL_DEBUG_SEVERITY_HIGH:
        cout << "HIGH";
        break;
    }
    cout << endl;
    cout << "---------------------opengl-callback-end--------------" << endl;
}
