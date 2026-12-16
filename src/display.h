#ifndef DISPLAY_INCLUDED_H
#define DISPLAY_INCLUDED_H

#include <memory>
#include <vector>

struct SDL_Window;
class ScreenshotWriter;
class SceneTarget;

enum class WindowMode
{
    Windowed,    // decorated
    Borderless,  // no decorations, desktop mode
    Fullscreen,  // desktop-mode fullscreen at the native size
    Exclusive    // display-mode change to width x height
};

// Refresh is informational; exclusive matching uses width/height only.
struct Resolution {
    int width;
    int height;
    int refresh;   // Hz; 0 = unknown (omitted from the label)
};

class Renderer
{
public:
    Renderer(int width, int height,
             WindowMode mode = WindowMode::Windowed,
             int msaa_samples = 4, bool gl_debug = false, int vsync = 1);

    void Clear(float r, float g, float b, float a);
    void SwapBuffers();
    // The 3D pass renders into the scene target (float depth), never the window (#263).
    void BeginScene();
    void EndScene();
    unsigned int sceneTexture() const;
    void onResize(int width, int height);
    // Queues the grab + worker-thread PNG encode; true = queued, poll ShotState.
    bool SaveScreenshot(const char *filename);
    /* The window's pixels, bottom-up, without an encode: --look-hist weighs them
       (#1506). Call it while the 3D composite is still the window's content, before
       the imgui draw, or the witness reads its own windows. */
    bool ReadFrameBGRA(std::vector<unsigned char> &out, int &w, int &h);
    enum class ShotState { None, Saved, Failed };
    ShotState PollScreenshot();
    // Reconfigure the live window; the fullscreen modes ignore width/height.
    void setWindowMode(WindowMode mode, int width, int height);
    // Sorted by width/height/refresh; the current mode is always included.
    std::vector<Resolution> displayModes();
    int currentRefresh();
    // Live: the scene target is an FBO, not the window's visual.
    void setMsaaSamples(int samples);
    // May be fewer than requested, or 0 if the multisampled target failed.
    int grantedMsaaSamples() const;
    // Polled from window flags, not latched from events, so a missed event
    // cannot wedge it.
    bool isHidden() const;

    SDL_Window *get_display() { return m_window; }
    int get_width() { return m_screen_width; }
    int get_height() { return m_screen_height; }

    virtual ~Renderer();
protected:
private:

    // Apply m_vsync and report what the driver granted (ctor + setWindowMode).
    void applySwapInterval();

    bool m_gl_debug;
    int m_vsync = 1;
    int m_screen_width;
    int m_screen_height;
    int m_msaa = 0;
    SDL_Window *m_window;
    // The scene's own float-depth target (#263).
    std::unique_ptr<SceneTarget> m_scene;
    // Declared last, so it is destroyed (worker joined) first.
    std::unique_ptr<ScreenshotWriter> m_shots;
};

#endif
