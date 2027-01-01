// Read-only replay renderer. Uses a separate mjData and never steps the controller.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
// EGL displays are shared. Keep the driver loaded until worker threads and
// their thread-local graphics resources have been destroyed (WSLg/D3D12).
struct Device {
    EGLDisplay display = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    Device() {
        if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr)) throw std::runtime_error("EGL surfaceless OpenGL unavailable");
    }
    ~Device() { eglTerminate(display); }
};

struct View {
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLContext context = EGL_NO_CONTEXT;
    EGLSurface surface = EGL_NO_SURFACE;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
    mjvScene scene{};
    mjvOption options{};
    mjrContext renderer{};

    bool bind() const { return context != EGL_NO_CONTEXT && eglBindAPI(EGL_OPENGL_API) && eglMakeCurrent(display, surface, surface, context); }

    void load(const char* file, bool quality) {
        char error[1024]{};
        model.reset(mj_loadXML(file, nullptr, error, sizeof(error)));
        if (!model) throw std::runtime_error(error);
        data.reset(mj_makeData(model.get()));
        if (!data) throw std::runtime_error("mj_makeData failed");
        static Device device;
        display = device.display;
        if (!eglBindAPI(EGL_OPENGL_API)) throw std::runtime_error("cannot bind EGL OpenGL API");
        const EGLint attributes[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_DEPTH_SIZE, 16, EGL_NONE};
        EGLConfig config;
        EGLint count;
        if (!eglChooseConfig(display, attributes, &config, 1, &count) || count != 1) throw std::runtime_error("no suitable EGL config");
        const EGLint pixel[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        surface = eglCreatePbufferSurface(display, config, pixel);
        context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
        if (surface == EGL_NO_SURFACE || !bind()) throw std::runtime_error("cannot create EGL context");
        auto& vis = model->vis;
        vis.global.fovy = 36;
        vis.quality.offsamples = quality ? 4 : 0;
        vis.quality.shadowsize = quality ? 2048 : 512;
        vis.map.znear = .018 / model->stat.extent;
        vis.map.zfar = 35. / model->stat.extent;
        vis.map.shadowclip = 2.1 / model->stat.extent;
        mjv_defaultOption(&options);
        options.geomgroup[3] = 0;
        mjv_defaultScene(&scene);
        mjv_makeScene(model.get(), &scene, model->ngeom + 64);
        mjr_defaultContext(&renderer);
        mjr_makeContext(model.get(), &renderer, mjFONTSCALE_100);
        mjr_setBuffer(mjFB_OFFSCREEN, &renderer);
        if (renderer.currentBuffer != mjFB_OFFSCREEN) throw std::runtime_error("no offscreen framebuffer");
    }

    ~View() {
        if (bind()) mjr_freeContext(&renderer);
        mjv_freeScene(&scene);
        if (display == EGL_NO_DISPLAY) return;
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context != EGL_NO_CONTEXT) eglDestroyContext(display, context);
        if (surface != EGL_NO_SURFACE) eglDestroySurface(display, surface);
        eglReleaseThread();
    }
};
}  // namespace

extern "C" void* door_view_create(const char* path, int quality, char* error, size_t length) {
    try {
        auto view = std::make_unique<View>();
        view->load(path, quality);
        return view.release();
    } catch (const std::exception& e) {
        std::snprintf(error, length, "%s", e.what());
        return nullptr;
    }
}

extern "C" void door_view_destroy(void* view) { delete static_cast<View*>(view); }

extern "C" int door_view_draw(void* view, const double* qpos, int nq, const double* pose, int width, int height, unsigned char* rgb) {
    auto& v = *static_cast<View*>(view);
    if (width < 1 || height < 1 || width > v.renderer.offWidth || height > v.renderer.offHeight || nq != v.model->nq || !v.bind()) return 0;
    std::copy_n(qpos, nq, v.data->qpos);
    mj_forward(v.model.get(), v.data.get());
    mjvCamera camera;
    mjv_defaultCamera(&camera);
    std::copy_n(pose, 3, camera.lookat);
    camera.distance = pose[3];
    camera.azimuth = pose[4];
    camera.elevation = pose[5];
    mjv_updateScene(v.model.get(), v.data.get(), &v.options, nullptr, &camera, mjCAT_ALL, &v.scene);
    v.scene.flags[mjRND_SHADOW] = v.renderer.offSamples > 0;
    v.scene.flags[mjRND_REFLECTION] = 0;
    for (int i = 0; i < v.scene.ngeom; ++i) {
        auto& g = v.scene.geoms[i];
        if (g.objtype == mjOBJ_GEOM && v.model->body_rootid[v.model->geom_bodyid[g.objid]] == 0) g.castshadow = 0;
    }
    const mjrRect rect{0, 0, width, height};
    mjr_render(rect, &v.scene, &v.renderer);
    mjr_readPixels(rgb, nullptr, rect, &v.renderer);
    return mjr_getError() == 0;
}
