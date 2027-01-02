// Visualization owns a separate read-only MuJoCo scene. No controls or simulation steps.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <mujoco/mujoco.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <stdexcept>

#include "ocs2_industrial_arm_controller/Arm.h"
namespace py = pybind11;
namespace industrial_arm {
namespace {
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

struct Display {
    EGLDisplay handle = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    Display() {
        if (handle == EGL_NO_DISPLAY || !eglInitialize(handle, nullptr, nullptr)) throw std::runtime_error("Cannot initialize surfaceless OpenGL");
    }
    ~Display() { eglTerminate(handle); }
};

class View {
   public:
    static std::unique_ptr<View> create(const std::string& file, int width, int height, bool quality) {
        auto v = std::make_unique<View>();
        v->init(file, width, height, quality);
        return v;
    }

    ~View() {
        if (display_ == EGL_NO_DISPLAY) return;
        if (bind()) mjr_freeContext(&renderer_);
        mjv_freeScene(&scene_);
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
        if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
    }

    py::array_t<unsigned char> draw(const Joint& q, const Joint& camera, const Points& plan, const Points& trail, const Vec3& target, bool axes) {
        if (!q.allFinite() || !camera.allFinite() || camera[3] <= 0 || !target.allFinite() || !plan.allFinite() || !trail.allFinite() || !bind())
            throw std::runtime_error("Invalid view, joint data or EGL context");
        std::copy_n(q.data(), kAxes, data_->qpos);
        mj_forward(model_.get(), data_.get());
        mjvCamera cam;
        mjv_defaultCamera(&cam);
        std::copy_n(camera.data(), 3, cam.lookat);
        cam.distance = camera[3];
        cam.azimuth = camera[4];
        cam.elevation = camera[5];
        mjv_updateScene(model_.get(), data_.get(), &options_, nullptr, &cam, mjCAT_ALL, &scene_);
        scene_.flags[mjRND_SHADOW] = renderer_.offSamples > 0;
        scene_.flags[mjRND_REFLECTION] = 0;
        for (int i = 0; i < scene_.ngeom; ++i) {
            auto& geom = scene_.geoms[i];
            if (geom.objtype == mjOBJ_GEOM && model_->geom_bodyid[geom.objid] == 0) geom.castshadow = 0;
        }
        static constexpr float pathColor[] = {.17f, .25f, .45f, 1.f}, trailColor[] = {.01f, .70f, .53f, 1.f}, goalColor[] = {1.f, .66f, .05f, 1.f};
        path(plan, .0023, pathColor, true);
        path(trail, .0038, trailColor, false);
        if (plan.rows()) {
            const double size[] = {.010, .010, .010};
            auto* g = next();
            mjv_initGeom(g, mjGEOM_SPHERE, size, target.data(), nullptr, goalColor);
            g->castshadow = 0;
        }
        if (axes) {
            const Vec3 p = Eigen::Map<const Vec3>(data_->site_xpos + 3 * site_);
            const auto r = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data_->site_xmat + 9 * site_);
            static constexpr float rgb[3][4] = {{.92f, .18f, .09f, 1.f}, {.05f, .76f, .29f, 1.f}, {.1f, .46f, 1.f, 1.f}};
            for (int i = 0; i < 3; ++i) segment(p, p + .072 * r.col(i), .003, rgb[i], mjGEOM_ARROW);
        }
        py::array_t<unsigned char> pixels({rect_.height, rect_.width, 3});
        auto* buffer = pixels.mutable_data();
        {
            py::gil_scoped_release release;
            mjr_render(rect_, &scene_, &renderer_);
            mjr_readPixels(buffer, nullptr, rect_, &renderer_);
        }
        if (mjr_getError()) throw std::runtime_error("MuJoCo renderer failed");
        return pixels;  // OpenGL starts at the lower-left corner.
    }

   private:
    bool bind() const { return context_ != EGL_NO_CONTEXT && eglBindAPI(EGL_OPENGL_API) && eglMakeCurrent(display_, surface_, surface_, context_); }
    void init(const std::string& file, int width, int height, bool quality) {
        char error[1024]{};
        model_.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
        if (!model_) throw std::runtime_error(error);
        site_ = mj_name2id(model_.get(), mjOBJ_SITE, "tcp");
        if (site_ < 0 || model_->nq != kAxes || width < 1 || height < 1 || width > 2048 || height > 2048) throw std::invalid_argument("Invalid scene or framebuffer");
        data_.reset(mj_makeData(model_.get()));
        if (!data_) throw std::runtime_error("No MuJoCo render data");
        static Display device;
        display_ = device.handle;
        if (!eglBindAPI(EGL_OPENGL_API)) throw std::runtime_error("EGL OpenGL API is not available");
        const EGLint attributes[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_DEPTH_SIZE, 16, EGL_NONE};
        EGLConfig config;
        EGLint count;
        if (!eglChooseConfig(display_, attributes, &config, 1, &count) || count != 1) throw std::runtime_error("No compatible EGL config");
        const EGLint pixel[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config, pixel);
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
        if (surface_ == EGL_NO_SURFACE || !bind()) throw std::runtime_error("Cannot create EGL context");
        auto& vis = model_->vis;
        vis.global.fovy = 36;
        vis.global.offwidth = width;
        vis.global.offheight = height;
        vis.quality.offsamples = quality ? 4 : 0;
        vis.quality.shadowsize = quality ? 2048 : 512;
        vis.quality.numslices = 16;
        vis.quality.numstacks = 8;
        vis.map.znear = .01 / model_->stat.extent;
        vis.map.zfar = 25. / model_->stat.extent;
        vis.map.shadowclip = 1.45 / model_->stat.extent;
        mjv_defaultOption(&options_);
        options_.geomgroup[3] = 0;
        mjv_defaultScene(&scene_);
        mjv_makeScene(model_.get(), &scene_, model_->ngeom + 512);
        mjr_defaultContext(&renderer_);
        mjr_makeContext(model_.get(), &renderer_, mjFONTSCALE_100);
        mjr_setBuffer(mjFB_OFFSCREEN, &renderer_);
        rect_ = {0, 0, width, height};
        if (renderer_.currentBuffer != mjFB_OFFSCREEN) throw std::runtime_error("Offscreen framebuffer unavailable");
    }

    mjvGeom* next() {
        if (scene_.ngeom >= scene_.maxgeom) throw std::runtime_error("Trace exceeds renderer buffer");
        return scene_.geoms + scene_.ngeom++;
    }
    void segment(const Vec3& from, const Vec3& to, double radius, const float* color, int type) {
        if ((to - from).squaredNorm() < 1.e-12) return;
        auto* g = next();
        mjv_initGeom(g, type, nullptr, nullptr, nullptr, color);
        mjv_connector(g, type, radius, from.data(), to.data());
        g->castshadow = 0;
    }
    void path(const Points& points, double radius, const float* color, bool dashed) {
        const int n = static_cast<int>(points.rows());
        const int stride = std::max(1, (n + 159) / 160);
        for (int i = 0; i + 1 < n; i += stride * (dashed ? 2 : 1)) {
            const bool fast = renderer_.offSamples == 0;
            segment(points.row(i), points.row(std::min(i + stride, n - 1)), fast ? (dashed ? 2. : 3.) : radius, color, fast ? mjGEOM_LINE : mjGEOM_CAPSULE);
        }
    }

    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLContext context_ = EGL_NO_CONTEXT;
    EGLSurface surface_ = EGL_NO_SURFACE;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    mjvScene scene_{};
    mjvOption options_{};
    mjrContext renderer_{};
    mjrRect rect_{};
    int site_ = -1;
};
}  // namespace
}  // namespace industrial_arm

PYBIND11_MODULE(industrial_arm_view, m) {
    using industrial_arm::View;
    py::class_<View>(m, "View").def(py::init(&View::create)).def("draw", &View::draw);
}
