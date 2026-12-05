#include "Renderer.h"
#include "Bloom.h"
#include "Config.h"
#include "Metrics.h"
#include "Simulation.h"
#include "ShowPlan.h"
#include "Transition.h"
#include "SceneMotion.h"
#include "../background/Background.h"
#include "../background/camera.h"
#include <glm/gtc/type_ptr.hpp>
#include <GL/glew.h>
#include <GL/freeglut.h>
#include <windows.h>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <fstream>
#include <algorithm>
#include <cmath>
#pragma comment(lib, "opengl32.lib")
namespace
{
int width = 1280, height = 720;
GLuint droneProgram = 0;
bool angled = false;
Background beach;
Camera camera;
bool keys[256] = {}, mouseLook = false, showHud = true;
std::string shaderDirectory, capturePath;
void label(int x, int y, const char *s)
{
    glRasterPos2i(x, y);
    for (; *s; ++s)
        glutBitmapCharacter(GLUT_BITMAP_8_BY_13, *s);
}
} // namespace
namespace Renderer
{
void Initialize()
{
    glewExperimental = GL_TRUE;
    GLenum result = glewInit();
    if (result != GLEW_OK)
        throw std::runtime_error("GLEW initialization failed");
    while (glGetError() != GL_NO_ERROR)
    {
    }
    std::cout << "OpenGL: " << glGetString(GL_VERSION) << "\nGPU: " << glGetString(GL_RENDERER)
              << "\n";
    char path[MAX_PATH] = {0};
    GetModuleFileNameA(nullptr, path, MAX_PATH);
    shaderDirectory = path;
    shaderDirectory =
        shaderDirectory.substr(0, shaderDirectory.find_last_of("\\/") + 1) + "shaders/";
    if (GLEW_VERSION_2_1)
        droneProgram =
            Bloom::CreateProgram(shaderDirectory + "drone.vert", shaderDirectory + "drone.frag");
    Bloom::Initialize(Config::WindowWidth, Config::WindowHeight, shaderDirectory);
    beach.letterCell = .35f;
    beach.letterZ = -24;
    if (!beach.init())
        throw std::runtime_error("Beach background initialization failed");
    ResetCamera();
    glClearColor(.002f, .004f, .012f, 1);
}
void Resize(int w, int h)
{
    width = w > 0 ? w : 1;
    height = h > 0 ? h : 1;
    Bloom::Resize(width, height);
    beach.resize(width, height);
    glViewport(0, 0, width, height);
}
void CaptureNextFrame(const std::string &path)
{
    capturePath = path;
}
void ToggleView()
{
    angled = !angled;
}
void ResetCamera()
{
    camera = Camera();
    camera.pitch = 14;
    camera.speed = 20;
    std::fill(keys, keys + 256, false);
}
bool ReleaseMouse()
{
    if (!mouseLook)
        return false;
    mouseLook = false;
    glutSetCursor(GLUT_CURSOR_INHERIT);
    return true;
}
void MouseButton(int button, int state, int, int)
{
    if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN && !mouseLook)
    {
        mouseLook = true;
        glutSetCursor(GLUT_CURSOR_NONE);
        glutWarpPointer(width / 2, height / 2);
    }
}
void MouseMove(int x, int y)
{
    if (!mouseLook)
        return;
    int cx = width / 2, cy = height / 2;
    if (x == cx && y == cy)
        return;
    camera.look(float(x - cx), float(y - cy));
    glutWarpPointer(cx, cy);
}
bool CameraKeyDown(unsigned char key)
{
    if (key >= 'A' && key <= 'Z')
        key = key - 'A' + 'a';
    if (key == 'w' || key == 'a' || key == 's' || key == 'd' || key == 'q' || key == 'e')
    {
        keys[key] = true;
        return true;
    }
    if (key == 'c')
    {
        ResetCamera();
        return true;
    }
    if (key == 9)
    {
        if (!ReleaseMouse())
            MouseButton(GLUT_LEFT_BUTTON, GLUT_DOWN, 0, 0);
        return true;
    }
    return false;
}
void CameraKeyUp(unsigned char key, int, int)
{
    if (key >= 'A' && key <= 'Z')
        key = key - 'A' + 'a';
    keys[key] = false;
}
void UpdateCamera(double dt)
{
    camera.move(keys, float(std::max(0.0, std::min(.1, dt))));
    camera.pos.y = std::max(.5f, camera.pos.y);
    camera.pos.z = std::max(beach.shoreZ + 3, camera.pos.z);
}
void ToggleHud()
{
    showHud = !showHud;
}
// Per-scene bloom: brighter glow for the bridge, cinema roof and finale; blended during moves.
float sceneBloom(ShowPlan::Scene s)
{
    switch (s)
    {
    case ShowPlan::Finale:
        return 1.6f;
    case ShowPlan::Bridge:
        return 1.3f;
    case ShowPlan::Cinema:
        return 1.25f;
    default:
        return 1.15f;
    }
}
void Draw(const DroneFleet &fleet, bool paused, double playbackRate)
{
    {
        auto cue = ShowPlan::At(Simulation::GetTime());
        float from = sceneBloom(cue.introduction ? ShowPlan::Waves : cue.current);
        float to = sceneBloom(cue.introduction ? ShowPlan::Waves : cue.next);
        Bloom::SetSceneStrength(cue.moving ? from + (to - from) * float(cue.blend) : from);
    }
    Bloom::Begin();
    auto view = camera.view();
    auto beachProjection = camera.proj(float(width) / height);
    if (!angled)
        beach.render(float(Simulation::GetTime()), view, beachProjection, camera.pos);
    // All scenes share the front camera; V is an optional depth inspection view.
    double viewWeight = angled ? 1.0 : 0.0;
    const double cameraDistance = std::max(800.0, Transition::MaximumAbsDepth() + 200.0);
    const double nearPlane = 5.0, farPlane = cameraDistance * 2 + 1000;
    double depthExtent = 0;
    if (angled)
        for (const auto &d : fleet)
            depthExtent = std::max(depthExtent, std::abs(d.position.z));
    double hy = 95 + 20 * viewWeight + std::max(0.0, depthExtent - 61.25) * .35,
           hx = hy * width / height;
    if (hx < 72 + 20 * viewWeight)
    {
        hx = 72 + 20 * viewWeight;
        hy = hx * height / width;
    }
    GLdouble ortho[16], perspective[16], projection[16];
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-hx, hx, -hy, hy, nearPlane, farPlane);
    glGetDoublev(GL_PROJECTION_MATRIX, ortho);
    glLoadIdentity();
    glFrustum(-hx * nearPlane / cameraDistance, hx * nearPlane / cameraDistance,
              -hy * nearPlane / cameraDistance, hy * nearPlane / cameraDistance, nearPlane,
              farPlane);
    glGetDoublev(GL_PROJECTION_MATRIX, perspective);
    for (int i = 0; i < 16; ++i)
        // Match homogeneous scale so perspective develops smoothly through the transition.
        projection[i] =
            ortho[i] * (1 - viewWeight) + (perspective[i] / cameraDistance) * viewWeight;
    glLoadMatrixd(projection);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslated(0, 0, -cameraDistance);
    glRotated(9 * viewWeight, 1, 0, 0);
    glRotated(-30 * viewWeight, 0, 1, 0);
    glTranslated(0, -(90 + 15 * viewWeight), 0);
    if (!angled)
    {
        // Display transform only. Safety/kinematics use the unscaled coordinates.
        auto model = glm::translate(glm::mat4(1), glm::vec3(0, 20, -330));
        // Front artwork is a display plane, as in the original orthographic view.
        // V keeps the real simulated depth visible for inspection.
        model = glm::scale(model, glm::vec3(1.5f, 1.5f, 0));
        auto mv = view * model;
        glMatrixMode(GL_PROJECTION);
        glLoadMatrixf(glm::value_ptr(beachProjection));
        glMatrixMode(GL_MODELVIEW);
        glLoadMatrixf(glm::value_ptr(mv));
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    if (angled)
        glDisable(GL_DEPTH_TEST);
    if (droneProgram)
    {
        glUseProgram(droneProgram);
        glUniform1f(glGetUniformLocation(droneProgram, "perspectiveMix"), 1);
        glUniform1f(glGetUniformLocation(droneProgram, "cameraDistance"),
                    angled ? float(cameraDistance) : 340.f);
        glEnable(GL_POINT_SPRITE);
        glEnable(GL_VERTEX_PROGRAM_POINT_SIZE);
        glUniform1f(glGetUniformLocation(droneProgram, "pointSize"),
                    ShowPlan::At(Simulation::GetTime()).introduction ? 4.0f : 3.2f);
    }
    else
        glPointSize(3);
    glBegin(GL_POINTS);
    for (const auto &d : fleet)
    {
        if (d.light.brightness <= 0)
            continue;
        glColor4f(d.light.r, d.light.g, d.light.b, d.light.brightness);
        glVertex3d(d.position.x, d.position.y, d.position.z);
    }
    glEnd();
    glDepthMask(GL_TRUE);
    glUseProgram(0);
    glDisable(GL_POINT_SPRITE);
    glDisable(GL_VERTEX_PROGRAM_POINT_SIZE);
    glDisable(GL_BLEND);
    Bloom::End();
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, 0, height, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glColor3f(.82f, .9f, 1);
    if (showHud)
    {
        const double t = Simulation::GetTime();
        auto cue = ShowPlan::At(t);
        auto stats = Metrics::Get();
        char line[256];
        int lit = 0;
        for (const auto &d : fleet)
            if (d.light.brightness > .01f)
                ++lit;
        std::snprintf(line, sizeof(line), "BUSAN DRONE SHOW | %d DRONES / %d LIT",
                      int(fleet.size()), lit);
        label(16, height - 23, line);
        std::snprintf(line, sizeof(line), "%05.2f / %.2f s | %s | transition %.0f%% | x%.1f | %s",
                      t, ShowPlan::Duration(),
                      cue.introduction ? "50x50 GRID -> WAVES" : ShowPlan::Name(cue.current),
                      cue.blend * 100, playbackRate, paused ? "PAUSED" : "PLAY");
        label(16, height - 45, line);
        std::snprintf(line, sizeof(line),
                      "FPS %.1f | CPU check %.2f ms | candidates %d | max cell %d | %s", stats.fps,
                      stats.lastCheckMs, stats.candidates, stats.maxCell,
                      stats.cached                ? "POSE CACHED"
                      : stats.separationCertified ? "LANE CERTIFIED"
                      : stats.rowPruned           ? "ROW PRUNED"
                      : stats.columnPruned        ? "COLUMN PRUNED"
                                                  : "SWEPT GRID");
        label(16, height - 67, line);
        if (cue.moving)
        {
            std::snprintf(line, sizeof(line),
                          "GPU bloom %s / %.2f | ALL GROUPS MOVING / LIGHTS OFF | clearance 2 m",
                          Bloom::Enabled() ? "ON" : "OFF", Bloom::Strength());
        }
        else
        {
            int stage = cue.introduction ? 0 : Transition::StageAt(cue.current, t);
            int count = cue.introduction ? 0 : Transition::GetPlan(cue.current).stageCount;
            char phase[100];
            if (stage > 0 && stage <= count)
                std::snprintf(phase, sizeof(phase), "LIGHT REVEAL %d/%d", stage, count);
            else
                std::snprintf(phase, sizeof(phase), "%s",
                              cue.introduction ? "INITIAL DEPTH ROWS"
                                               : SceneMotion::Label(cue.current));
            std::snprintf(line, sizeof(line), "GPU bloom %s / %.2f | %s | clearance 2 m",
                          Bloom::Enabled() ? "ON" : "OFF", Bloom::Strength(), phase);
        }
        label(16, height - 89, line);
        label(16, 37,
              "SPACE pause | R restart | 1-6 scene | L reveal | WASD move | Q/E height | TAB mouse "
              "| C reset | F1 HUD | V view");
        label(16, 17, "Parallel movement / sequential lights. Scene previews reset state.");
    }
    if (!capturePath.empty())
    {
        std::vector<unsigned char> pixels(width * height * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glFinish();
        glReadBuffer(GL_BACK);
        glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
        std::ofstream image(capturePath, std::ios::binary);
        image << "P6\n" << width << " " << height << "\n255\n";
        for (int y = height - 1; y >= 0; --y)
            image.write(reinterpret_cast<char *>(pixels.data() + y * width * 3), width * 3);
        capturePath.clear();
    }
    glutSwapBuffers();
    Metrics::RecordFrame();
}
void Shutdown()
{
    ReleaseMouse();
    beach.cleanup();
    if (droneProgram)
    {
        glDeleteProgram(droneProgram);
        droneProgram = 0;
    }
    Bloom::Shutdown();
}
} // namespace Renderer
