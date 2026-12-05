#include "App.h"
#include "Config.h"
#include "Transition.h"
#include "ShowPlan.h"
#include "Simulation.h"
#include "Collision.h"
#include "Metrics.h"
#include "Renderer.h"
#include "Bloom.h"
#include <GL/glew.h>
#include <GL/freeglut.h>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <fstream>
#include <chrono>
#include <cmath>
#include <cstdio>
namespace Tests
{
int RunCollisionTests();
int RunBenchmark();
} // namespace Tests
namespace
{
bool paused = false, snapshot = false, smoke = false;
bool captureSequence = false;
bool cleanOutput = false;
int captureCount = 0, captureIndex = 0;
double captureStart = 0, captureStep = .25;
int smokeFrames = 0, glErrors = 0;
double submitTotal = 0;
double accumulator = 0;
const double playbackRate = Config::PlaybackRate;
bool currentPoseChecked = false, playbackCheck = false, unsafeMovement = false;
int checksRun = 0, checksReused = 0, playbackStartMs = 0;
double playbackStartTime = 0;
std::vector<double> frameIntervals;
auto previousProfileFrame = std::chrono::steady_clock::now();
int previousMs = 0;
int requestedScene = 0;
bool sceneRequested = false;
double requestedTime = -1;
void Reset(double t = 0)
{
    Simulation::Initialize(Transition::Evaluate(t), t);
    Metrics::Reset();
    currentPoseChecked = false;
    unsafeMovement = false;
    checksRun = checksReused = 0;
    accumulator = 0;
    paused = false;
    previousMs = glutGet(GLUT_ELAPSED_TIME);
}
void Display()
{
    if (captureSequence)
    {
        double t = std::min(ShowPlan::Duration(), captureStart + captureIndex * captureStep);
        Reset(t);
        paused = true;
        char path[64];
        std::snprintf(path, sizeof(path), "capture_%04d.ppm", captureIndex);
        Renderer::CaptureNextFrame(path);
    }
    if (smoke)
    {
        if (smokeFrames % 30 == 0)
        {
            Reset(ShowPlan::PreviewTime(ShowPlan::Scene(smokeFrames / 30)));
            paused = true;
        }
        if (smokeFrames % 30 == 10)
        {
            auto scene = ShowPlan::Scene(smokeFrames / 30);
            Reset(ShowPlan::HoldStart(scene) + ShowPlan::HoldDuration(scene) * .4);
            paused = true;
        }
        if (smokeFrames % 30 == 15)
        {
            // Midpoint of the transition into this scene, from the timetable.
            const auto &timing = ShowPlan::Timing(ShowPlan::Scene(smokeFrames / 30));
            Reset((timing.moveStart + timing.moveEnd) * .5);
            paused = true;
        }
        if (smokeFrames % 30 == 20)
        {
            auto w = ShowPlan::Timing(ShowPlan::Scene(smokeFrames / 30)).stages.front();
            Reset((w.start + w.end) * .5);
            paused = true;
        }
        if (smokeFrames == 50 || smokeFrames == 100)
            Bloom::Toggle();
        if (smokeFrames == 60)
            glutReshapeWindow(960, 540);
        if (smokeFrames == 120)
            glutReshapeWindow(1280, 720);
        if (smokeFrames == 80 || smokeFrames == 140)
            Renderer::ToggleView();
    }
    auto begin = std::chrono::steady_clock::now();
    if (playbackCheck)
    {
        frameIntervals.push_back(
            std::chrono::duration<double, std::milli>(begin - previousProfileFrame).count());
        previousProfileFrame = begin;
    }
    Renderer::Draw(Simulation::GetDrones(), paused, playbackRate);
    if (smoke)
    {
        submitTotal +=
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                .count();
        GLenum error;
        while ((error = glGetError()) != GL_NO_ERROR)
        {
            ++glErrors;
            std::cerr << "GL error " << error << "\n";
        }
        if (++smokeFrames >= 180)
        {
            std::ofstream report("render_smoke.txt");
            report << (glErrors == 0 && Bloom::Available() ? "PASS" : "FAIL")
                   << "\nFrames: 180\nAll six scenes, parallel moves and light reveals, bloom "
                      "toggle, resize, depth view.\nGPU bloom "
                      "available: "
                   << Bloom::Available() << "\nOpenGL errors: " << glErrors
                   << "\nMean draw+swap CPU wall time: " << submitTotal / smokeFrames
                   << " ms (includes swap waiting; not GPU-only)\n";
            report.close();
            bool ok = glErrors == 0 && Bloom::Available();
            Renderer::Shutdown();
            std::exit(ok ? 0 : 1);
        }
    }
    if (snapshot || (captureSequence && ++captureIndex >= captureCount))
    {
        Renderer::Shutdown();
        glutLeaveMainLoop();
    }
}

void Resize(int w, int h)
{
    Renderer::Resize(w, h);
}
void Keyboard(unsigned char key, int, int)
{
    if (key == 27 && Renderer::ReleaseMouse())
        return;
    if (Renderer::CameraKeyDown(key))
        return;
    if (key == 27)
    {
        Renderer::Shutdown();
        glutLeaveMainLoop();
        return;
    }
    if (key == ' ')
        paused = !paused;
    if (key == 'r' || key == 'R')
        Reset();
    if (key >= '1' && key <= '6')
    {
        Reset(ShowPlan::PreviewTime(ShowPlan::Scene(key - '1')));
        paused = true;
    }
    if (key == 'f' || key == 'F')
        Reset(ShowPlan::HoldStart(ShowPlan::Finale));
    if (key == 'l' || key == 'L')
    {
        auto cue = ShowPlan::At(Simulation::GetTime());
        auto scene = cue.introduction ? ShowPlan::Waves : cue.moving ? cue.next : cue.current;
        Reset(ShowPlan::Timing(scene).moveStart);
    }
    if (key == 'b' || key == 'B')
        Bloom::Toggle();
    if (key == '+' || key == '=')
        Bloom::Adjust(.15f);
    if (key == '-' || key == '_')
        Bloom::Adjust(-.15f);
    if (key == 'v' || key == 'V')
        Renderer::ToggleView();
    glutPostRedisplay();
}
void Timer(int)
{
    int now = glutGet(GLUT_ELAPSED_TIME);
    double elapsed = std::min(.25, (now - previousMs) / 1000.0);
    previousMs = now;
    Renderer::UpdateCamera(elapsed);
    if (!paused)
    {
        accumulator += elapsed * playbackRate;
        int updates = 0;
        while (accumulator >= Config::FixedTimeStep && updates < 5 &&
               Simulation::GetTime() < ShowPlan::Duration())
        {
            double dt =
                std::min(Config::FixedTimeStep, ShowPlan::Duration() - Simulation::GetTime());
            auto next = Simulation::CalculateNextState(dt);
            // Reuse a successful check only if every position and ID is exactly unchanged.
            // Moving intervals and every reset still go through the continuous safety checker.
            bool unchanged = next.size() == Simulation::GetDrones().size();
            const auto &previous = Simulation::GetDrones();
            for (int i = 0; unchanged && i < int(next.size()); ++i)
            {
                unchanged = previous[i].id == next[i].id &&
                            previous[i].position.x == next[i].position.x &&
                            previous[i].position.y == next[i].position.y &&
                            previous[i].position.z == next[i].position.z;
            }
            Collision::Result result;
            if (currentPoseChecked && unchanged)
            {
                Metrics::RecordCachedCheck();
                ++checksReused;
            }
            else
            {
                result = Collision::Check(previous, next);
                Metrics::RecordCheck(result);
                ++checksRun;
            }
            if (result.hasCollision)
            {
                paused = true;
                unsafeMovement = true;
                currentPoseChecked = false;
                accumulator = 0;
                std::cerr << "PAUSED: unsafe transition at " << Simulation::GetTime()
                          << " s, pairs " << result.pairs.size() << "\n";
                break;
            }
            Simulation::ApplyNextState(next, dt);
            currentPoseChecked = true;
            accumulator -= Config::FixedTimeStep;
            ++updates;
        }
        // Slow PCs: drop the backlog beyond one tick of updates so playback does not keep lagging.
        accumulator = std::min(accumulator, 5 * Config::FixedTimeStep);
        if (Simulation::GetTime() >= ShowPlan::Duration())
        {
            paused = true;
            accumulator = 0;
            std::cout << "Show completed. Press R to restart.\n";
        }
    }
    else
        accumulator = 0;
    glutPostRedisplay();
    if (playbackCheck && now - playbackStartMs >= 3000)
    {
        const double wall = (now - playbackStartMs) / 1000.0;
        const double advanced = Simulation::GetTime() - playbackStartTime;
        std::ofstream report("playback_check.txt");
        report << (advanced > 0 && !unsafeMovement ? "PASS" : "FAIL")
               << "\nRequested rate: " << playbackRate << "\nWall seconds: " << wall
               << "\nShow seconds advanced: " << advanced
               << "\nMeasured show/wall ratio: " << advanced / wall
               << "\nContinuous safety checks: " << checksRun
               << "\nUnchanged poses reused: " << checksReused
               << "\nUnsafe movement detected: " << unsafeMovement << "\n";
        if (frameIntervals.size() > 2)
        {
            // Exclude startup until the first image; measure actual frame-to-frame intervals.
            frameIntervals.erase(frameIntervals.begin());
            double total = 0;
            for (double value : frameIntervals)
                total += value;
            std::sort(frameIntervals.begin(), frameIntervals.end());
            report << "Frame intervals: " << frameIntervals.size()
                   << "\nMean frame ms: " << total / frameIntervals.size() << "\nP95 frame ms: "
                   << frameIntervals[int(std::ceil(frameIntervals.size() * .95)) - 1]
                   << "\nMax frame ms: " << frameIntervals.back()
                   << "\nMeasured average FPS: " << frameIntervals.size() * 1000.0 / total << "\n";
        }
        report.close();
        Renderer::Shutdown();
        std::exit(advanced > 0 && !unsafeMovement ? 0 : 1);
    }
    glutTimerFunc(8, Timer, 0);
}
} // namespace
namespace App
{
void Run(int argc, char *argv[])
{
    for (int i = 1; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--verify"))
            std::exit(Tests::RunCollisionTests());
        if (!std::strcmp(argv[i], "--benchmark"))
            std::exit(Tests::RunBenchmark());
        if (!std::strcmp(argv[i], "--snapshot"))
            snapshot = true;
        if (!std::strcmp(argv[i], "--playback-check"))
            playbackCheck = true;
        if (!std::strcmp(argv[i], "--smoke"))
            smoke = true;
        if (!std::strcmp(argv[i], "--clean"))
            cleanOutput = true;
        if (!std::strcmp(argv[i], "--capture-sequence"))
        {
            if (i + 3 >= argc)
                throw std::invalid_argument("--capture-sequence START STEP COUNT");
            captureSequence = true;
            captureStart = std::max(0.0, std::atof(argv[++i]));
            captureStep = std::max(.001, std::atof(argv[++i]));
            captureCount = std::max(1, std::min(3000, std::atoi(argv[++i])));
        }
        if (!std::strcmp(argv[i], "--time") && i + 1 < argc)
            requestedTime = std::max(0.0, std::atof(argv[++i]));
        if (!std::strcmp(argv[i], "--scene") && i + 1 < argc)
        {
            requestedScene = std::max(0, std::min(5, std::atoi(argv[++i]) - 1));
            sceneRequested = true;
        }
    }
    if (captureSequence && (snapshot || smoke || playbackCheck))
        throw std::invalid_argument(
            "Capture sequence cannot be combined with snapshot, smoke or playback checks");
    Transition::Prepare();
    requestedTime = std::min(ShowPlan::Duration(), requestedTime);
    captureStart = std::min(ShowPlan::Duration(), captureStart);
    int glargc = 1;
    char *glargv[] = {argv[0], nullptr};
    glutInit(&glargc, glargv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(Config::WindowWidth, Config::WindowHeight);
    glutCreateWindow("Busan Drone Show");
    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);
    Renderer::Initialize();
    if (cleanOutput)
        Renderer::ToggleHud();
    Renderer::Resize(Config::WindowWidth, Config::WindowHeight);
    Reset(requestedTime >= 0 ? requestedTime
          : playbackCheck    ? 10.5
          : sceneRequested   ? ShowPlan::PreviewTime(ShowPlan::Scene(requestedScene))
                             : 0.0);
    playbackStartMs = glutGet(GLUT_ELAPSED_TIME);
    playbackStartTime = Simulation::GetTime();
    previousProfileFrame = std::chrono::steady_clock::now();
    frameIntervals.reserve(1000);
    if (snapshot)
    {
        paused = true;
        Renderer::CaptureNextFrame(
            requestedTime >= 0 ? "intro_time_" + std::to_string(int(requestedTime)) + ".ppm"
            : sceneRequested   ? "scene_" + std::to_string(requestedScene + 1) + ".ppm"
                               : "intro_grid.ppm");
    }
    glutDisplayFunc(Display);
    glutReshapeFunc(Resize);
    glutKeyboardFunc(Keyboard);
    glutKeyboardUpFunc(Renderer::CameraKeyUp);
    glutMouseFunc(Renderer::MouseButton);
    glutMotionFunc(Renderer::MouseMove);
    glutPassiveMotionFunc(Renderer::MouseMove);
    glutSpecialFunc(
        [](int key, int, int)
        {
            if (key == GLUT_KEY_F1)
                Renderer::ToggleHud();
        });
    glutIgnoreKeyRepeat(1);
    glutTimerFunc(8, Timer, 0);
    std::cout << "2500 drones / " << ShowPlan::Duration() << " simulation seconds / fixed x"
              << playbackRate << " / " << ShowPlan::Duration() / playbackRate
              << " viewing seconds. SPACE pause, R restart, 1-6 scene preview, B bloom, "
                 "+/- strength, V depth view.\n";
    glutMainLoop();
}
} // namespace App
