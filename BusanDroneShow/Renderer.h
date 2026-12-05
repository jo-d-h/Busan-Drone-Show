#pragma once
#include "Types.h"
#include <string>
namespace Renderer
{
void Initialize();
void Resize(int width, int height);
void Draw(const DroneFleet &drones, bool paused, double playbackRate);
void ToggleView();
void CaptureNextFrame(const std::string &path);
void Shutdown();
bool CameraKeyDown(unsigned char key);
void CameraKeyUp(unsigned char key, int, int);
void UpdateCamera(double wallSeconds);
void ResetCamera();
void MouseButton(int button, int state, int x, int y);
void MouseMove(int x, int y);
bool ReleaseMouse();
void ToggleHud();
} // namespace Renderer
