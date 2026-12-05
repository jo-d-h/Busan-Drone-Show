#pragma once
#include <string>
namespace Bloom
{
bool Initialize(int width, int height, const std::string &shaderDirectory);
void Resize(int width, int height);
void Begin();
void End();
void Toggle();
void Adjust(float change);
bool Enabled();
bool Available();
float Strength();
// Scene base strength (1.15 default, 1.6 for the finale). The +/- keys stay as a multiplier on it.
void SetSceneStrength(float base);
unsigned int CreateProgram(const std::string &vertex, const std::string &fragment);
void Shutdown();
} // namespace Bloom
