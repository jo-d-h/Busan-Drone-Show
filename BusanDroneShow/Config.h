#pragma once
namespace Config
{
// World coordinates are metres. All 2500 IDs exist, even when lights are off.
const int DroneCount = 2500;
const int Columns = 50;
const double TrackSpacing = 2.5;
const double MinDistance = 2.0;
const double CellSize = 2.0;
const double FixedTimeStep = 1.0 / 60.0;
// Fixed viewing rate. Simulation coordinates and the collision time step stay unchanged.
const double PlaybackRate = 1.6;
// ShowPlan.cpp의 referenceTable은 기준 hold 길이와 점등 오프셋만 줍니다. 실제 이동·hold 시각은
// Transition::Prepare → ShowPlan::Configure가 속도·가속도 상한으로 계산합니다(전체 길이는 ShowPlan::Duration()).
// 준비: 0~0.5초 정지, 0.5~4초 기본 깊이 줄 확보. 이후 추가 깊이 우회 없음.
const double IntroHoldDuration = 0.5;
const double IntroDepthDuration = 3.5;
// 영상용 전체 드론 상한: 전환 및 장면 안 움직임, 소등 드론까지 포함.
const double MaxDroneSpeed = 50.0;
const double MaxDroneAcceleration = 30.0;
const double MaxTransitionSpeed = MaxDroneSpeed;
const double MaxTransitionAcceleration = MaxDroneAcceleration;
const double MotionSampleSeconds = .1;
const double DepartureFadeSeconds = .45;
const int SceneCount = 6;
const double ReferenceShowDuration = 90.0; // 실제 길이는 ShowPlan::Duration()에서 계산합니다.
// 장면 안 움직임. 시간은 공연 시간 기준이며 미리보기 배속과 분리됩니다.
const double MotionEaseSeconds = .85;
const double WaveAmplitude = 4.0;
const double SprayAmplitude = 5.0;
const double WavePeriod = 2.6;
const double WaveLength = 75.0;
const double GullFlapPeriod = 3.0; // 기준 주기. 상한 때문에 장면 전체가 늘어나므로 짧으면 파도까지 느려짐
const double GullWingClosing = 1.45; // 1 초과: 날개가 기준점 아래로 내려가는 날갯짓
const double GullBobAmplitude = .55;
const double BugiWavePeriod = 2.6;
const double BugiRightArmDegrees = 55.0;
const double BugiLeftArmDegrees = 10.0;
const double ShipTravelDistance = 8.0;
const double ShipBobAmplitude = .30;
const double ShipBobPeriod = 6.0;
const double FinaleMotionReference = 18.0;
const double FireworkFirstDelay = 1.5;
const double FireworkStagger = 2.5;
const double FireworkRiseSeconds = 1.5;
const double FireworkExpandSeconds = 0.9; // 확산 가속도가 피날레 길이를 결정
const double FireworkHoldSeconds = 4.5;
const double FireworkFallSeconds = 3.2;
const double FireworkFadeSeconds = 1.4;
const double FireworkLaunchHeight = 108.0; // 로고·글자 위(불꽃 기둥 아래 글자 최고 y 103.9m)에서 발사해 겹치지 않게
const double FireworkLaunchSpread = .06;
const double FireworkTrailLength = 5.5;
const double FireworkFallDistance = 9.0;
const double FinaleTextFadeStart = 14.0;
const double FinalePreviewTime = 9.0;
const int WindowWidth = 1280, WindowHeight = 720;
} // namespace Config
