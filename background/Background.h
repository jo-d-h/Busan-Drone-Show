#pragma once
#include <GL/glew.h>
#include <glm/glm.hpp>

// 해운대 밤 배경 (3D 장면 버전)
//  좌표계: y=0이 지면, 카메라는 +z 쪽에서 -z(바다) 방향을 본다.
//  1) 하늘 + 모래 + 바다: 풀스크린 삼각형에서 시선 방향으로 계산
//  2) HAEUNDAE 글자 조형물: 큐브로 만든 실제 3D 메시
class Background {
public:
    // 아래 세 값 중 letterCell, letterZ는 init() 호출 전에 바꿔야 적용돼요.
    float letterCell = 0.6f;     // 글자 한 칸 크기 (조형물 전체 크기)
    float letterZ = -20.0f;   // 조형물이 서 있는 z 위치
    float shoreZ = -60.0f;   // 해안선 z 위치 (더 작게 = 바다가 멀어짐), 실행 중 조절 가능

    bool init();
    void resize(int width, int height);
    void render(float timeSec, const glm::mat4& V, const glm::mat4& P,
        const glm::vec3& camPos);   // 매 프레임, 드론보다 먼저 호출
    void cleanup();

private:
    GLuint skyProgram_ = 0;   // 하늘 + 모래 + 바다
    GLuint letterProgram_ = 0;   // 글자 조형물
    GLuint vao_ = 0;   // 빈 VAO (풀스크린 삼각형용)
    GLuint letterVao_ = 0;
    GLuint letterVbo_ = 0;
    int    letterVertCount_ = 0;
    float  letterWidth_ = 1.0f;
    float  aspect_ = 16.0f / 9.0f;
};
