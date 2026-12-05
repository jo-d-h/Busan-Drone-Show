#pragma once
#include <cmath>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

struct Camera {
    glm::vec3 pos{ 0.0f, 2.0f, 8.0f };
    float yaw = -90.0f, pitch = 0.0f;
    float speed = 6.0f, sensitivity = 0.1f;

    glm::vec3 front() const {
        float y = glm::radians(yaw), p = glm::radians(pitch);
        return glm::normalize(glm::vec3(cos(y) * cos(p), sin(p), sin(y) * cos(p)));
    }
    glm::mat4 view() const { return glm::lookAt(pos, pos + front(), glm::vec3(0, 1, 0)); }
    glm::mat4 proj(float aspect) const {
        return glm::perspective(glm::radians(60.0f), aspect, 0.1f, 1000.0f);
    }
    void look(float dx, float dy) {
        yaw += dx * sensitivity;
        pitch = glm::clamp(pitch - dy * sensitivity, -89.0f, 89.0f);
    }
    void move(const bool keys[256], float dt) {
        glm::vec3 f = front(), r = glm::normalize(glm::cross(f, glm::vec3(0, 1, 0)));
        float v = speed * dt * (keys[' '] ? 3.0f : 1.0f);   // 스페이스: 가속
        if (keys['w']) pos += f * v;
        if (keys['s']) pos -= f * v;
        if (keys['d']) pos += r * v;
        if (keys['a']) pos -= r * v;
        if (keys['e']) pos.y += v;   // 상승
        if (keys['q']) pos.y -= v;   // 하강
    }
};
