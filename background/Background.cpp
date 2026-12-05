#include "Background.h"
#include <cstdio>
#include <vector>

namespace {

    // ---------------- 하늘 + 모래 + 바다 ----------------
    const char* kSkyVert = R"GLSL(
#version 330 core
out vec2 vNDC;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    vNDC = p * 2.0 - 1.0;
    gl_Position = vec4(vNDC, 0.0, 1.0);
}
)GLSL";

    const char* kSkyFrag = R"GLSL(
#version 330 core
in vec2 vNDC;
out vec4 fragColor;

uniform mat4  uInvVPRot;    // inverse(P * V의 회전 부분)
uniform vec3  uCamPos;
uniform float uTime;
uniform float uShoreZ;      // 해안선 z
uniform vec2  uGlowCenter;  // 조형물 조명이 번지는 중심 (x, z)
uniform vec2  uGlowSize;    // 번지는 범위 (x, z)

float hash(vec3 p) {
    p = fract(p * 0.3183099 + 0.1);
    p *= 17.0;
    return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}

vec3 stars(vec3 dir) {
    vec3 p = dir * 100.0;
    vec3 cell = floor(p);
    vec3 f = fract(p);
    float r = hash(cell);
    if (r < 0.85) return vec3(0.0);
    vec3 c = vec3(hash(cell + 1.7), hash(cell + 9.2), hash(cell + 4.3));
    float d = length(f - c);
    float size = mix(0.08, 0.22, hash(cell + 3.1));
    float tw = 0.65 + 0.35 * sin(uTime * (1.0 + 3.0 * hash(cell + 5.5)) + r * 50.0);
    return vec3(0.8, 0.85, 1.0) * (1.0 - smoothstep(0.0, size, d)) * tw;
}

vec3 moonDirection() { return normalize(vec3(0.8, 0.75, -1.0)); }

vec3 moon(vec3 dir, vec3 md) {
    float c = dot(dir, md);
    float disc = smoothstep(0.99935, 0.99945, c);
    float halo = exp(-(1.0 - c) * 150.0) * 0.35 + exp(-(1.0 - c) * 25.0) * 0.06;
    return vec3(1.0, 0.97, 0.88) * disc * 1.6 + vec3(0.55, 0.68, 1.0) * halo;
}

void main() {
    vec4 w = uInvVPRot * vec4(vNDC, 1.0, 1.0);
    vec3 dir = normalize(w.xyz / w.w);
    vec3 md = moonDirection();

    vec3 haze    = vec3(0.050, 0.080, 0.140);   // 수평선 바로 위 (연한 청색 안개)
    vec3 horizon = vec3(0.012, 0.020, 0.045);
    vec3 zenith  = vec3(0.000, 0.002, 0.010);
    vec3 seaFar  = vec3(0.020, 0.040, 0.075);   // 먼 바다 (하늘 안개보다 어둡게 -> 수평선이 보임)
    vec3 seaNear = vec3(0.006, 0.018, 0.040);   // 가까운 바다
    vec3 col;

    if (dir.y >= 0.0) {
        vec3 base = mix(horizon, zenith, pow(dir.y, 0.5));
        col = mix(haze, base, smoothstep(0.0, 0.10, dir.y));
        float cm = dot(dir, md);
        float starFade = 1.0 - clamp(exp(-(1.0 - cm) * 25.0) * 6.0, 0.0, 1.0);
        col += stars(dir) * smoothstep(0.02, 0.25, dir.y) * starFade;
        col += moon(dir, md);
    } else {
        // 시선이 y=0 평면과 만나는 점
        float t = -uCamPos.y / dir.y;
        vec3 hit = uCamPos + dir * t;
        float fogK = exp(-t * 0.006);

        // 물결치는 해안선: d > 0 모래, d < 0 바다
        float shore = uShoreZ
                    + 1.2 * sin(hit.x * 0.12 + uTime * 0.25)
                    + 0.6 * sin(hit.x * 0.35 - uTime * 0.40);
        float d = hit.z - shore;

        // ---- 모래 ----
        vec3 sand = vec3(0.32, 0.28, 0.22);
        float grain = 0.85 + 0.3 * hash(vec3(floor(hit.xz * 8.0), 0.0));
        sand *= mix(1.0, grain, fogK);
        float wet = 1.0 - smoothstep(0.0, 5.0, d);          // 물가는 젖어서 어둡게
        sand *= mix(1.0, 0.5, wet);
        vec2 g = (hit.xz - uGlowCenter) / uGlowSize;         // 조형물의 붉은 빛이 모래에 번짐
        sand += vec3(0.35, 0.03, 0.02) * exp(-dot(g, g)) * 0.5;
        float foam = (1.0 - smoothstep(0.0, 1.2, abs(d - 0.4))) // 해안선의 거품 띠
                   * (0.6 + 0.4 * sin(hit.x * 2.5 + uTime * 1.5));
        sand += vec3(0.30, 0.33, 0.38) * foam;

        // ---- 바다 ----
        float farK = 1.0 - exp(-t * 0.010);
        vec3 sea = mix(seaNear, seaFar, farK);
        float ripple = sin(hit.x * 0.9 + uTime * 0.8) * sin(hit.z * 0.7 - uTime * 1.1);
        sea += vec3(0.010, 0.020, 0.035) * ripple * ripple * (1.0 - farK);
        float gl = hash(vec3(floor(hit.xz * 3.0), floor(uTime * 2.0)));   // 물 위 반짝임
        sea += vec3(0.5, 0.6, 0.8) * step(0.995, gl) * (1.0 - farK) * 0.25;
        
        vec2 az  = normalize(dir.xz);
        vec2 maz = normalize(md.xz);
        float column = exp(-(1.0 - dot(az, maz)) * mix(500.0, 2500.0, farK));
        float shimmer = 0.5 + 0.5 * sin(hit.z * 1.3 + uTime * 2.0 + 4.0 * sin(hit.x * 0.5 + uTime * 0.7));
        sea += vec3(0.75, 0.80, 0.90) * column * shimmer * shimmer * 0.5;

        // ---- 합성 ----
        float isLand = smoothstep(-0.3, 0.3, d);
        vec3 land = mix(seaFar, sand, fogK);                 // 먼 모래는 어둡게 사라짐
        col = mix(sea, land, isLand);
    }
    fragColor = vec4(col, 1.0);
}
)GLSL";

    // ---------------- 글자 조형물 ----------------
    const char* kLetterVert = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;
uniform mat4 uVP;
out vec3 vN;
out vec3 vPos;
void main() {
    vN = aNrm;
    vPos = aPos;
    gl_Position = uVP * vec4(aPos, 1.0);
}
)GLSL";

    const char* kLetterFrag = R"GLSL(
#version 330 core
in vec3 vN;
in vec3 vPos;
out vec4 fragColor;
uniform vec3 uCamPos;
void main() {
    vec3 n = normalize(vN);
    vec3 base = vec3(0.90, 0.06, 0.05);

    // 간판처럼 정면은 밝게, 윗면은 중간, 옆면은 어둡게
    float lit = 0.80 * max(n.z, 0.0) + 0.45 * max(n.y, 0.0)
              + 0.30 * abs(n.x)      + 0.15 * max(-n.z, 0.0);
    vec3 col = base * lit;

    // 가장자리 쪽이 살짝 밝게 빛나는 느낌
    vec3 v = normalize(uCamPos - vPos);
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    col += vec3(1.0, 0.30, 0.20) * rim * 0.25;
    fragColor = vec4(col, 1.0);
}
)GLSL";

    // 5x7 블록 글자
    struct Glyph { char c; const char* rows[7]; };
    const Glyph kGlyphs[] = {
        {'H', {"X...X","X...X","X...X","XXXXX","X...X","X...X","X...X"}},
        {'A', {".XXX.","X...X","X...X","XXXXX","X...X","X...X","X...X"}},
        {'E', {"XXXXX","X....","X....","XXXX.","X....","X....","XXXXX"}},
        {'U', {"X...X","X...X","X...X","X...X","X...X","X...X",".XXX."}},
        {'N', {"X...X","XX..X","X.X.X","X.X.X","X..XX","X...X","X...X"}},
        {'D', {"XXXX.","X...X","X...X","X...X","X...X","X...X","XXXX."}},
    };

    const Glyph* findGlyph(char c) {
        for (const Glyph& g : kGlyphs) if (g.c == c) return &g;
        return nullptr;
    }

    // 글자를 큐브로 쌓아 정점(위치3 + 법선3)을 만든다. 이웃 칸이 막힌 면은 만들지 않는다.
    std::vector<float> buildLetters(float cell, float z, float& totalWidth) {
        const char* text = "HAEUNDAE";
        const int n = 8;
        const int advance = 6;                       // 글자 5칸 + 간격 1칸
        totalWidth = (n * advance - 1) * cell;
        float startX = -totalWidth * 0.5f;
        float depth = cell * 1.5f;
        float zf = z + depth * 0.5f;                 // 앞면 (카메라 쪽, +z)
        float zb = z - depth * 0.5f;                 // 뒷면

        std::vector<float> v;
        auto pushV = [&](glm::vec3 p, glm::vec3 nrm) {
            v.push_back(p.x); v.push_back(p.y); v.push_back(p.z);
            v.push_back(nrm.x); v.push_back(nrm.y); v.push_back(nrm.z);
            };
        auto quad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec3 nrm) {
            pushV(a, nrm); pushV(b, nrm); pushV(c, nrm);
            pushV(a, nrm); pushV(c, nrm); pushV(d, nrm);
            };

        for (int i = 0; i < n; ++i) {
            const Glyph* g = findGlyph(text[i]);
            if (!g) continue;
            auto on = [&](int r, int c) {
                return r >= 0 && r < 7 && c >= 0 && c < 5 && g->rows[r][c] == 'X';
                };
            for (int r = 0; r < 7; ++r) {
                for (int c = 0; c < 5; ++c) {
                    if (!on(r, c)) continue;
                    float x0 = startX + (i * advance + c) * cell, x1 = x0 + cell;
                    float y1 = (7 - r) * cell, y0 = y1 - cell;

                    quad({ x0,y0,zf }, { x1,y0,zf }, { x1,y1,zf }, { x0,y1,zf }, { 0,0,1 });    // 앞
                    quad({ x1,y0,zb }, { x0,y0,zb }, { x0,y1,zb }, { x1,y1,zb }, { 0,0,-1 });   // 뒤
                    if (!on(r, c + 1)) quad({ x1,y0,zf }, { x1,y0,zb }, { x1,y1,zb }, { x1,y1,zf }, { 1,0,0 });    // 오른쪽
                    if (!on(r, c - 1)) quad({ x0,y0,zb }, { x0,y0,zf }, { x0,y1,zf }, { x0,y1,zb }, { -1,0,0 });   // 왼쪽
                    if (!on(r - 1, c)) quad({ x0,y1,zf }, { x1,y1,zf }, { x1,y1,zb }, { x0,y1,zb }, { 0,1,0 });    // 위
                    if (!on(r + 1, c)) quad({ x0,y0,zb }, { x1,y0,zb }, { x1,y0,zf }, { x0,y0,zf }, { 0,-1,0 });   // 아래
                }
            }
        }
        return v;
    }

    GLuint compile(GLenum type, const char* src) {
        GLuint s = glCreateShader(type);
        glShaderSource(s, 1, &src, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[1024];
            glGetShaderInfoLog(s, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[Background] shader compile error:\n%s\n", log);
        }
        return s;
    }

    GLuint makeProgram(const char* vsrc, const char* fsrc) {
        GLuint vs = compile(GL_VERTEX_SHADER, vsrc);
        GLuint fs = compile(GL_FRAGMENT_SHADER, fsrc);
        GLuint prog = glCreateProgram();
        glAttachShader(prog, vs);
        glAttachShader(prog, fs);
        glLinkProgram(prog);
        GLint ok = 0;
        glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[1024];
            glGetProgramInfoLog(prog, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[Background] link error:\n%s\n", log);
            glDeleteProgram(prog);
            prog = 0;
        }
        glDeleteShader(vs);
        glDeleteShader(fs);
        return prog;
    }

} // namespace

bool Background::init() {
    skyProgram_ = makeProgram(kSkyVert, kSkyFrag);
    letterProgram_ = makeProgram(kLetterVert, kLetterFrag);
    if (!skyProgram_ || !letterProgram_) return false;

    // core profile은 VAO가 반드시 필요 (풀스크린 삼각형용 빈 VAO)
    glGenVertexArrays(1, &vao_);

    // 글자 메시
    std::vector<float> verts = buildLetters(letterCell, letterZ, letterWidth_);
    letterVertCount_ = static_cast<int>(verts.size() / 6);

    glGenVertexArrays(1, &letterVao_);
    glGenBuffers(1, &letterVbo_);
    glBindVertexArray(letterVao_);
    glBindBuffer(GL_ARRAY_BUFFER, letterVbo_);
    glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(float), verts.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return true;
}

void Background::resize(int width, int height) {
    if (height < 1) height = 1;
    aspect_ = static_cast<float>(width) / static_cast<float>(height);
}

void Background::render(float timeSec, const glm::mat4& V, const glm::mat4& P,
    const glm::vec3& camPos) {
    GLboolean depthWasOn = glIsEnabled(GL_DEPTH_TEST);
    GLboolean cullWasOn = glIsEnabled(GL_CULL_FACE);

    // ---- 1) 하늘 + 모래 + 바다 (깊이 없이 가장 먼저) ----
    glDisable(GL_DEPTH_TEST);
    glm::mat4 invVPRot = glm::inverse(P * glm::mat4(glm::mat3(V)));   // 이동 제거, 회전만
    glUseProgram(skyProgram_);
    glUniformMatrix4fv(glGetUniformLocation(skyProgram_, "uInvVPRot"), 1, GL_FALSE, &invVPRot[0][0]);
    glUniform3f(glGetUniformLocation(skyProgram_, "uCamPos"), camPos.x, camPos.y, camPos.z);
    glUniform1f(glGetUniformLocation(skyProgram_, "uTime"), timeSec);
    glUniform1f(glGetUniformLocation(skyProgram_, "uShoreZ"), shoreZ);
    glUniform2f(glGetUniformLocation(skyProgram_, "uGlowCenter"), 0.0f, letterZ + 5.0f);
    glUniform2f(glGetUniformLocation(skyProgram_, "uGlowSize"), letterWidth_ * 0.7f, 7.0f);
    glBindVertexArray(vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    // ---- 2) 글자 조형물 ----
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glm::mat4 VP = P * V;
    glUseProgram(letterProgram_);
    glUniformMatrix4fv(glGetUniformLocation(letterProgram_, "uVP"), 1, GL_FALSE, &VP[0][0]);
    glUniform3f(glGetUniformLocation(letterProgram_, "uCamPos"), camPos.x, camPos.y, camPos.z);
    glBindVertexArray(letterVao_);
    glDrawArrays(GL_TRIANGLES, 0, letterVertCount_);

    // 상태 원복: 뒤에 그려지는 드론 쪽에 영향이 없도록
    glBindVertexArray(0);
    glUseProgram(0);
    if (cullWasOn)  glEnable(GL_CULL_FACE);
    if (depthWasOn) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
}

void Background::cleanup() {
    if (letterVbo_)     glDeleteBuffers(1, &letterVbo_);
    if (letterVao_)     glDeleteVertexArrays(1, &letterVao_);
    if (vao_)           glDeleteVertexArrays(1, &vao_);
    if (skyProgram_)    glDeleteProgram(skyProgram_);
    if (letterProgram_) glDeleteProgram(letterProgram_);
    letterVbo_ = letterVao_ = vao_ = skyProgram_ = letterProgram_ = 0;
}
