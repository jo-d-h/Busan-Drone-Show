#include <GL/glew.h>
#include <GL/freeglut.h>
#include <cstdio>
#include "Background.h"
#include "Camera.h" 

static Background g_bg;
static Camera g_cam;
static bool   g_keys[256] = {};
static int    g_w = 1280, g_h = 720;
static float  g_prevT = 0.0f;
static bool g_mouseLook = false;   // 시작은 해제 상태

static void display() {
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    float t = glutGet(GLUT_ELAPSED_TIME) * 0.001f;
    float dt = t - g_prevT; g_prevT = t;
    g_cam.move(g_keys, dt);
    if (g_cam.pos.y < 0.5f) g_cam.pos.y = 0.5f;   // ← 추가: 바닥(y=0) 아래로 못 내려가게

    g_cam.move(g_keys, dt);
    if (g_cam.pos.y < 0.5f) g_cam.pos.y = 0.5f;
    if (g_cam.pos.z < g_bg.shoreZ + 3.0f) g_cam.pos.z = g_bg.shoreZ + 3.0f;   // ← 추가: 해안선 앞에서 멈춤

    glm::mat4 V = g_cam.view();
    glm::mat4 P = g_cam.proj((float)g_w / g_h);
    g_bg.render(t, V, P, g_cam.pos);

    // TODO: 드론 그리기 (V, P를 그대로 넘기면 됨)
    glutSwapBuffers();
}

static void reshape(int w, int h) {
    if (h == 0) h = 1;
    glViewport(0, 0, w, h);
    g_bg.resize(w, h);
    g_w = w; g_h = h;
}

static void idle() { glutPostRedisplay(); }

static void setMouseLook(bool on) {
    g_mouseLook = on;
    glutSetCursor(on ? GLUT_CURSOR_NONE : GLUT_CURSOR_INHERIT);
    if (on) glutWarpPointer(g_w / 2, g_h / 2);
}

static void mouseClick(int button, int state, int, int) {
    if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN && !g_mouseLook)
        setMouseLook(true);          // 창을 클릭하면 캡처 시작
}

static void keyboard(unsigned char key, int, int) {
    if (key == 27) {                          // ESC: 캡처 중이면 해제, 아니면 종료
        if (g_mouseLook) setMouseLook(false);
        else glutLeaveMainLoop();
        return;
    }
    if (key == 9) { setMouseLook(!g_mouseLook); return; }   // Tab: 토글
    if (key >= 'A' && key <= 'Z') key += 32;
    g_keys[key] = true;
}

static void keyboardUp(unsigned char key, int, int) {
    if (key >= 'A' && key <= 'Z') key += 32;
    g_keys[key] = false; 
}

static void mouseMove(int x, int y) {
    if (!g_mouseLook) return;
    int cx = g_w / 2, cy = g_h / 2;
    if (x == cx && y == cy) return;          // warp으로 생긴 이벤트 무시
    g_cam.look((float)(x - cx), (float)(y - cy));
    glutWarpPointer(cx, cy);                 // 커서를 중앙에 고정
}

// ↑ / ↓ 키로 모래 비중을 실시간 조절 (마음에 드는 값을 Background.h 기본값에 적기)
static void special(int key, int, int) {
    if (key == GLUT_KEY_UP)   g_bg.shoreZ -= 1.0f;   // 바다를 더 멀리
    if (key == GLUT_KEY_DOWN) g_bg.shoreZ += 1.0f;   // 바다를 더 가까이
    if (g_bg.shoreZ < -150.0f) g_bg.shoreZ = -150.0f;
    if (g_bg.shoreZ > -35.0f)  g_bg.shoreZ = -35.0f; // 조형물보다는 뒤에 있게
    std::printf("shoreZ = %.1f\n", g_bg.shoreZ);
}

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitContextVersion(3, 3);
    glutInitContextProfile(GLUT_CORE_PROFILE);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGBA | GLUT_DEPTH);
    glutInitWindowSize(1280, 720);
    glutCreateWindow("Haeundae Night Background");
    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        std::fprintf(stderr, "GLEW 초기화 실패\n");
        return 1;
    }

    // 기존: if (!g_bg.init("haeundae.jpg")) return 1;
    if (!g_bg.init()) return 1;

    glEnable(GL_DEPTH_TEST);
    glutIgnoreKeyRepeat(1);
    glutKeyboardUpFunc(keyboardUp);
    glutPassiveMotionFunc(mouseMove);
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutIdleFunc(idle);
    glutKeyboardFunc(keyboard);
    glutSpecialFunc(special);
    glutMouseFunc(mouseClick);
    glutMotionFunc(mouseMove);
    glutMainLoop();

    g_bg.cleanup();
    return 0;
}
