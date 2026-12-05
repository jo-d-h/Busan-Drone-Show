#include "Bloom.h"
#include <GL/glew.h>
#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <algorithm>
namespace
{
GLuint sceneFbo = 0, sceneTexture = 0, pingFbo[2] = {0, 0}, pingTexture[2] = {0, 0}, blur = 0,
       composite = 0;
int width = 1, height = 1, bw = 1, bh = 1;
GLuint sceneDepth = 0;
bool ready = false, enabled = true;
float strength = 1.15f;
const float defaultStrength = 1.15f;
float sceneStrength = 1.15f;
std::string read(const std::string &path)
{
    std::ifstream f(path);
    if (!f)
        throw std::runtime_error("Cannot open shader: " + path);
    std::ostringstream o;
    o << f.rdbuf();
    return o.str();
}
GLuint compile(GLenum type, const std::string &path)
{
    std::string text = read(path);
    const char *p = text.c_str();
    GLuint id = glCreateShader(type);
    glShaderSource(id, 1, &p, nullptr);
    glCompileShader(id);
    GLint ok = 0;
    glGetShaderiv(id, GL_COMPILE_STATUS, &ok);
    if (!ok)
    {
        char log[4096] = {0};
        glGetShaderInfoLog(id, sizeof(log), nullptr, log);
        glDeleteShader(id);
        throw std::runtime_error(path + ": " + log);
    }
    return id;
}
void quad()
{
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0);
    glVertex2f(-1, -1);
    glTexCoord2f(1, 0);
    glVertex2f(1, -1);
    glTexCoord2f(1, 1);
    glVertex2f(1, 1);
    glTexCoord2f(0, 1);
    glVertex2f(-1, 1);
    glEnd();
}
void target(GLuint &fbo, GLuint &texture, int w, int h)
{
    if (!fbo)
        glGenFramebuffers(1, &fbo);
    if (!texture)
        glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("HDR framebuffer incomplete");
}
} // namespace
namespace Bloom
{
unsigned int CreateProgram(const std::string &v, const std::string &f)
{
    GLuint vs = compile(GL_VERTEX_SHADER, v), fs = 0, program = 0;
    try
    {
        fs = compile(GL_FRAGMENT_SHADER, f);
        program = glCreateProgram();
        glAttachShader(program, vs);
        glAttachShader(program, fs);
        glLinkProgram(program);
        GLint ok = 0;
        glGetProgramiv(program, GL_LINK_STATUS, &ok);
        if (!ok)
        {
            char log[4096] = {0};
            glGetProgramInfoLog(program, sizeof(log), nullptr, log);
            throw std::runtime_error(log);
        }
    }
    catch (...)
    {
        glDeleteShader(vs);
        if (fs)
            glDeleteShader(fs);
        if (program)
            glDeleteProgram(program);
        throw;
    }
    glDeleteShader(vs);
    glDeleteShader(fs);
    return program;
}
bool Initialize(int w, int h, const std::string &dir)
{
    if (!GLEW_VERSION_2_1 || !(GLEW_VERSION_3_0 || GLEW_ARB_framebuffer_object))
    {
        std::cerr << "GPU bloom unavailable: OpenGL FBO support missing.\n";
        return false;
    }
    try
    {
        blur = CreateProgram(dir + "fullscreen.vert", dir + "blur.frag");
        composite = CreateProgram(dir + "fullscreen.vert", dir + "composite.frag");
        ready = true;
        Resize(w, h);
        return true;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Bloom initialization: " << e.what() << "\n";
        Shutdown();
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        return false;
    }
}
void Resize(int w, int h)
{
    width = std::max(1, w);
    height = std::max(1, h);
    bw = std::max(1, width / 2);
    bh = std::max(1, height / 2);
    if (!ready)
        return;
    target(sceneFbo, sceneTexture, width, height);
    if (!sceneDepth)
        glGenRenderbuffers(1, &sceneDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, sceneDepth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, sceneDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("HDR scene depth buffer incomplete");
    for (int i = 0; i < 2; ++i)
        target(pingFbo[i], pingTexture[i], bw, bh);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}
void Begin()
{
    if (ready)
        glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo);
    glViewport(0, 0, width, height);
    glClearColor(.002f, .004f, .012f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}
void End()
{
    if (!ready)
        return;
    glDisable(GL_BLEND);
    glDisable(GL_DEPTH_TEST);
    glActiveTexture(GL_TEXTURE0);
    GLuint source = sceneTexture;
    if (enabled)
    {
        glUseProgram(blur);
        glUniform1i(glGetUniformLocation(blur, "sourceTexture"), 0);
        for (int pass = 0; pass < 6; ++pass)
        {
            int targetIndex = pass % 2;
            glBindFramebuffer(GL_FRAMEBUFFER, pingFbo[targetIndex]);
            glViewport(0, 0, bw, bh);
            glBindTexture(GL_TEXTURE_2D, source);
            glUniform2f(glGetUniformLocation(blur, "direction"), pass % 2 == 0 ? 1.0f / bw : 0,
                        pass % 2 == 1 ? 1.0f / bh : 0);
            glUniform1i(glGetUniformLocation(blur, "brightPass"), pass == 0 ? 1 : 0);
            quad();
            source = pingTexture[targetIndex];
        }
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, width, height);
    glUseProgram(composite);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, sceneTexture);
    glUniform1i(glGetUniformLocation(composite, "sceneTexture"), 0);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, source);
    glUniform1i(glGetUniformLocation(composite, "bloomTexture"), 1);
    glUniform1f(glGetUniformLocation(composite, "strength"),
                enabled ? strength * sceneStrength / defaultStrength : 0);
    quad();
    glUseProgram(0);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, 0);
}
void Toggle()
{
    enabled = !enabled;
}
void Adjust(float d)
{
    strength = std::max(0.f, std::min(4.f, strength + d));
}
bool Enabled()
{
    return ready && enabled;
}
bool Available()
{
    return ready;
}
float Strength()
{
    return strength;
}
void SetSceneStrength(float base)
{
    sceneStrength = std::max(0.f, base);
}
void Shutdown()
{
    if (sceneDepth)
        glDeleteRenderbuffers(1, &sceneDepth);
    sceneDepth = 0;
    if (blur)
        glDeleteProgram(blur);
    if (composite)
        glDeleteProgram(composite);
    if (sceneFbo)
        glDeleteFramebuffers(1, &sceneFbo);
    if (sceneTexture)
        glDeleteTextures(1, &sceneTexture);
    glDeleteFramebuffers(2, pingFbo);
    glDeleteTextures(2, pingTexture);
    sceneFbo = sceneTexture = blur = composite = 0;
    pingFbo[0] = pingFbo[1] = pingTexture[0] = pingTexture[1] = 0;
    ready = false;
}
} // namespace Bloom
