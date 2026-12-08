#include "render/shader.hpp"

#include <stdexcept>
#include <string>

namespace {

const char* stageName(GLenum stage)
{
    return stage == GL_VERTEX_SHADER ? "vertex" : "fragment";
}

GlShader compileStage(GLenum stage, const char* source)
{
    GlShader shader{glCreateShader(stage)};
    glShaderSource(shader.get(), 1, &source, nullptr);
    glCompileShader(shader.get());

    GLint ok = GL_FALSE;
    glGetShaderiv(shader.get(), GL_COMPILE_STATUS, &ok);
    if (ok == GL_FALSE) {
        GLint length = 0;
        glGetShaderiv(shader.get(), GL_INFO_LOG_LENGTH, &length);
        std::string log(static_cast<std::size_t>(length), '\0');
        glGetShaderInfoLog(shader.get(), length, nullptr, log.data());
        throw std::runtime_error(std::string{stageName(stage)} + " shader failed to compile:\n" +
                                 log);
    }
    return shader;
}

} // namespace

GlProgram compileProgram(const char* vertexSource, const char* fragmentSource)
{
    // The stages only need to live until linking; their handles delete them
    // when this function returns (or throws).
    const GlShader vertex   = compileStage(GL_VERTEX_SHADER, vertexSource);
    const GlShader fragment = compileStage(GL_FRAGMENT_SHADER, fragmentSource);

    GlProgram program{glCreateProgram()};
    glAttachShader(program.get(), vertex.get());
    glAttachShader(program.get(), fragment.get());
    glLinkProgram(program.get());

    GLint ok = GL_FALSE;
    glGetProgramiv(program.get(), GL_LINK_STATUS, &ok);
    if (ok == GL_FALSE) {
        GLint length = 0;
        glGetProgramiv(program.get(), GL_INFO_LOG_LENGTH, &length);
        std::string log(static_cast<std::size_t>(length), '\0');
        glGetProgramInfoLog(program.get(), length, nullptr, log.data());
        throw std::runtime_error("shader program failed to link:\n" + log);
    }

    glDetachShader(program.get(), vertex.get());
    glDetachShader(program.get(), fragment.get());
    return program;
}
