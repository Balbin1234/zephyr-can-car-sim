#pragma once

#include "render/gl_handle.hpp"

// Compiles and links a vertex + fragment shader pair. Throws
// std::runtime_error with the driver's info log if either step fails.
GlProgram compileProgram(const char* vertexSource, const char* fragmentSource);
