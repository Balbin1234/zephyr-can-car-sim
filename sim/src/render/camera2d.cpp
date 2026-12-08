#include "render/camera2d.hpp"

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

glm::dvec2 Camera2D::halfExtent() const
{
    return glm::dvec2{viewportSize} / (2.0 * pixelsPerMeter);
}

glm::mat4 Camera2D::viewProjection() const
{
    const glm::vec2 half{halfExtent()};
    // Projection: a box of 2*half metres around the origin fills the screen.
    const glm::mat4 projection = glm::ortho(-half.x, half.x, -half.y, half.y);
    // View: move the world so the camera centre lands on the origin.
    const glm::mat4 view = glm::translate(glm::mat4{1.0f}, glm::vec3{-glm::vec2{center}, 0.0f});
    return projection * view;
}
