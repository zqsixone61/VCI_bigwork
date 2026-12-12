#version 410 core
layout(location = 0) in vec3 a_Position;
layout(location = 1) in vec3 a_Normal;
layout(location = 2) in vec3 a_FaceColor;
flat out vec3 v_FaceColor;
uniform mat4 u_View;
uniform mat4 u_Projection;
out vec3 v_Position;
out vec3 v_Normal;

void main() {
    v_Position = a_Position;
    v_FaceColor = a_FaceColor;
    v_Normal = a_Normal;
    gl_Position = u_Projection * u_View * vec4(a_Position, 1.0);
}
