#version 410 core
in vec3 v_Position;
flat in vec3 v_FaceColor;
uniform int u_StretchMap;
in vec3 v_Normal;
out vec4 f_Color;
uniform vec3 u_Eye;
uniform vec3 u_BaseColor;
const bool u_UseBlinn = true;

vec3 Shade(vec3 lightIntensity, vec3 lightDir, vec3 normal,
           vec3 viewDir, vec3 diffuseColor, vec3 specularColor,
           float shininess) {

    float diffuseFactor = max(dot(normal, lightDir), 0.0);

    if (diffuseFactor <= 0.0) {
        return vec3(0.0);
    }

    float specularFactor = 0.0;

    if (u_UseBlinn) {
        vec3 halfSum = lightDir + viewDir;
        float halfLength = length(halfSum);

        if (halfLength > 1e-6) {
            vec3 halfDir = halfSum / halfLength;

            float specularAngle = max(dot(normal, halfDir), 0.0);
            if (specularAngle > 0.0) {
                specularFactor = pow(specularAngle, shininess);
            }
        }
    } else {
        vec3 reflectDir = reflect(-lightDir, normal);

        float specularAngle = max(dot(reflectDir, viewDir), 0.0);
        if (specularAngle > 0.0) {
            specularFactor = pow(specularAngle, shininess);
        }
    }

    vec3 diffuse = diffuseColor * diffuseFactor;
    vec3 specular = specularColor * specularFactor;

    return lightIntensity * (diffuse + specular);
}

void main() {
    if (u_StretchMap != 0) {
        f_Color = vec4(v_FaceColor, 1.0);
        return;
    }
    vec3 normal = normalize(v_Normal);
    if (!gl_FrontFacing) normal = -normal;
    vec3 base = u_BaseColor;
    vec3 light = normalize(vec3(-0.3, 1.0, 0.6));
    vec3 lit = Shade(vec3(0.8), light, normal, normalize(u_Eye - v_Position),
                     base, vec3(0.16), 24.0);
    f_Color = vec4(0.35 * base + lit, 1.0);
}
