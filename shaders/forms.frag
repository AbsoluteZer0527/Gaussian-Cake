#version 330 core
// Form-library appearance is prelit linear RGB, matching the exported atlas.
in vec3 fragAlbedo;
out vec4 fragColor;
void main() {
    vec3 c = clamp(fragAlbedo, 0.0, 1.0);
    vec3 srgb = mix(c * 12.92, 1.055 * pow(c, vec3(1.0/2.4)) - 0.055, step(vec3(0.0031308), c));
    fragColor = vec4(srgb, 1.0);
}
