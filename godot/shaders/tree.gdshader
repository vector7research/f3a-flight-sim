// Trees
shader_type spatial;
render_mode specular_disabled, cull_disabled, alpha_to_coverage;

uniform sampler2D trees : source_color, repeat_disable, filter_linear_mipmap;
uniform float light = 0.72;
const vec2 CELLS = vec2(4.0, 2.0);
const float CELL = 512.0;
varying flat vec2 cell;
varying flat vec3 tint;

void vertex() {
	vec3 at = MODEL_MATRIX[3].xyz;
	vec2 size = vec2(length(MODEL_MATRIX[0].xyz), length(MODEL_MATRIX[1].xyz));
	vec3 to_eye = CAMERA_POSITION_WORLD - at;
	to_eye.y = 0.0;
	to_eye = normalize(to_eye + vec3(1e-4, 0.0, 0.0));
	vec3 side = vec3(to_eye.z, 0.0, -to_eye.x);
	vec3 w = at + side * VERTEX.x * size.x + vec3(0.0, VERTEX.y * size.y, 0.0);
	VERTEX = (inverse(MODEL_MATRIX) * vec4(w, 1.0)).xyz;
	vec3 n = normalize(vec3(0.0, 0.75, 0.0) + to_eye * 0.45 + side * (UV.x - 0.5) * 0.9);
	NORMAL = normalize((inverse(mat3(MODEL_MATRIX)) * n));
	if (INSTANCE_CUSTOM.z > 0.5) UV.x = 1.0 - UV.x;
	cell = INSTANCE_CUSTOM.xy;
	tint = COLOR.rgb;
}

void fragment() {
	float lod = ceil(textureQueryLod(trees, UV / CELLS).x);
	float margin = 0.5 * exp2(min(lod, 6.0)) / CELL;
	vec2 uv = (cell + clamp(UV, margin, 1.0 - margin)) / CELLS;
	vec4 c = texture(trees, uv);
	ALBEDO = c.rgb * tint * light;
	ALPHA = clamp(c.a * (1.0 + 0.18 * max(lod - 1.0, 0.0)), 0.0, 1.0);
	ALPHA_SCISSOR_THRESHOLD = 0.45;
	ALPHA_ANTIALIASING_EDGE = 0.30;
	ALPHA_TEXTURE_COORDINATE = UV * CELL;
	ROUGHNESS = 1.0;
}
