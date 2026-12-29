// Mown grass, meadow and farmland
shader_type spatial;
render_mode specular_disabled;

uniform sampler2D mown : source_color, repeat_enable, filter_linear_mipmap_anisotropic;
uniform sampler2D meadow : source_color, repeat_enable, filter_linear_mipmap_anisotropic;
uniform sampler2D land : source_color, repeat_enable, filter_linear_mipmap_anisotropic;
uniform vec3 lush = vec3(0.21, 0.31, 0.20);
varying vec3 wp;

float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) {
	vec2 i = floor(p), f = fract(p);
	vec2 u = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}
float fbm(vec2 p) {
	float a = 0.5, s = 0.0;
	for (int i = 0; i < 4; i++) { s += a * noise(p); p = p * 2.07 + 11.0; a *= 0.5; }
	return s;
}

void vertex() { wp = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz; }

void fragment() {
	vec2 p = wp.xz;
	float d = length(p - CAMERA_POSITION_WORLD.xz);
	float r = length(p);
	vec2 q = mat2(vec2(0.80, 0.60), vec2(-0.60, 0.80)) * p;
	vec3 grass = mix(texture(mown, p / 1.9).rgb, texture(mown, q / 6.7).rgb, 0.40);
	grass = mix(grass, texture(mown, q / 6.7).rgb * 0.5 + texture(mown, p / 47.0).rgb * 0.5, smoothstep(15.0, 90.0, d) * 0.6);
	vec3 tall = mix(texture(meadow, q / 3.1).rgb, texture(meadow, p / 11.0).rgb, 0.4) * vec3(0.72, 0.86, 0.72);
	float big = fbm(p * 0.012);
	float mid = fbm(p * 0.11 + 40.0);
	float dry = smoothstep(0.56, 0.82, fbm(p * 0.035 + 90.0)) * 0.28;
	float a = atan(p.x, -p.y);
	float ring = 620.0 + 140.0 * sin(a * 2.0 + 1.0) + 60.0 * sin(a * 5.0);
	float rough = smoothstep(ring - 190.0, ring - 40.0, r + (mid - 0.5) * 60.0);
	vec3 col = mix(grass, tall, max(dry, rough * 0.40));
	col *= 0.80 + 0.45 * (big * 0.6 + mid * 0.4);
	float wood = 1.0 - smoothstep(1.0, 1.25, sin(a * 3.0 + 0.7) + sin(a * 7.0) * 0.5);
	col *= 1.0 - 0.45 * wood * smoothstep(ring - 14.0, ring - 2.0, r) * (1.0 - smoothstep(ring + 70.0, ring + 110.0, r));
	float field = 1.0 - smoothstep(180.0, 320.0, r);
	float stripe = smoothstep(0.42, 0.58, abs(fract(p.y / 9.0) - 0.5) * 2.0);
	col *= 1.0 + (stripe - 0.5) * 0.12 * field;
	vec3 fields = texture(land, q / 1150.0).rgb * vec3(1.55, 1.15, 1.05) * (0.85 + 0.3 * fbm(p * 0.05));
	col = mix(col, fields, smoothstep(ring + 40.0, ring + 120.0, r));
	ALBEDO = col * lush;
	ROUGHNESS = 1.0;
}
