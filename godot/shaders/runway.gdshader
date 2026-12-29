// Asphalt runway
shader_type spatial;

uniform float half_length = 50.0;
uniform float half_width = 5.0;
uniform vec3 lush = vec3(0.21, 0.31, 0.20);
uniform sampler2D asphalt : source_color, repeat_enable, filter_linear_mipmap_anisotropic;
uniform sampler2D mown : source_color, repeat_enable, filter_linear_mipmap_anisotropic;
varying vec2 m;

float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p) {
	vec2 i = floor(p), f = fract(p);
	vec2 u = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}
float fbm(vec2 p) {
	float a = 0.5, s = 0.0;
	for (int i = 0; i < 4; i++) { s += a * noise(p); p = p * 2.1 + 7.0; a *= 0.5; }
	return s;
}

void vertex() { m = VERTEX.xz; }

void fragment() {
	vec3 grain = mix(texture(asphalt, m / 1.3).rgb, texture(asphalt, m.yx / 4.3).rgb, 0.45) / 0.36;
	vec3 col = vec3(0.235, 0.235, 0.24) * mix(vec3(1.0), grain, 1.5);
	col *= 0.80 + 0.40 * fbm(m * 0.35);
	col = mix(col, vec3(0.33, 0.32, 0.30), smoothstep(0.55, 0.8, fbm(m * 1.7 + 30.0)) * 0.35);
	float crack = abs(fbm(m * 0.23 + 13.0) - 0.5);
	col = mix(col, vec3(0.07), (1.0 - smoothstep(0.0, 0.006, crack)) * 0.6);
	float wear = smoothstep(0.25, 0.6, fbm(m * 4.0 + 3.0));
	float edge = step(half_width - 0.45, abs(m.y)) * step(abs(m.y), half_width - 0.25);
	float dash = step(abs(m.y), 0.11) * step(fract((m.x + half_length) / 6.0), 0.5);
	float thresh = step(half_length - 2.2, abs(m.x)) * step(abs(m.x), half_length - 0.6) * step(fract(m.y / 1.0), 0.55) * step(abs(m.y), half_width - 0.8);
	float paint = max(max(edge, dash), thresh) * (0.55 + 0.45 * wear);
	col = mix(col, vec3(0.80, 0.80, 0.77), paint);
	float e = smoothstep(half_width - 0.22, half_width - 0.05, abs(m.y) + (noise(m * 2.0) - 0.5) * 0.24 + (noise(m * 23.0) - 0.5) * 0.12);
	col = mix(col, mix(texture(mown, m / 1.9).rgb, texture(mown, m / 6.7).rgb, 0.4) * lush, e);
	ALBEDO = col;
	ROUGHNESS = 0.92;
	SPECULAR = 0.25;
}
