// Daytime sky with clouds
shader_type sky;

uniform vec3 zenith : source_color = vec3(0.09, 0.25, 0.60);
uniform vec3 horizon : source_color = vec3(0.60, 0.73, 0.86);
uniform vec3 ground_col : source_color = vec3(0.27, 0.33, 0.25);
uniform sampler2D band : source_color, repeat_enable, filter_linear;
uniform sampler2D top : source_color, repeat_disable, filter_linear;
uniform float front = 0.200;
const float LOW = 0.5, HIGH = 47.0, TOP = 50.0;

void sky() {
	vec3 d = normalize(EYEDIR);
	float h = max(d.y, 0.0);
	vec3 col = mix(horizon, zenith, pow(h, 0.5));
	if (d.y > 0.0) {
		float up = degrees(asin(min(d.y, 1.0)));
		float t = (HIGH - up) / (HIGH - LOW);
		if (t > 0.0) {
			vec4 c = textureLod(band, vec2(atan(d.x, -d.z) / TAU + front, clamp(t, 0.001, 0.999)), 0.0);
			col = mix(col, mix(col, c.rgb, 0.70 + 0.30 * smoothstep(2.0, 12.0, up)), c.a * smoothstep(0.5, 4.0, up));
		}
		vec2 q = normalize(d.xz + vec2(1e-5)) * (90.0 - up) / TOP;
		if (dot(q, q) < 1.0) {
			vec4 c = textureLod(top, q * 0.5 + 0.5, 0.0);
			col = mix(col, c.rgb, c.a);
		}
	} else {
		col = mix(horizon, ground_col, clamp(-d.y * 10.0, 0.0, 1.0));
	}
	if (LIGHT0_ENABLED) {
		float sd = max(dot(d, LIGHT0_DIRECTION), 0.0);
		col += LIGHT0_COLOR * (smoothstep(0.9995, 0.99975, sd) * 6.0 + pow(sd, 350.0) * 0.6 + pow(sd, 6.0) * 0.10);
	}
	COLOR = col;
}
