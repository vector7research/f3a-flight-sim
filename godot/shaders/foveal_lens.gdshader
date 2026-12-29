// Foveal lens
shader_type canvas_item;

uniform sampler2D screen_tex : hint_screen_texture, filter_linear_mipmap;
uniform sampler2D detail_tex : filter_linear;
uniform vec2 screen_px;
uniform vec2 center_px;
uniform float mag = 1.0;
uniform float r0 = 80.0;
uniform float r1 = 200.0;
uniform float detail_half = 20.0;

float source_radius(float r) {
	if (r <= r0) return r / mag;
	if (r >= r1) return r;
	float L = r1 - r0;
	float t = (r - r0) / L;
	float t2 = t * t, t3 = t2 * t;
	return (2.0 * t3 - 3.0 * t2 + 1.0) * (r0 / mag)
		+ (t3 - 2.0 * t2 + t) * (L / mag)
		+ (-2.0 * t3 + 3.0 * t2) * r1
		+ (t3 - t2) * L;
}

void fragment() {
	vec2 d = SCREEN_UV * screen_px - center_px;
	float r = length(d);
	vec2 dir = r > 1e-4 ? d / r : vec2(0.0);
	float rs = source_radius(r);
	vec2 off = dir * rs;
	vec4 wide = textureLod(screen_tex, (center_px + off) / screen_px, 0.0);
	vec2 duv = vec2(0.5) + off / (2.0 * detail_half);
	vec4 fine = texture(detail_tex, duv);
	float w = 1.0 - smoothstep(0.82 * detail_half, 0.97 * detail_half, rs);
	COLOR = vec4(mix(wide.rgb, fine.rgb, w), 1.0);
}
