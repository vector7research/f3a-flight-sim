// The far hills and mountains
shader_type spatial;
render_mode unshaded, cull_disabled, shadows_disabled, depth_draw_never;

uniform sampler2D hills : source_color, repeat_enable, filter_linear_mipmap;
uniform float light = 0.85;

void fragment() {
	vec4 c = texture(hills, UV);
	ALBEDO = c.rgb * light;
	ALPHA = c.a;
}
