$FG_GLSL_VERSION

// The cockpit screen, in the HDR forward pass: shows a render view's texture (/sim/rendering/render-views, a FlightGear with the render-view patch).
// For the effect Models/Effects/RenderView/al3-screen (fdm/renderviews.py); written by hand.
//   mode 2  a camera: the texture at the screen's texture coordinates
//   mode 3  the mirror's camera: the same, flipped left to right as a mirror reads, cut top and bottom to the screen's shape if its picture is taller
//   mode 4  the FLIR camera: a picture that is a display's grey levels already (the thermal sensor's own picture, written as the code values the
//           eyepiece would show), lit by the screen itself: it is no scene, so it is not exposed as the main view's scene is, but shown at the
//           brightness of a display (render_view_gain, 1 is a display's white), with the turret's symbology over it

in VS_OUT {
    float flogz;
    vec2 texcoord;
    vec3 vertex_normal;
    vec3 view_vector;
    vec4 material_color;
    vec4 ap_color;
} fs_in;

uniform sampler2D render_view_tex;
uniform sampler2D symbology_tex;            // mode 4: the FLIR's symbology (Nasal/flir_symbology.nas, a Canvas: colour over transparent black)
uniform int render_view_mode;
uniform float render_view_gain;             // the screen's brightness
uniform float screen_aspect;                // the screen's height over its width
uniform float exposure_compensation;

const float SCREEN_WHITE = 1.5;

// exposure.glsl
vec3 apply_exposure(vec3 color);
// logarithmic_depth.glsl
float logdepth_encode(float z);
// forward_pack.glsl
void forward_pack(vec4 color, float flogz);

void main()
{
    vec2 uv = fs_in.texcoord;
    if (render_view_mode == 3) {
        vec2 size = vec2(textureSize(render_view_tex, 0));
        uv = vec2(1.0 - uv.x, 0.5 + (uv.y - 0.5) * screen_aspect * size.x / size.y);
    }
    vec3 color;
    if (render_view_mode == 4) {
        // the code values of a display (sRGB) to the light they stand for. The scene around is exposed for the cockpit, and the tone mapping that follows
        // takes the picture's white to about 0.8: 1.5 of the pre-exposed light gives a white that reads as one beside the sunlit instruments
        vec3 code = clamp(textureLod(render_view_tex, clamp(uv, 0.0, 1.0), 0.0).rgb, 0.0, 1.0);
        // the symbology goes over the picture as a video overlay does, in code values. The Canvas draws over transparent black, so its colour is
        // already weighted by its cover (alpha). A dark edge one screen pixel wide (at least a texel and a half) keeps the green readable over white
        vec4 symbol = texture(symbology_tex, uv);
        vec2 sym_size = vec2(textureSize(symbology_tex, 0));
        vec2 step_x = vec2(max(length(dFdx(uv)), 1.5 / sym_size.x), 0.0);
        vec2 step_y = vec2(0.0, max(length(dFdy(uv)), 1.5 / sym_size.y));
        float edge = max(max(texture(symbology_tex, uv + step_x).a, texture(symbology_tex, uv - step_x).a),
                         max(texture(symbology_tex, uv + step_y).a, texture(symbology_tex, uv - step_y).a));
        code = code * (1.0 - 0.75 * edge) * (1.0 - symbol.a) + symbol.rgb;
        vec3 light = mix(code / 12.92, pow((code + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), code));
        color = light * render_view_gain * SCREEN_WHITE;
    } else {
        // the render view is pre-exposed by the exposure compensation alone (its automatic exposure stays 0 EV): take that off, and expose it as the main view
        vec3 radiance = textureLod(render_view_tex, clamp(uv, 0.0, 1.0), 0.0).rgb / exp2(exposure_compensation);
        color = apply_exposure(radiance * render_view_gain);
    }

    forward_pack(vec4(color, 1.0), fs_in.flogz);
    gl_FragDepth = logdepth_encode(fs_in.flogz);
}
