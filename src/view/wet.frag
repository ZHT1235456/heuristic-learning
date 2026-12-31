uniform vec2 incline;
uniform vec3 center;
uniform vec3 panel;
uniform vec3 footL;
uniform vec3 footR;
uniform sampler2D rock;
uniform sampler2D reflection;
uniform float elapsed;
varying vec3 vSurface;
varying vec3 vWorld;
varying vec4 vMirror;

vec3 local(vec3 p) {
  return vec3(p.x, incline.x*p.y - incline.y*p.z, incline.y*p.y + incline.x*p.z);
}

// A reflected studio light is a rectangle in world space, independent of
// the viewing direction. Film roughness controls how soft its edges are.
float softbox(vec3 ray, vec3 source, vec2 extent, float blur) {
  vec3 facing = normalize(vec3(source.x, 0., source.z));
  float incidence = dot(ray, facing);
  float t = dot(source - vWorld, facing) / max(.01, incidence);
  vec3 p = vWorld + ray * t - source;
  vec2 delta = abs(vec2(dot(p.xz, vec2(-facing.z, facing.x)), p.y)) - extent;
  vec2 transmission = 1. - smoothstep(vec2(-blur), vec2(blur), delta);
  return transmission.x * transmission.y * smoothstep(.2, .5, incidence) * step(0., t);
}

float contact(vec3 foot, vec2 point) {
  float height = max(0., foot.y - .035);
  vec2 d = max(abs(point - foot.xz - vec2(0., .03)) - vec2(.037, .095), 0.);
  float r = dot(d,d);
  return (.40 * exp(-r / (.00046 + .022 * height)) + .25 * exp(-r / (.006 + .1 * height))) * exp(-14. * height);
}

// A meniscus is visible where a small bead is isolated from the film.
// Work in metres and filter out droplets that project to less than a pixel.
vec2 bead(vec2 p, float phase, vec2 pixel) {
  vec2 grid = vec2(19., 15.);
  vec2 id = floor(p * grid);
  vec3 seed = fract(vec3(id.xyx) * vec3(.1031, .1030, .0973));
  seed += dot(seed, seed.yzx + 33.33);
  vec3 u = fract((seed.xxy + seed.yzz) * seed.zyx);
  vec2 offset = fract(p * grid) - .18 - .64 * u.xy;
  offset.y += .062 * sin(phase + 54. * u.y);
  float radius = .018 + .110 * u.z * u.z;
  float dist = length(offset);
  float aa = .49 * length(pixel * grid);
  float drop = 1. - smoothstep(radius - aa, radius + aa, dist);
  drop *= smoothstep(.12, .28, u.x);
  drop *= 1. - smoothstep(radius, radius * 2., aa);
  float glint = smoothstep(-.28, .72, dot(offset, vec2(-.62, .78)) / radius);
  return vec2(drop, drop * glint);
}

void main() {
  vec2 p = vSurface.xz;
  vec3 eye = normalize(cameraPosition - vWorld);
  // The uphill direction is positive in these coordinates. The rock stays
  // fixed while only the fine strands of water move towards lower heights.
  float fall = incline.y < 0. ? -1. : 1.;
  vec2 slope = vec2(p.x, p.y * fall);
  vec4 stone = texture2D(rock, p * .53 + .2);
  vec4 mineral = texture2D(rock, p * 2.81 + vec2(.18,.741));
  vec4 grains = texture2D(rock, p * 5.17);
  vec4 mass = texture2D(rock, slope * vec2(.337, .295) + vec2(.482, .713));
  vec2 warped = slope + (stone.gb - .5) * vec2(.028, .061) + (mass.gb - .5) * .16;
  vec4 film = texture2D(rock, warped * vec2(.91, .53) + vec2(.041,.29));
  float travel = elapsed * abs(incline.y);
  vec4 streak = texture2D(rock, (warped + vec2(0., .26 * travel)) * vec2(2.8, .77));
  vec4 runoff = texture2D(rock, (slope + vec2(.009 * film.r, .53 * travel)) * vec2(6.1, .91));
  vec2 pixel = max(fwidth(p), vec2(.00002));
  float stream = smoothstep(.64, .76, runoff.r * .72 + streak.r * .28);
  float filmDepth = .47 * (mass.r - .5) + .35 * (film.r - .5) + .17 * (film.g - .5)
    + .22 * (streak.r - .5) + .15 * (stone.g - .5) + .08 * (mineral.b - .5) + .055 + .085 * stream;
  float width = .009 + .78 * fwidth(filmDepth);
  float layer = smoothstep(-width, width, filmDepth);
  float wet = mix(smoothstep(-.104,.143,filmDepth), layer, .61);
  float edge = 1. - smoothstep(0., 1.54 * width, abs(filmDepth));
  float roughness = mix(.70, .14, wet) + .23 * (stone.g - .5) - .095 * edge;
  float grain = .076 * (stone.b - .5) + .054 * (mineral.b - .5) + .116 * (mineral.a - .5);
  vec3 slab = vec3(.555, .597, .626) + .062 * (stone.r - .5) + grain;
  vec3 soaked = vec3(.36, .427, .469) + .082 * (stone.r - .5) + .54 * grain;
  vec3 base = mix(slab, soaked, wet);
  vec2 d = .012 * (streak.gb - .5) + .021 * (runoff.rb - .5)
    + (.004 + .066 * roughness) * (mineral.gb - .5) + .012 * (grains.ba - .5);
  d.y *= fall;
  d += edge * .085 * (mineral.rg - .5);
  vec3 normal = normalize(vec3(d.x, incline.x + d.y*incline.y, -incline.y + d.y*incline.x));
  vec3 ray = reflect(-eye, normal);
  float view = clamp(dot(eye,normal),0.,1.);
  float fresnel = .0204 + .9796 * pow(1. - view, 5.);
  float blur = .161 + 1.24 * roughness * roughness;
  float windows = softbox(ray, vec3(-5.3, .35, -3.25), vec2(.56, 2.41), blur)
    + .63 * softbox(ray, vec3(-4.8, .35, -4.03), vec2(.194, 2.32), .75 * blur)
    + .72 * softbox(ray, vec3(3., 4., -5.), vec2(3.5, 1.5), blur)
    + .92 * softbox(ray, vec3(-5., 3.2, 4.), vec2(2.7, 2.8), blur)
    + .78 * softbox(ray, vec3(6., 1.9, 2.4), vec2(.72, 3.), blur)
    + .75 * softbox(ray, vec3(.2, 2., 5.), vec2(2.5, .14), blur);
  vec3 studio = mix(vec3(.733, .794, .832), vec3(.897, .936, .954), max(0., ray.y));
  studio += vec3(.92, .97, 1.) * windows * (.66 - .66 * roughness);

  // Project the second camera's view back onto this plane. Rough areas
  // read coarser mip levels. Sample alpha occludes the studio reflections.
  vec2 uv = .5 + .5 * vMirror.xy / vMirror.w;
  uv += d * vec2(.33, .74);
  float border = min(min(uv.x, uv.y), min(1.-uv.x, 1.-uv.y));
  vec4 reflected = texture2D(reflection, uv, max(0., 4. * roughness)) * smoothstep(0., .018, border);
  vec3 image = sqrt(max(reflected.rgb * reflected.a, vec3(0.)));
  studio = studio * (1. - reflected.a) + image;
  float sheen = mix(.042, .222, wet) + fresnel * mix(.43, .82, wet);
  vec3 colour = mix(base, studio, min(.91, sheen));
  colour += .032 * edge * (.5 + windows) + .038 * (grains.a - .5) + .032 * stream;
  vec2 beads = bead(slope + .038 * (stone.gb - .5), travel * 1.8, pixel);
  float clusters = smoothstep(.18, .63, (streak.b + mass.b) * .5);
  colour += (beads.y * .54 - .18 * beads.x) * (1. - .87 * wet) * clusters;

  // Integrate the millimetre grout over the pixel instead of leaving a
  // sparkling dotted edge when a slab is viewed almost edge-on.
  vec2 joint = abs(fract((p - vec2(0., panel.z)) / panel.xy) - .5) * panel.xy;
  vec2 seam = (1. - smoothstep(vec2(.0), .0019 + pixel * .77, joint)) * min(vec2(1.), .0023 / pixel);
  colour *= 1. - max(seam.x, seam.y) * mix(.26, .16, wet);
  colour += .023 * smoothstep(-.0013, -.00034, vSurface.y) * (1.-smoothstep(-.00034, 0., vSurface.y));
  vec3 excess = max(colour - .80, vec3(0.));
  colour -= excess * excess / (excess + .20);

  vec3 com = local(center);
  vec2 delta = (p - com.xz) * vec2(1.2, 1.);
  float height = max(com.y - .44, 0.);
  float ao = exp(-dot(delta, delta) / (.14 + .25 * height)) * .245 / (1. + 2. * height);
  colour *= 1. - min(.92, contact(local(footL), p) + contact(local(footR), p) + ao) * vec3(.88,.84,.81);
  float fade = (1. - smoothstep(1.75, 7.65, length(p))) * smoothstep(.001, .034, local(eye).y);
  gl_FragColor = vec4(colour, fade);
}
