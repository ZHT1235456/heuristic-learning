import {
  Mesh, PerspectiveCamera, PlaneGeometry, Scene, ShaderMaterial,
  ShadowMaterial, Vector3, WebGLRenderer,
} from 'three'
import type { Robot } from './robot.ts'
import type { Motion } from '../sim/physics.ts'
import { wetFloor } from './wet.ts'
import { RAD } from '../sim/model.ts'

const vertexShader = /* glsl */`
varying vec2 vScreen;
varying vec3 vRay;
uniform mat4 cameraBasis;
uniform mat4 lens;
void main() {
  vScreen = uv;
  vRay = mat3(cameraBasis) * (lens * vec4(position.xy, 1., 1.)).xyz;
  gl_Position = vec4(position.xy, .99999, 1.);
}
`

// The floor grid, finish and foot shadows all use the physical slope.
const fragmentShader = /* glsl */`
varying vec2 vScreen;
varying vec3 vRay;
uniform vec3 footL;
uniform vec3 footR;
uniform vec3 center;
uniform vec3 stage;
uniform vec2 incline;
uniform int finish;

vec3 local(vec3 p) {
  return vec3(p.x, incline.x*p.y - incline.y*p.z, incline.y*p.y + incline.x*p.z);
}

float noise2(vec2 p) {
  vec3 v = fract(vec3(p.xyx) * vec3(.1031,.1030,.0973));
  v += dot(v,v.yzx+33.33);
  return fract((v.x+v.y)*v.z);
}
float aggregate(vec2 p) {
  vec2 i=floor(p), u=smoothstep(vec2(0.),vec2(1.),fract(p));
  return mix(mix(noise2(i),noise2(i+vec2(1.,0.)),u.x),
    mix(noise2(i+vec2(0.,1.)),noise2(i+vec2(1.)),u.x),u.y) - .5;
}

float contact(vec3 foot, vec2 p) {
  float h = max(0., foot.y - .035);
  vec2 v = abs(p - foot.xz - vec2(0., .03));
  vec2 d = max(v - vec2(.037, .094), vec2(0.));
  float ao = exp(-dot(d,d)/(.0005+.02*h)) * .39;
  ao += exp(-dot(d,d)/(.005+.1*h)) * .26;
  return ao * exp(-15.*h);
}

void main() {
  vec2 q = vScreen - .5;
  float vignette = dot(q * vec2(.98,.74), q);
  float horizon = smoothstep(.2, .82, vScreen.y);
  vec3 paper = mix(vec3(.846,.857,.862), vec3(.943,.948,.948), horizon);
  paper += .038 * exp(-8. * dot(q - vec2(-.12,.02), q - vec2(-.12,.02)));
  paper -= vignette * .090;
  paper += .032 * smoothstep(.54, .96, length(q)) - .014 * q.x;
  if (finish == 4) {
    gl_FragColor = vec4(paper, 1.);
    return;
  }
  vec3 ink = vec3(.28,.31,.34);
  vec3 ray = local(vRay);
  vec3 eye = local(cameraPosition);
  float t = max(eye.y, .001) / max(-ray.y, .0001);
  vec2 p = eye.xz + ray.xz * t;
  vec2 v = p - stage.xz;
  float fade = (1. - smoothstep(1.8, 6., length(v))) * smoothstep(.0,.05,-ray.y);
  float footprint = length(fwidth(p));
  if (finish == 1) {
    float textureValue = .054*aggregate(p*8.) + .03*aggregate(p*46.);
    textureValue += .094*aggregate(p*160.)*(1.-smoothstep(.007,.03,footprint));
    paper += (vec3(-.031,-.053,-.073)+textureValue)*fade;
  } else if (finish == 2) {
    float strips = exp(-12.*pow(abs(p.x+.37*p.y-1.3),2.));
    strips += .44*exp(-22.*pow(abs(p.x+.37*p.y+1.4),2.));
    paper += (vec3(-.094,-.045,-.012) + .11*strips)*fade;
  } else if (finish == 3) {
    vec2 weave = sin(p*570.);
    float rib = weave.x*weave.y * (1.-smoothstep(.003,.026,footprint));
    paper += (vec3(-.205,-.154,-.139) + .03*rib + .025*aggregate(p*90.))*fade;
    ink = vec3(.21,.25,.27);
  }
  vec2 grid = abs(fract(v / .50 + .5) - .5) * .50;
  vec2 line = 1.0 - smoothstep(vec2(0.), fwidth(v)*.85, grid);
  float marks = 1. - smoothstep(.006, .012, length(grid));
  paper = mix(paper, ink, (.045 * max(line.x,line.y) + marks * .055) * fade);
  vec3 com = local(center);
  vec2 delta = (p - com.xz) * vec2(1.2, 1.);
  float y = max(com.y - .44, .0);
  float ambient = exp(-dot(delta,delta)/(.14+.25*y)) * .24 / (1.+y*2.);
  float shade = contact(local(footL),p)+contact(local(footR),p)+ambient;
  paper *= 1. - shade * vec3(.86,.82,.78);
  // Subtle dither prevents bands on large pale displays.
  float grain = fract(52.982 * fract(dot(gl_FragCoord.xy, vec2(.06711,.005838))));
  gl_FragColor = vec4(paper + (grain-.5)*.004, 1.);
}
`

export function buildFloor(scene: Scene, camera: PerspectiveCamera, robot: Robot) {
  const stage = new Vector3(0, 0, -0.19)
  const surface = new ShaderMaterial({
    vertexShader, fragmentShader, depthWrite: false, depthTest: false, toneMapped: false,
    uniforms: {
      incline: {value: [1, 0]}, finish: {value: 0},
      cameraBasis: {value: camera.matrixWorld}, lens: {value: camera.projectionMatrixInverse},
      center: {value: robot.com}, footL: {value: robot.leftFoot.position},
      footR: {value: robot.rightFoot.position}, stage: {value: stage},
    },
  })
  const sweep = new Mesh(new PlaneGeometry(2, 2), surface)
  sweep.frustumCulled = false
  sweep.renderOrder = -100
  const shadow = new Mesh(new PlaneGeometry(16, 16), new ShadowMaterial({
    color: 0x242d3b, opacity: 0.19, depthWrite: false, toneMapped: false,
  }))
  shadow.rotation.x = -Math.PI / 2
  shadow.position.y = -0.001
  shadow.receiveShadow = true
  shadow.renderOrder = -10
  scene.add(sweep, shadow)
  let wet: ReturnType<typeof wetFloor> | undefined
  function setMotion(motion: Motion) {
    const {ground} = motion
    const a = ground.slope * RAD
    surface.uniforms.incline.value = [Math.cos(a), Math.sin(a)]
    surface.uniforms.finish.value = ['studio', 'stone', 'polished', 'mat', 'wet'].indexOf(ground.finish)
    shadow.rotation.x = -Math.PI / 2 - a
    shadow.position.y = ground.finish === 'wet' ? .00045 : -.001
    if (ground.finish === 'wet') wet ??= wetFloor(scene, camera, robot)
    wet?.setMotion(motion)
  }
  return {setMotion, render: (renderer: WebGLRenderer, ms: number) => wet?.render(renderer, ms)}
}
