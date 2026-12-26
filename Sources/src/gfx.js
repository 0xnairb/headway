// Rendering: materials with baked light, world bend, wet ground, and an HDR camera pipeline (AO, bloom, motion blur, grade)
import * as T from 'three';
export const U = { bend: { value: new T.Vector2() }, time: { value: 0 }, wet: { value: 1 } };
const NOISE = `float h21(vec2 p){p=fract(p*vec2(123.34,456.21));p+=dot(p,p+45.32);return fract(p.x*p.y);}
float vn(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h21(i),h21(i+vec2(1,0)),f.x),mix(h21(i+vec2(0,1)),h21(i+vec2(1,1)),f.x),f.y);}`;
const maps = T.ShaderChunk.lights_fragment_maps, begin = T.ShaderChunk.lights_fragment_begin;
export function patch(m, o = {}) {
  m.onBeforeCompile = s => {
    s.uniforms.uBend = U.bend; s.uniforms.uT = U.time; s.uniforms.uWet = U.wet;
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nuniform vec2 uBend; varying vec3 vWP;').replace('#include <project_vertex>', `#include <project_vertex>
    { vec4 wq=vec4(transformed,1.);
    #ifdef USE_INSTANCING
      wq=instanceMatrix*wq;
    #endif
      vWP=(modelMatrix*wq).xyz; float bd=max(0.,-mvPosition.z-4.); mvPosition.xy+=uBend*bd*bd; gl_Position=projectionMatrix*mvPosition; }`);
    let f = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vWP; uniform float uT,uWet; float gW=0.;\n' + NOISE);
    if (o.lm) {
      f = f.replace('#include <lights_fragment_maps>', maps.replace(/iblIrradiance \+= getIBLIrradiance\([^;]*;/, '').replace('lightMapTexel.rgb * lightMapIntensity', 'lightMapTexel.rgb*lightMapTexel.rgb*lightMapIntensity') + `
      #ifdef USE_LIGHTMAP
        { vec4 q=texture2D(lightMap,vLightMapUv); radiance*=clamp(dot(q.rgb*q.rgb,vec3(.333))*lightMapIntensity*${o.occ || '.6'},.03,1.); }
      #endif`).replace('#include <lights_fragment_begin>', begin.replace('getDirectionalLightInfo( directionalLight, directLight );', 'getDirectionalLightInfo( directionalLight, directLight ); directLight.color*=(texture2D(lightMap,vLightMapUv).a-.25)/.75;'));
    }
    if (o.wet) f = f.replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
      { float n=vn(vWP.xz*.42)*.7+vn(vWP.xz*1.7)*.3+vn(vWP.xz*7.)*.06; gW=smoothstep(${o.wet},${o.wet}+.13,n)*uWet; float damp=smoothstep(${o.wet}-.32,${o.wet},n)*uWet;
        roughnessFactor=mix(roughnessFactor*(1.-.35*damp),.05,gW); diffuseColor.rgb*=1.-.3*damp-.22*gW; }`).replace('#include <normal_fragment_maps>', '#include <normal_fragment_maps>\n normal=normalize(mix(normal,nonPerturbedNormal,gW*.94));');
    if (o.grime) f = f.replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
      { float g=vn(vec2(vWP.z*1.3,vWP.y*.35))*.6+vn(vWP.zy*5.)*.4; float lo=1.-smoothstep(.9,2.1,vWP.y); float d=clamp(lo*.55+g*.4-.12,0.,.8); diffuseColor.rgb=mix(diffuseColor.rgb,vec3(.05,.04,.032),d*${o.grime}); roughnessFactor=clamp(roughnessFactor+d*.45+(vn(vWP.zy*vec2(2.,40.))-.5)*.12,.08,1.); }`).replace('#include <metalnessmap_fragment>', `#include <metalnessmap_fragment>
      metalnessFactor*=1.-.5*(1.-smoothstep(.9,1.8,vWP.y));`);
    if (o.glass) f = f.replace('#include <emissivemap_fragment>', `{ vec3 V=normalize(vWP-cameraPosition); float ax=max(abs(V.x),.3); totalEmissiveRadiance*=texture2D(emissiveMap,vEmissiveMapUv+vec2(V.z*.2/ax,V.y*.28/ax)).rgb; }`);
    if (o.solo) f = f.replace('#include <opaque_fragment>', '#include <opaque_fragment>\n gl_FragColor.a=0.;');
    s.fragmentShader = f;
  };
  m.customProgramCacheKey = () => JSON.stringify(o) + (m.lightMap ? 'L' : '');
  return m;
}
const VS = 'out vec2 v; void main(){ v=vec2((gl_VertexID<<1)&2,gl_VertexID&2); gl_Position=vec4(v*2.-1.,1.,1.); }';
const H = 'precision highp float; precision highp sampler2D; in vec2 v; out vec4 o;\n';
const mk = (fs, u, x = {}) => new T.RawShaderMaterial({ glslVersion: T.GLSL3, vertexShader: 'precision highp float;' + VS, fragmentShader: H + fs, uniforms: u, depthTest: false, depthWrite: false, ...x });
export class Camera3 {
  constructor(r, q) {
    this.r = r; this.q = q; const g = new T.BufferGeometry(); g.setAttribute('position', new T.BufferAttribute(new Float32Array(9), 3)); this.m = new T.Mesh(g); this.m.frustumCulled = false; this.s = new T.Scene(); this.s.add(this.m); this.c = new T.Camera();
    const u = v => ({ value: v }), M4 = () => u(new T.Matrix4());
    this.exp = 1; this.flare = 0; this.hit = 0;
    this.ao = mk(`uniform sampler2D d; uniform mat4 ip,p; uniform vec2 px; uniform float t;
      vec3 P(vec2 u){ vec4 c=ip*vec4(vec3(u,texture(d,u).r)*2.-1.,1.); return c.xyz/c.w; }
      void main(){ float z=texture(d,v).r; if(z>=.99999){o=vec4(1);return;} vec3 c=P(v),a=P(v+vec2(px.x,0)),b=P(v+vec2(0,px.y)),a2=P(v-vec2(px.x,0)),b2=P(v-vec2(0,px.y));
        vec3 dx=abs(a.z-c.z)<abs(a2.z-c.z)?a-c:c-a2, dy=abs(b.z-c.z)<abs(b2.z-c.z)?b-c:c-b2, n=normalize(cross(dx,dy)); float r=.62, s=0., k=fract(52.98*fract(dot(gl_FragCoord.xy,vec2(.0671,.00584)))+t)*6.283; float sr=min(r*p[1][1]*.5/-c.z,.18); float as=p[1][1]/p[0][0];
        for(int i=0;i<${q > 1 ? 14 : 8};i++){ float f=(float(i)+.5)/${q > 1 ? 14 : 8}.; float an=k+f*17.; vec3 w=P(v+vec2(cos(an)/as,sin(an))*sr*f)-c; float l=length(w); s+=max(0.,dot(n,w)/(l+.001)-.08)*smoothstep(1.,0.,l/r*.8); }
        o=vec4(vec3(pow(clamp(1.-s*${q > 1 ? '.155' : '.27'},0.,1.),1.35)),1.); }`, { d: u(null), ip: M4(), p: M4(), px: u(new T.Vector2()), t: u(0) });
    this.down = mk(`uniform sampler2D t; uniform vec2 px; uniform float f; void main(){ vec3 c=vec3(0); for(int i=-1;i<=2;i++)for(int j=-1;j<=2;j++) c+=min(texture(t,v+(vec2(i,j)-.5)*px).rgb,vec3(60)); c/=16.; if(f>0.){ float l=max(c.r,max(c.g,c.b)); c*=clamp((l-f)/max(l,.001),0.,1.);} o=vec4(c,1); }`, { t: u(null), px: u(new T.Vector2()), f: u(0) });
    this.up = mk(`uniform sampler2D t; uniform vec2 px; uniform float k; void main(){ vec3 c=texture(t,v).rgb*4.; for(int i=0;i<4;i++){ vec2 a=vec2(i<2?-1:1,i%2==0?-1:1); c+=texture(t,v+a*px).rgb*2.+texture(t,v+(i%2==0?vec2(a.x,0):vec2(0,a.y)).yx*px*1.4).rgb; } o=vec4(c/16.*k,1); }`, { t: u(null), px: u(new T.Vector2()), k: u(1) }, { blending: T.CustomBlending, blendSrc: T.OneFactor, blendDst: T.OneFactor, transparent: true });
    this.fin = mk(`uniform sampler2D t,b,a,d; uniform mat4 ivp,pvp; uniform float ex,tm,mb,fl,hit,ar; uniform vec2 px,sun; 
      vec3 aces(vec3 c){ c=mat3(.59719,.076,.0284,.35458,.90834,.13383,.04823,.01566,.83777)*c; c=(c*(c+.0245786)-.000090537)/(c*(.983729*c+.432951)+.238081); return clamp(mat3(1.60475,-.10208,-.00327,-.53108,1.10813,-.07276,-.07367,-.00605,1.07602)*c,0.,1.); }
      float R(vec2 p){ return fract(sin(dot(p,vec2(12.9898,78.233)))*43758.5453); }
      void main(){ vec2 q=v-.5; vec4 s0=texture(t,v); float z=texture(d,v).r; vec4 w=ivp*vec4(vec3(v,z)*2.-1.,1.); vec4 p=pvp*vec4(w.xyz/w.w,1.); vec2 vel=(v-(p.xy/p.w*.5+.5))*mb*smoothstep(0.,.5,s0.a); float l=length(vel); vel*=min(1.,.045/max(l,1e-5));
        vec3 c=vec3(0); float n=0.; float j=R(gl_FragCoord.xy+tm)-.5; for(int i=0;i<${q > 1 ? 9 : q ? 6 : 1};i++){ vec2 uv=v+vel*((float(i)+j)/${q > 1 ? 9 : q ? 6 : 1}.-.5)*${q ? '1.' : '0.'}; vec4 s=texture(t,uv); float k=(s0.a<.5)?1.:max(s.a,.001); c+=min(s.rgb,vec3(80))*k; n+=k; } c/=n;
        ${q ? `float A=0.; for(int i=0;i<4;i++) A+=texture(a,v+(vec2(i%2,i/2)*2.-1.)*px).r; A*=.25; float L=dot(c,vec3(.3,.6,.1)); c*=mix(A,1.,smoothstep(1.2,5.,L)*.8);` : ''}
        vec3 bl=texture(b,v).rgb; c=c+bl*.075; vec2 e=(v-sun)*vec2(ar,1.); float r=length(e); c+=fl*vec3(1.,.72,.42)*(.55*exp(-r*3.2)+.10*exp(-abs(e.y)*46.)*exp(-abs(e.x)*1.5)); vec2 g=v+(sun-v)*0.+(v-.5)*0.; vec2 gh=(.5-sun)*1.; for(int i=1;i<4;i++){ vec2 h=(v-(.5+gh*float(i)*.42))*vec2(ar,1.); c+=fl*vec3(.05,.035+.012*float(i),.03)*smoothstep(.05*float(i),.03*float(i),length(h))*.35; }
        c*=ex; c=aces(c*1.05); float Y=dot(c,vec3(.2126,.7152,.0722)); c=mix(vec3(Y),c,1.04); c+=(vec3(.985,1.,1.03)-1.)*(1.-Y)*.5+(vec3(1.02,1.,.97)-1.)*Y*.6;
        c*=1.-dot(q,q)*.62; c=pow(max(c,0.),vec3(1./2.2)); c+=(R(gl_FragCoord.xy*.7+tm*3.)-.5)*.028*(1.2-Y); c=mix(c,vec3(.75,.05,.02),hit*smoothstep(.25,.8,length(q))); o=vec4(c,1); }`,
      { t: u(null), b: u(null), a: u(null), d: u(null), ivp: M4(), pvp: M4(), ex: u(1), tm: u(0), mb: u(.5), fl: u(0), hit: u(0), ar: u(1), px: u(new T.Vector2()), sun: u(new T.Vector2()) });
    this.pvp = new T.Matrix4(); this.vp = new T.Matrix4(); this.first = true;
  }
  size(w, h) {
    [this.main, this.aoT, ...(this.bl || [])].forEach(x => x && x.dispose()); const hf = { type: T.HalfFloatType, minFilter: T.LinearFilter, magFilter: T.LinearFilter };
    this.main = new T.WebGLRenderTarget(w, h, { ...hf, samples: this.q > 0 ? 4 : 0, depthTexture: new T.DepthTexture(w, h, T.UnsignedIntType) });
    this.aoT = new T.WebGLRenderTarget(w >> 1, h >> 1, { depthBuffer: false }); this.bl = []; for (let i = 1; i < 7; i++) this.bl.push(new T.WebGLRenderTarget(Math.max(2, w >> i), Math.max(2, h >> i), { ...hf, depthBuffer: false })); this.w = w; this.h = h; this.first = true;
  }
  pass(m, t) { this.m.material = m; this.r.setRenderTarget(t); this.r.render(this.s, this.c); }
  render(scene, cam, sunDir, dt) {
    const r = this.r, ac = r.autoClear; r.setRenderTarget(this.main); r.clear(); r.render(scene, cam); r.autoClear = false;
    cam.updateMatrixWorld(); this.vp.multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse); if (this.first) { this.pvp.copy(this.vp); this.first = false; }
    const D = this.main.depthTexture, t = performance.now() % 1000 / 1000;
    if (this.q) { const a = this.ao.uniforms; a.d.value = D; a.ip.value.copy(cam.projectionMatrixInverse); a.p.value.copy(cam.projectionMatrix); a.px.value.set(1 / this.w, 1 / this.h); a.t.value = t; this.pass(this.ao, this.aoT); }
    let src = this.main; this.bl.forEach((b, i) => { const d = this.down.uniforms; d.t.value = src.texture; d.px.value.set(1 / src.width, 1 / src.height); d.f.value = i ? 0 : 1.6 / this.exp; this.pass(this.down, b); src = b; });
    for (let i = this.bl.length - 1; i > 0; i--) { const d = this.up.uniforms; d.t.value = this.bl[i].texture; d.px.value.set(1 / this.bl[i].width, 1 / this.bl[i].height); d.k.value = .95; this.pass(this.up, this.bl[i - 1]); }
    const f = this.fin.uniforms, s = new T.Vector3().copy(sunDir).multiplyScalar(500).add(cam.position).project(cam); f.t.value = this.main.texture; f.b.value = this.bl[0].texture; f.a.value = this.aoT.texture; f.d.value = D; f.ivp.value.copy(this.vp).invert(); f.pvp.value.copy(this.pvp);
    f.ex.value = this.exp; f.tm.value = t; f.mb.value = this.mb ?? .5; f.sun.value.set(s.x * .5 + .5, s.y * .5 + .5); f.fl.value = s.z < 1 ? this.flare : 0; f.hit.value = this.hit; f.ar.value = this.w / this.h; f.px.value.set(1 / this.w, 1 / this.h);
    this.pass(this.fin, null); this.pvp.copy(this.vp); r.autoClear = ac;
  }
}
export function skyMesh(tex) {
  const m = new T.Mesh(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(9), 3)), new T.RawShaderMaterial({ glslVersion: T.GLSL3, depthWrite: false, depthFunc: T.LessEqualDepth, uniforms: { t: { value: tex }, ivp: { value: new T.Matrix4() }, sun: { value: new T.Vector3() } },
    vertexShader: 'precision highp float;' + VS, fragmentShader: H + `uniform sampler2D t; uniform mat4 ivp; uniform vec3 sun; void main(){ vec4 a=ivp*vec4(v*2.-1.,1.,1.),b=ivp*vec4(v*2.-1.,-1.,1.); vec3 d=normalize(a.xyz/a.w-b.xyz/b.w); float u=atan(d.z,d.x)/6.2831853+.5, e=.5-asin(clamp(d.y,-1.,1.))/3.14159265; vec3 c=textureLod(t,vec2(u,1.-min(e/.56,.995)),0.).rgb; c=c*c*14.; float s=max(dot(d,sun),0.); c+=vec3(1.,.72,.42)*(pow(s,2600.)*90.+pow(s,90.)*1.6); o=vec4(min(c,vec3(80)),1); }` }));
  m.frustumCulled = false; m.renderOrder = 999; const M = new T.Matrix4(); m.onBeforeRender = (r, s, c) => m.material.uniforms.ivp.value.copy(M.multiplyMatrices(c.projectionMatrix, c.matrixWorldInverse).invert()); return m;
}
