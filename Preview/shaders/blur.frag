#version 120
uniform sampler2D sourceTexture;
uniform vec2 direction;
uniform int brightPass;
varying vec2 uv;
vec3 getLight(vec2 p){vec3 c=texture2D(sourceTexture,p).rgb;if(brightPass==1)c*=smoothstep(0.65,1.35,max(max(c.r,c.g),c.b));return c;}
void main(){vec3 c=getLight(uv)*0.227027;c+=(getLight(uv+direction*1.384615)+getLight(uv-direction*1.384615))*0.316216;c+=(getLight(uv+direction*3.230769)+getLight(uv-direction*3.230769))*0.070270;gl_FragColor=vec4(c,1.0);}
