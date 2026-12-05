#version 120
uniform sampler2D sceneTexture;
uniform sampler2D bloomTexture;
uniform float strength;
varying vec2 uv;
void main(){vec3 hdr=texture2D(sceneTexture,uv).rgb+texture2D(bloomTexture,uv).rgb*strength;vec3 mapped=vec3(1.0)-exp(-hdr);gl_FragColor=vec4(pow(mapped,vec3(1.0/2.2)),1.0);}
