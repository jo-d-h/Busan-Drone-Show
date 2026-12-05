#version 120
varying vec4 lightColor;
void main(){vec2 p=gl_PointCoord*2.0-1.0;float r=dot(p,p);if(r>1.0)discard;float core=exp(-r*4.5);gl_FragColor=vec4(lightColor.rgb*3.5*lightColor.a,core);}
