#version 120
uniform float pointSize;
uniform float perspectiveMix;
uniform float cameraDistance;
varying vec4 lightColor;
void main()
{
    vec4 eye=gl_ModelViewMatrix*gl_Vertex;
    gl_Position=gl_ProjectionMatrix*eye;
    float scale=clamp(cameraDistance/max(1.0,-eye.z),0.6,1.5);
    gl_PointSize=pointSize*mix(1.0,scale,perspectiveMix);
    lightColor=gl_Color;
    lightColor.rgb*=mix(1.0,pow(scale,0.8),perspectiveMix);
}
