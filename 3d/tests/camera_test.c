#include <stdio.h>
#include "view/camera.h"
#include "world/room.h"
/* Camera rules: movement tangent to the ground, wall bounds, look limits, projection. */
static int fails=0;
#define CHECK(c,msg) do{ if(!(c)){printf("FAIL: %s\n",msg);fails++;} else printf("ok:   %s\n",msg);}while(0)
int main(void){
 Room r; room_init_default(&r); Camera c;
 /* Speed checks need room to move 3 m in any direction (the workshop is 3 m deep). */
 Room big = r; big.min = vec3(-6, 0, -6); big.max = vec3(6, 5, 6);
 camera_init(&c,vec3(0,1.7f,0),0,tg_radians(-60)); /* looking steeply down */
 Vec3 f=camera_forward(&c); CHECK(f.z<0 && f.y<0, "yaw 0 looks towards -z");
 camera_move(&c,vec3(0,0,1),1.0f,big.min,big.max);   /* forward 1 s */
 CHECK(fabsf(c.position.y-1.7f)<1e-5f, "forward movement stays tangent to the ground (pitch ignored)");
 CHECK(fabsf(c.position.z+3.0f)<1e-4f, "moves at 3 m/s");
 camera_move(&c,vec3(1,0,1),1.0f,big.min,big.max); Vec3 p0=c.position;
 camera_init(&c,vec3(0,1.7f,0),0,0); camera_move(&c,vec3(1,0,1),1.0f,big.min,big.max);
 CHECK(fabsf(vec3_length(vec3_sub(c.position,vec3(0,1.7f,0)))-3.0f)<1e-4f, "diagonal is not faster"); (void)p0;
 camera_init(&c,vec3(0,1.7f,0),0,0); for(int i=0;i<100;i++) camera_move(&c,vec3(1,1,1),1.0f,r.min,r.max);
 CHECK(c.position.x<=r.max.x-0.25f+1e-5f && c.position.y<=r.max.y-0.25f+1e-5f && c.position.z>=r.min.z+0.25f-1e-5f, "bounded 0.25 m inside walls and ceiling");
 for(int i=0;i<100;i++) camera_move(&c,vec3(0,-1,0),1.0f,r.min,r.max);
 CHECK(fabsf(c.position.y-0.25f)<1e-5f, "down stops 0.25 m above the floor");
 camera_init(&c,vec3(0,1.7f,0),0,0); camera_look(&c,0,-1e6f); CHECK(c.pitch<=tg_radians(89.0f)+1e-6f, "pitch limited to 89 degrees");
 camera_init(&c,vec3(0,1.7f,0),0,0); camera_look(&c,100,0); CHECK(c.yaw>0 && camera_forward(&c).x>0, "mouse right turns right");
 Vec3 o,d; camera_init(&c,vec3(0,1.7f,0),0,0); camera_ray(&c,16.f/9,0,0,&o,&d); CHECK(vec3_length(vec3_sub(d,camera_forward(&c)))<1e-5f, "screen-centre ray = view direction");
 Mat4 vp=camera_view_projection(&c,16.f/9); Vec3 ahead=mat4_transform_point(vp,vec3(0,1.7f,-5)); CHECK(fabsf(ahead.x)<1e-5f&&fabsf(ahead.y)<1e-5f&&ahead.z>-1&&ahead.z<1, "point ahead projects to screen centre");
 printf("%s\n",fails?"FAILED":"ALL PASSED"); return fails;}
