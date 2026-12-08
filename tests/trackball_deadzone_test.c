#include <assert.h>
#include "../config/boards/shields/mtk64/trackball_deadzone.h"
#define ALLOW(x,y,t) trackball_deadzone_allow(&g,x,y,t,5,100,200)
int main(void) {
 /* CPI-adaptive threshold: nearest integer, minimum 1, maximum INT16_MAX. */
 assert(trackball_deadzone_scaled_threshold(10,1600,608)==4);
 assert(trackball_deadzone_scaled_threshold(10,1600,800)==5);
 assert(trackball_deadzone_scaled_threshold(10,1600,1600)==10);
 assert(trackball_deadzone_scaled_threshold(10,1600,2600)==16);
 assert(trackball_deadzone_scaled_threshold(10,1600,3400)==21);
 assert(trackball_deadzone_scaled_threshold(10,1600,4826)==30);
 assert(trackball_deadzone_scaled_threshold(0,1600,4826)==0);
 assert(trackball_deadzone_scaled_threshold(10,0,4826)==10);
 assert(trackball_deadzone_scaled_threshold(10,1600,0)==10);
 assert(trackball_deadzone_scaled_threshold(1,1600,608)==1);
 assert(trackball_deadzone_scaled_threshold(32767,1600,4826)==32767);
 struct trackball_deadzone g={0};
 for(int i=0;i<100;i++) assert(!ALLOW(i%2? -1:1,0,i*10));
 trackball_deadzone_reset(&g);
 assert(!ALLOW(2,0,0)); assert(ALLOW(3,0,20));
 assert(ALLOW(1,0,30)); assert(ALLOW(-1,0,40));
 for(int i=50;i<220;i+=10) assert(ALLOW(i%20?1:-1,0,i));
 assert(!ALLOW(-1,0,220)); assert(!ALLOW(1,0,230));
 assert(ALLOW(20,-20,240));
 trackball_deadzone_reset(&g);
 assert(!ALLOW(3,0,0)); assert(!ALLOW(3,0,100)); assert(ALLOW(0,4,101));
 trackball_deadzone_reset(&g);
 assert(ALLOW(0,-5,0));
 assert(trackball_deadzone_allow(&g,1,0,500,0,100,200)); assert(!g.active);
 return 0;
}
