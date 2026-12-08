#include "direct_pair.h"
#include "config.h"
#include <math.h>
#include <string.h>

/* Mode 0 retains position.c exactly. Mode 1 joins final firmware centroids,
 * after centroid time filtering and the existing index-to-mm map. */
static uint8_t mode=1u;
static PositionDebug debug;
static uint8_t angles[INCIDENCE_WIRE_BYTES];
static uint8_t reason=1u,h_side=0xFFu,v_side=0xFFu;
static float line_angles[3]; /* horizontal family,vertical family,acute crossing */
uint8_t direct_pair_mode(void) {return mode;}
uint8_t direct_pair_set_mode(uint8_t value)
{
    if(value>1u) return 0u;
    mode=value;
    incidence_reset_selection();
    memset(&debug,0,sizeof(debug));
    return 1u;
}
const PositionDebug *direct_pair_debug(void) {return &debug;}
const uint8_t *direct_pair_incidence(void) {return angles;}

static void endpoints(uint8_t side)
{
    float in,ex;
    memcpy(&in,angles+52u+24u*side,4);
    memcpy(&ex,angles+56u+24u*side,4);
    if(side<2u) {
        debug.line_x1[side]=in;debug.line_x2[side]=ex;
        debug.line_y1[side]=side==0u ? SCREEN_H : 0.0f;
        debug.line_y2[side]=side==0u ? SCREEN_H+IN_UP_OFFSET_Y : -IN_DOWN_OFFSET_Y;
    } else {
        debug.line_y1[side]=in;debug.line_y2[side]=ex;
        debug.line_x1[side]=side==2u ? 0.0f : SCREEN_W;
        debug.line_x2[side]=side==2u ? -IN_LEFT_OFFSET_X : SCREEN_W+IN_RIGHT_OFFSET_X;
    }
    debug.line_valid_mask|=(uint8_t)(1u<<side);
    debug.cross_lines++;
}

void direct_pair_compute(const Centroids *centroids, Position *out, uint8_t seen_mask)
{
    memset(out,0,sizeof(*out));memset(&debug,0,sizeof(debug));debug.cross_diff=-1.0f;
    for(uint8_t i=0;i<3u;i++)line_angles[i]=NAN;
    /* Selection, angles and geometry share exactly the same mapped final
       centroids. No additional zero offsets, direction limiting or line fit. */
    incidence_encode_direct(angles,centroids,seen_mask);
    h_side=angles[4];v_side=angles[5];
    if(h_side!=0xFFu) {endpoints(h_side);memcpy(&line_angles[0],angles+64u+24u*h_side,4);}
    if(v_side!=0xFFu) {endpoints(v_side);memcpy(&line_angles[1],angles+64u+24u*v_side,4);}
    reason=1u;if(h_side==0xFFu)return;
    reason=2u;if(v_side==0xFFu)return;
    float ax=debug.line_x1[h_side],ay=debug.line_y1[h_side];
    float bx=debug.line_x1[v_side],by=debug.line_y1[v_side];
    float dx=debug.line_x2[h_side]-ax,dy=debug.line_y2[h_side]-ay;
    float ex=debug.line_x2[v_side]-bx,ey=debug.line_y2[v_side]-by;
    float det=dx*ey-dy*ex;
    float sine=fabsf(det)/(hypotf(dx,dy)*hypotf(ex,ey));
    if(!isfinite(sine)){reason=3u;return;}
    line_angles[2]=asinf(fminf(1.0f,sine))*57.29577951308232f;
    debug.cross_conf=sine; /* geometric angle conditioning, not calibrated probability */
    reason=3u;if(sine<0.0174524064f)return; /* <1 degree: ill-conditioned */
    float t=((bx-ax)*ey-(by-ay)*ex)/det;
    float x=ax+t*dx,y=ay+t*dy;
    reason=4u;if(!isfinite(x)||!isfinite(y))return;
    debug.x_line=x;debug.y_line=y;debug.have_x=debug.have_y=1u;
    /* Report the true outside-screen crossing diagnostically, but never clamp
       it into a fabricated product point or replay a previous output. */
    reason=5u;
    if(x<0.0f||x>SCREEN_W||y<0.0f||y>SCREEN_H)return;
    out->x=x;out->y=y;out->valid=1u;
    debug.x_cross_out=x;debug.y_cross_out=y;debug.cross_out_valid=1u;
    debug.cross_source=7u;reason=0u;
}

void direct_pair_encode(uint8_t *out)
{
    out[0]=mode;out[1]=mode ? reason : 0u;
    out[2]=mode ? h_side : 0xFFu;out[3]=mode ? v_side : 0xFFu;
    for(uint8_t i=0;i<3u;i++) {
        float value=mode ? line_angles[i] : NAN;
        memcpy(out+4u+4u*i,&value,4);
    }
}
