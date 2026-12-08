#include "incidence.h"
#include "runtime_params.h"
#include "config.h"
#include <math.h>
#include <string.h>

#define RAD (0.01745329251994329577f)
#define DEG (57.29577951308232088f)
static uint8_t h_mode, v_mode, map_mode;
static uint8_t previous_h = 0xFFu, previous_v = 0xFFu;
static float settings[9] = {1.0f, 1.57f, 77.0f, 77.0f, 0.0025f, 0, 0, 0, 0};

void incidence_reset_selection(void) { previous_h=previous_v=0xFFu; }

uint8_t incidence_configure(const uint8_t *data)
{
    float next[9];
    if (data[0]>2u || data[1]>2u || data[2]>1u || data[3]) return 0;
    memcpy(next,data+4,sizeof(next));
    for (uint8_t i=0;i<9u;i++) if (!isfinite(next[i])) return 0;
    if (next[0]<1.0f || next[0]>2.5f || next[1]<1.0f || next[1]>3.0f ||
        next[2]<1.0f || next[2]>89.9f || next[3]<1.0f || next[3]>89.9f ||
        next[4]<0.0f || next[4]>1.0f) return 0;
    for (uint8_t i=5;i<9u;i++) if (fabsf(next[i])>100.0f) return 0;
    h_mode=data[0]; v_mode=data[1]; map_mode=data[2];
    memcpy(settings,next,sizeof(next));
    previous_h=previous_v=0xFFu;
    return 1;
}

static uint8_t choose_pair(uint8_t first, uint8_t mode, uint8_t *previous,
                           const uint8_t reason[4], const float pair[4][6])
{
    if (mode) {
        uint8_t chosen=(uint8_t)(first+mode-1u);
        return reason[chosen]==0u ? chosen : 0xFFu;
    }
    uint8_t a=first,b=(uint8_t)(first+1u), chosen=0xFFu;
    if (!reason[a]) chosen=a;
    if (!reason[b] && (chosen==0xFFu || pair[b][5]>pair[chosen][5])) chosen=b;
    /* Keep the same valid pair unless another has 30% stronger weaker-side
       signal. No averaging of independent ray directions or held old angles. */
    if (*previous>=first && *previous<=b && !reason[*previous] &&
        chosen!=0xFFu && pair[chosen][5]<=1.3f*pair[*previous][5]) chosen=*previous;
    *previous=chosen;
    return chosen;
}

static void encode_impl(uint8_t *out, const Centroids *c, uint8_t seen_mask, uint8_t direct)
{
    const Centroid *outer[4]={&c->up,&c->down,&c->left,&c->right};
    const Centroid *inner[4]={&c->in_up,&c->in_down,&c->in_left,&c->in_right};
    const float gap[4]={IN_UP_OFFSET_Y,IN_DOWN_OFFSET_Y,IN_LEFT_OFFSET_X,IN_RIGHT_OFFSET_X};
    float pair[4][6]; /* inner mm,outer mm,corrected outward delta,alpha,component,min peak */
    uint8_t reason[4],mask=0;
    for (uint8_t side=0;side<4u;side++) {
        for (uint8_t i=0;i<6u;i++) pair[side][i]=NAN;
        reason[side]=1u; /* CAN not complete */
        uint8_t bits=(uint8_t)((1u<<side)|(1u<<(side+4u)));
        if ((seen_mask&bits)!=bits) continue;
        reason[side]=2u; /* no valid finite centroid */
        if (!outer[side]->valid || !inner[side]->valid ||
            !isfinite(outer[side]->position) || !isfinite(inner[side]->position) ||
            !isfinite(outer[side]->peak) || !isfinite(inner[side]->peak)) continue;
        pair[side][5]=fminf(outer[side]->peak,inner[side]->peak);
        reason[side]=3u; /* weak pair */
        if (pair[side][5]<=0.0f || pair[side][5]<settings[4]) continue;
        float in=runtime_params_map_edge_for_angle(side+4u,inner[side]->position,direct ? 1u : map_mode);
        float ex=runtime_params_map_edge_for_angle(side,outer[side]->position,direct ? 1u : map_mode);
        reason[side]=4u; /* invalid mapping/baseline */
        if (!isfinite(in) || !isfinite(ex) || gap[side]<=0.0f) continue;
        pair[side][0]=in; pair[side][1]=ex;
        float d=ex-in-(direct ? 0.0f : settings[5u+side]); pair[side][2]=d;
        /* Outward propagation: top (d,+gap), bottom (d,-gap),
           left (-gap,d), right (+gap,d). Do not reverse a negative branch:
           H1 preserves the transverse component, not a line's arbitrary sign. */
        pair[side][3]=side<2u ? atan2f(side==0u ? gap[side] : -gap[side],d)*DEG
                                             : atan2f(d,side==2u ? -gap[side] : gap[side])*DEG;
        float transverse=d/hypotf(d,gap[side]);
        float lock=settings[side<2u ? 3u : 2u]*RAD;
        float cosine=cosf(lock);
        float denominator=1.0f-cosine*cosine*transverse*transverse;
        reason[side]=5u;
        if (!(denominator>0.0f)) continue;
        pair[side][4]=settings[1]*sinf(lock)*transverse/sqrtf(denominator);
        if (!isfinite(pair[side][4])) continue;
        reason[side]=0u;mask|=(uint8_t)(1u<<side);
    }
    uint8_t h=choose_pair(2u,h_mode,&previous_h,reason,pair);
    uint8_t v=choose_pair(0u,v_mode,&previous_v,reason,pair);
    float result[6]={NAN,NAN,NAN,NAN,NAN,NAN}; /* u,v,total,horizontal,vertical,azimuth */
    uint8_t valid=0,azimuth_valid=0,error=0;
    if (h==0xFFu) error=1u;
    else if (v==0xFFu) error=2u;
    else {
        float u=pair[v][4], vv=pair[h][4],rho=hypotf(u,vv);
        result[0]=u;result[1]=vv;
        if (!isfinite(rho) || rho>settings[0]) error=3u;
        else {
            float z=sqrtf(fmaxf(0.0f,settings[0]*settings[0]-rho*rho));
            result[2]=asinf(rho/settings[0])*DEG;
            result[3]=atan2f(u,z)*DEG;result[4]=atan2f(vv,z)*DEG;
            valid=1u;
            /* Azimuth is ill-conditioned close to normal incidence. */
            if (result[2]>=0.5f) {result[5]=atan2f(vv,u)*DEG;azimuth_valid=1u;}
        }
    }
    out[0]=1u;out[1]=valid;out[2]=azimuth_valid;out[3]=error;
    out[4]=h;out[5]=v;out[6]=mask;out[7]=0;
    out[8]=h_mode;out[9]=v_mode;out[10]=direct ? 1u : map_mode;out[11]=0;
    memcpy(out+12,settings,sizeof(settings));
    if(direct) memset(out+32,0,16); /* effective offsets: all zero */
    memcpy(out+48,reason,4);
    memcpy(out+52,pair,sizeof(pair));
    memcpy(out+148,result,sizeof(result));
}

void incidence_encode(uint8_t *out, const Centroids *c, uint8_t seen_mask)
{ encode_impl(out,c,seen_mask,0u); }

void incidence_encode_direct(uint8_t *out, const Centroids *c, uint8_t seen_mask)
{ encode_impl(out,c,seen_mask,1u); }
