#include "noise_calibration.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x,msg) do { if(!(x)){fprintf(stderr,"%s (line %d)\n",msg,__LINE__);return 1;} }while(0)
static float power(void *ctx, unsigned ch, unsigned k)
{
    (void)ctx;
    return (ch + 1) * .001f + k * .000001f;
}
static float invalid_power(void *ctx, unsigned ch, unsigned k)
{
    return ch == 3 && k == 17 ? NAN : power(ctx,ch,k);
}

int main(void)
{
    noise_cal_collector_t *cal = calloc(1,sizeof(*cal));
    CHECK(cal,"allocation");
    float rms[4]={.001f,.0012f,.0011f,.0009f};
    noise_cal_begin(cal,0);
    for(uint32_t t=0;t<3000;t+=20)noise_cal_feed(cal,t,rms,false,power,NULL);
    CHECK(cal->stage==NOISE_CAL_PREPARING && cal->accepted==0,"touch/release countdown was not excluded");
    for(uint32_t t=3000;t<=18000;t+=20)noise_cal_feed(cal,t,rms,false,power,NULL);
    CHECK(cal->stage==NOISE_CAL_SAVING,"quiet calibration failed to complete");
    CHECK(noise_cal_profile_valid(&cal->profile),"quiet profile invalid");
    CHECK(fabsf(cal->profile.power[2][42]-power(NULL,2,42))<1e-6f,"per-channel frequency power mixed");
    CHECK(noise_cal_progress(cal,18000)==100,"completion progress missing");
    /* Loud frames, clipping, digital silence and NaN must never replace a profile. */
    noise_cal_begin(cal,0);
    for(uint32_t t=3000;t<3600;t+=20)noise_cal_feed(cal,t,rms,false,power,NULL);
    unsigned count=cal->accepted;
    float before=cal->profile.power[0][10];
    float loud[4]={.05f,.05f,.05f,.05f};
    noise_cal_feed(cal,3600,loud,false,power,NULL);
    noise_cal_feed(cal,3620,rms,true,power,NULL);
    noise_cal_feed(cal,3640,rms,false,invalid_power,NULL);
    CHECK(cal->accepted==count && cal->profile.power[0][10]==before,"bad frame partially poisoned candidate");
    for(uint32_t t=3660;t<=33000;t+=20)noise_cal_feed(cal,t,loud,false,power,NULL);
    CHECK(cal->stage==NOISE_CAL_FAILED,"permanently noisy room did not time out");
    noise_cal_begin(cal,UINT32_MAX-1000U);
    for(uint32_t elapsed=0;elapsed<=18020;elapsed+=20)
        noise_cal_feed(cal,UINT32_MAX-1000U+elapsed,rms,false,power,NULL);
    CHECK(cal->stage==NOISE_CAL_SAVING,"timer rollover broke calibration");
    cal->profile.power[0][0]=NAN;
    CHECK(!noise_cal_profile_valid(&cal->profile),"invalid saved spectrum was accepted");
    noise_cal_button_t button={0};unsigned events=0;
    for(uint32_t t=0;t<5000;t+=20)events+=noise_cal_button_update(&button,true,t);
    CHECK(events==0,"BOOT held through startup triggered calibration");
    for(uint32_t t=5000;t<5100;t+=20)noise_cal_button_update(&button,false,t);
    for(uint32_t t=5100;t<8100;t+=20)events+=noise_cal_button_update(&button,true,t);
    CHECK(events==0,"BOOT triggered before 3-second hold");
    for(uint32_t t=8100;t<14000;t+=20)events+=noise_cal_button_update(&button,true,t);
    CHECK(events==1,"long hold triggered zero/multiple calibrations");
    for(uint32_t t=14000;t<14100;t+=20)noise_cal_button_update(&button,false,t);
    for(uint32_t t=14100;t<18000;t+=20)events+=noise_cal_button_update(&button,true,t);
    CHECK(events==2,"release did not rearm BOOT");
    free(cal);
    return 0;
}
