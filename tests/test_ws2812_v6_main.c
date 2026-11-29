#include "led_ws2812_v6.h"
#include <stdio.h>
#include <string.h>
#define CHECK(condition, message) do { if (!(condition)) {fprintf(stderr,"%s (line %d)\n",message,__LINE__);return 1;} } while(0)

static int test_v6_waveform(void)
{
    /* Decode all 256 byte values, checking both bits against the actual V6
     * tolerance windows. This catches old generic 0.9us/0.3us bit-1 timing. */
    uint8_t grb[48];uint32_t symbols[386];
    for(unsigned value=0;value<256;value++) {
        memset(grb,(int)value,sizeof(grb));
        size_t n=ws2812_v6_encode(grb,sizeof(grb),symbols,386);
        CHECK(n==386,"V6 frame omitted pixels or reset delimiters");
        for(size_t i=0;i<n;i++) {
            unsigned hi=symbols[i]&0x7fffU,lo=(symbols[i]>>16)&0x7fffU;
            unsigned level0=(symbols[i]>>15)&1U,level1=symbols[i]>>31;
            if(i==0 || i==n-1) {
                CHECK(level0==0 && level1==0 && (hi+lo)*50>=280000,
                      "V6 reset too short or not continuously low");
                continue;
            }
            unsigned one=(grb[(i-1)/8]>>(7-(i-1)%8))&1U;
            CHECK(level0==1 && level1==0,"V6 bit levels inverted");
            CHECK((hi+lo)*50>=1250,"V6 bit cycle below 1.25us");
            CHECK(lo*50>=580 && lo*50<=1000,"V6 data low pulse outside specification");
            CHECK(one ? hi*50>=580 && hi*50<=1000 : hi*50>=220 && hi*50<=380,
                  "V6 data high pulse outside specification");
            CHECK(hi== (one?13U:6U),"GRB data was not encoded MSB first");
        }
    }
    CHECK(ws2812_v6_encode(grb,48,symbols,385)==0,"encoder ignored waveform capacity");
    return 0;
}

int main(void) { return test_v6_waveform(); }
