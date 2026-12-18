// SPDX-License-Identifier: MIT
#include "check.h"
#include "cv_reference.h"
#include <string.h>

enum { W=16,H=12,P=160 };
static uint8_t in[3][H][P], out[3][H][P];
static cv_plane src[3],dst[3];
static unsigned trials;
static const openrve_kernel sobel={3,{-1,0,1,-2,0,2,-1,0,1}};

static void run(openrve_cv *r)
{
    memset(out,0xa5,sizeof out);
    CHECK(!cv_reference(r,src,dst));
    ++trials;
}

static void padding(unsigned plane,unsigned width,unsigned rows)
{
    for (unsigned y=0;y<H;++y) for (unsigned x=y<rows ? width : 0;x<P;++x)
        CHECK(out[plane][y][x]==0xa5);
}

static unsigned short_at(unsigned plane,unsigned x,unsigned y)
{
    uint16_t v;
    memcpy(&v,&out[plane][y][2*x],2);
    return v;
}

static void gradients(void)
{
    openrve_cv r={.op=OPENRVE_FILTER,.width=W,.height=H,.kernel={3,{1,2,1,2,4,2,1,2,1}}};
    r.params.filter.shift=4;
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) in[0][y][x]=(uint8_t)(50+3*x+4*y);
    run(&r);
    for (int y=1;y<H-1;++y) for (int x=1;x<W-1;++x) CHECK(out[0][y][x]==in[0][y][x]);
    CHECK(out[0][0][0]==51);
    padding(0,W,H);
    r.kernel=(openrve_kernel){5,{[4]=-3,[20]=2}};
    r.params.filter.shift=1;
    r.params.filter.depth=OPENRVE_S16;
    run(&r);
    for (int y=2;y<H-2;++y) for (int x=2;x<W-2;++x) {
        int n=2*in[0][y+2][x-2]-3*in[0][y-2][x+2];
        CHECK(short_at(0,x,y)==(uint16_t)(n/2-(n<0 && n%2)));
    }
    padding(0,2*W,H);
    r.op=OPENRVE_SOBEL; r.kernel=sobel;
    r.params.sobel.depth=OPENRVE_S16;
    r.params.sobel.shift=0;
    for (unsigned a=0;a<3;++a) {
        r.params.sobel.axes=(openrve_axes)a;
        run(&r);
        for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
            unsigned gx=(x==0 || x==W-1)?12:24, gy=(y==0 || y==H-1)?16:32;
            CHECK(short_at(0,x,y)==(a==2?0xa5a5:gx));
            CHECK(short_at(1,x,y)==(a==1?0xa5a5:gy));
        }
    }
    r.op=OPENRVE_MAG_AND_ANG;
    run(&r);
    CHECK(short_at(0,4,5)==56 && out[1][5][4]==1);
    for (int d=0;d<4;++d) {
        for (int y=0;y<H;++y) for (int x=0;x<W;++x)
            in[0][y][x]=(uint8_t)(128+(d<2?1:-1)*(d%2?y:x));
        run(&r);
        CHECK(short_at(0,7,6)==8 && out[1][6][7]==2*d);
        padding(1,W,H);
    }
    memset(in,255,sizeof in);
    r.op=OPENRVE_FILTER;
    r.kernel.size=5;
    r.params.filter.shift=0;
    const unsigned peaks[]={255,127,65535,32767}, bottoms[]={0,128,0,32768};
    for (unsigned d=0;d<4;++d) for (int sign=0;sign<2;++sign) {
        r.params.filter.depth=(openrve_depth)d;
        memset(r.kernel.coeff,sign?128:127,25);
        run(&r);
        unsigned n=d<2 ? out[0][4][7] : short_at(0,7,4);
        CHECK(n==(sign?bottoms[d]:peaks[d]));
    }
}

/* A two-pixel stencil forces nonzero outer taps in each gradient path. */
static void wide(void)
{
    openrve_cv r={.op=OPENRVE_SOBEL,.width=W,.height=H,
                  .kernel={5,{[10]=-1,[14]=1}}};
    r.params.sobel.depth=OPENRVE_S16;
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) in[0][y][x]=(uint8_t)(80-3*x+4*y);
    run(&r);
    CHECK(short_at(0,5,5)==(uint16_t)-12 && short_at(1,5,5)==16);
    r.op=OPENRVE_MAG_AND_ANG;
    run(&r);
    CHECK(short_at(0,5,5)==28 && out[1][5][5]==3);
    r.op=OPENRVE_CANNY; r.params.canny.low=20; r.params.canny.high=39;
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) in[0][y][x]=x<8?0:40;
    run(&r);
    for (int y=1;y<H-1;++y) for (int x=0;x<W;++x) CHECK(out[0][y][x]==(x==6?255:0));
}

static void canny(void)
{
    uint8_t labels[6*7]={0};
    labels[0]=2; labels[8]=labels[16]=labels[24]=labels[23]=1;
    labels[6]=labels[13]=1;
    CHECK(!cv_hysteresis(labels,7,6));
    for (int k=0;k<42;++k)
        CHECK(labels[k]==((k==0 || k==8 || k==16 || k==23 || k==24)?255:0));
    openrve_cv r={.op=OPENRVE_CANNY,.width=W,.height=H,.kernel=sobel,
                   .params.canny={50,100}};
    for (int contrast=0;contrast<=50;contrast+=5) {
        for (int y=0;y<H;++y) for (int x=0;x<W;++x)
            in[0][y][x]=x<W/2 ? 0 : (uint8_t)contrast;
        run(&r);
        for (int y=0;y<H;++y) for (int x=0;x<W;++x)
            CHECK(out[0][y][x]==((contrast>25 && x==W/2-1)?255:0));
        padding(0,W,H);
    }
}

/* FNV-1a of active bytes from the four retained RV1106G2 captures.
 * Regenerate inputs locally. No hardware, DMA padding or SDK files needed. */
static void captured_edges(void)
{
    enum { width=64, height=48 };
    const uint32_t expected[]={0xd24c94a7u,0xb2c195c5u,0xd9ac9be5u,0x129e6055u};
    openrve_cv r={.op=OPENRVE_CANNY,.width=width,.height=height,.kernel=sobel,
                  .params.canny={100,260}};
    uint8_t a[width*height],b[width*height];
    for (unsigned j=0;j<4;++j) {
        uint32_t seed=1211,hash=2166136261u;
        for (unsigned y=0;y<height;++y) for (unsigned x=0;x<width;++x) {
            seed=seed*1664525u+1013904223u;
            unsigned v=seed>>24;
            if (j==1) v=x<width/2 ? 0 : 180;
            if (j==2) v=(((x/13)^(y/9))&1)*200+21;
            a[y*width+x]=(uint8_t)v;
        }
        if (j==3) r.kernel=(openrve_kernel){5,{-1,-2,0,2,1,-2,-4,0,4,2,-3,-6,0,6,3,
                                               -2,-4,0,4,2,-1,-2,0,2,1}};
        CHECK(!cv_reference(&r,&(cv_plane){a,width},&(cv_plane){b,width}));
        for (unsigned i=0;i<sizeof b;++i) hash=(hash^b[i])*16777619u;
        CHECK(hash==expected[j]);
        ++trials;
    }
}

static void octants(void)
{
    openrve_cv r={.op=OPENRVE_MAG_AND_ANG,.width=W,.height=H,.kernel={5,{0,1,127}}};
    /* Neighboring slopes straddle both measured decision boundaries. */
    const unsigned vectors[][3]={{169,69,0},{169,70,1},{169,407,1},{169,408,2}};
    for (unsigned i=0;i<4;++i) {
        unsigned a=vectors[i][0],b=vectors[i][1];
        memset(in,0,sizeof in);
        in[0][0][1]=a%127; in[0][0][2]=a/127;
        in[0][1][0]=b%127; in[0][2][0]=b/127;
        run(&r);
        CHECK(short_at(0,2,2)==a+b && out[1][2][2]==vectors[i][2]);
    }
}

static void statistics(void)
{
    openrve_cv r={.width=W,.height=H};
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) in[0][y][x]=(uint8_t)((y*61+x*39)%251);
    for (unsigned k=0;k<5;++k) {
        if (k<3) {
            r.op=OPENRVE_ORD_STAT_FILTER;
            r.params.rank=(openrve_rank)k;
        } else {
            r.op=k==3?OPENRVE_ERODE:OPENRVE_DILATE;
            r.params.footprint=(1u<<0)|(1u<<21)|(1u<<12)|(1u<<14);
        }
        run(&r);
        for (int y=2;y<H-2;++y) for (int x=2;x<W-2;++x) {
            int v=out[0][y][x], lower=0, higher=0, equal=0;
            if (k<3) {
                for (int j=y-1;j<=y+1;++j) for (int i=x-1;i<=x+1;++i) {
                    int u=in[0][j][i];
                    lower+=u<v; higher+=u>v; equal+=u==v;
                }
                CHECK(equal && (k==0 ? lower<=4 && higher<=4 : k==1 ? !higher : !lower));
            } else {
                int samples[]={in[0][y-2][x-2],in[0][y+2][x-1],in[0][y][x],in[0][y][x+2]};
                for (unsigned j=0;j<4;++j) {
                    samples[j]=(samples[j]&1)*255;
                    CHECK(k==3 ? v<=samples[j] : v>=samples[j]);
                    equal+=v==samples[j];
                }
                CHECK(equal);
            }
        }
        padding(0,W,H);
    }
    r.op=OPENRVE_INTEG;
    for (unsigned mode=0;mode<3;++mode) {
        r.params.integral=(openrve_integral)mode;
        run(&r);
        for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
            uint64_t v=0, sum=0, sq=0;
            for (int j=0;j<=y;++j) for (int i=0;i<=x;++i) {
                unsigned u=in[0][j][i];
                sum+=u; sq+=u*u;
            }
            unsigned bytes=mode?8:4;
            memcpy(&v,&out[0][y][x*bytes],bytes);
            if (!mode) CHECK(v==sum);
            else if (mode==1) CHECK(v==sq);
            else CHECK((v>>28)==sq && (v&0xfffffff)==sum);
        }
        padding(0,mode?8*W:4*W,H);
    }
    /* Exercise a prefix whose sum of squares no longer fits in U32. */
    size_t n=320*240;
    uint8_t *white=malloc(n), *square=malloc(n*8);
    CHECK(white && square);
    memset(white,255,n);
    r.width=320; r.height=240; r.params.integral=OPENRVE_SQSUM;
    CHECK(!cv_reference(&r,&(cv_plane){white,320},&(cv_plane){square,320*8}));
    uint64_t v;
    memcpy(&v,square+8*(n-1),8);
    CHECK(v==UINT64_C(4993920000));
    free(square); free(white);
}

static void conversions(void)
{
    openrve_cv r={.op=OPENRVE_CSC,.width=W,.height=H};
    unsigned tested=0;
    for (unsigned a=0;a<4;++a) for (unsigned b=0;b<6;++b) {
        if ((a<2 && b<2) || (a>=2 && (b==2 || b==3))) continue;
        for (unsigned m=0;m<4;++m) {
            r.params.csc=(openrve_conversion){(openrve_color)a,(openrve_color)b,(openrve_matrix)m};
            memset(in,128,sizeof in);
            for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
                int white=(x/2+y)%2;
                int l=m<2 ? (white?235:16) : 255*white;
                if (a<2) in[0][y][x]=(uint8_t)l;
                else for (int k=0;k<3;++k) in[a==2?0:k][y][a==2?3*x+k:x]=(uint8_t)(white*255);
            }
            run(&r);
            ++tested;
            for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
                int white=(x/2+y)%2;
                if (b<2) {
                    int ywhite=m<2 ? 235 : m==2 ? 255 : 254;
                    CHECK(out[0][y][x]==(white ? ywhite : m<2 ? 16 : 0));
                    int chroma_white=(x/2+(b?y:0))%2;
                    CHECK(out[1][b?y:y/2][x]==128-((x%2) && chroma_white && m<2));
                } else for (int k=0;k<3;++k)
                    CHECK(out[b%2?k:0][y][b%2?x:3*x+k]==(b>=4 && k<2?0:a<2 && m<2?(white?235:16):255*white));
            }
            padding(0,b==2 || b==4?3*W:W,H);
            if (b<2) padding(1,W,b?H:H/2);
        }
    }
    CHECK(tested==64);
    const int red[][3]={{82,240,90},{63,240,102},{77,255,85},{54,255,99}};
    memset(in,0,sizeof in);
    memset(in[2],255,sizeof in[2]);
    for (unsigned i=0;i<4;++i) {
        r.params.csc=(openrve_conversion){OPENRVE_BGR_PLANAR,OPENRVE_NV61,(openrve_matrix)i};
        run(&r);
        CHECK(out[0][2][0]==red[i][0] && out[1][2][0]==red[i][1] && out[1][2][1]==red[i][2]);
    }
    r.params.csc=(openrve_conversion){OPENRVE_BGR24,OPENRVE_HSV_PLANAR,OPENRVE_BT601_FULL};
    memset(in,0,sizeof in);
    for (int i=0;i<3;++i) in[0][0][4*i]=255;
    run(&r);
    const unsigned hue[]={171,86,0};
    for (int i=0;i<3;++i) CHECK(out[0][0][i]==hue[i] && out[1][0][i]==255 && out[2][0][i]==255);
    r.params.csc=(openrve_conversion){OPENRVE_NV21,OPENRVE_BGR24,OPENRVE_BT601_LIMITED};
    memset(in,128,sizeof in);
    in[1][0][0]=64; in[1][1][0]=192;
    run(&r);
    CHECK(out[0][0][0]==128 && out[0][0][1]==173 && out[0][0][2]==40);
    CHECK(out[0][1][5]==40 && out[0][2][2]==216 && out[0][0][8]==128);
    r.params.csc.from=OPENRVE_NV61;
    run(&r);
    CHECK(out[0][1][4]==83 && out[0][1][5]==216);
}

int main(void)
{
    for (unsigned i=0;i<3;++i) {
        src[i]=(cv_plane){&in[i][0][0],P};
        dst[i]=(cv_plane){&out[i][0][0],P};
    }
    gradients(); wide(); octants(); canny(); captured_edges(); statistics(); conversions();
    printf("CV math: %u image cases plus U64 prefix and 8-connected hysteresis\n",trials);
}
