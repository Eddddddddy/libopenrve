// SPDX-License-Identifier: MIT
#include "board.h"
#include <math.h>

enum { W=640,H=400,N=64 };
static uint8_t plane[2][4][W*H],noise[W*H];
static openrve_point points[N],prior[N];
static openrve_track result[N],other[N];
static openrve_ctx *device;
static unsigned failures;

static openrve_lk *workspace(unsigned last,int padded)
{
    openrve_lk_config c={.width=W,.height=H,.capacity=N,.max_level=last};
    if (padded)
        for (unsigned i=0;i<=last;++i) c.stride[1][i]=(W>>i)+16*(i+1);
    openrve_lk *lk;
    OK(openrve_lk_create(device,&c,&lk));
    return lk;
}

static void upload(openrve_lk *lk,unsigned last)
{
    for (unsigned s=0;s<2;++s) {
        openrve_plane p[4];
        for (unsigned i=0;i<=last;++i)
            p[i]=(openrve_plane){plane[s][i],W>>i,(W>>i)*(H>>i)};
        OK(openrve_lk_upload(lk,s,p,last+1));
    }
}

static void run(openrve_lk *lk,openrve_track *out,int init,unsigned it,unsigned eig,int async)
{
    openrve_lk_request r={.count=N,.max_iter=it,.eps=32,.min_eig=eig,
                          .use_init_flow=init,.points=points,.initial=prior};
    if (!async) { OK(openrve_lk_run(lk,&r,out,N)); return; }
    OK(openrve_lk_submit(lk,&r));
    identify_fence(openrve_lk_fence_fd(lk));
    int rc=openrve_lk_wait(lk,0,out,N);
    if (rc==-ETIMEDOUT) rc=openrve_lk_wait(lk,2000,out,N);
    OK(rc);
}

static int compare(const void *a,const void *b)
{
    double x=*(const double *)a,y=*(const double *)b;
    return (x>y)-(x<y);
}

static void texture(void)
{
    unsigned seed=3901;
    for (unsigned i=0;i<W*H;++i) {
        seed=seed*1664525u+1013904223u;
        noise[i]=seed>>24;
    }
    for (int y=1;y<H-1;++y) for (int x=1;x<W-1;++x) {
        unsigned sum=0;
        for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i)
            sum+=noise[(y+j)*W+x+i]*(i?1:2)*(j?1:2);
        plane[0][0][y*W+x]=(sum+8)>>4;
    }
}

static void shift(int dx)
{
    for (int y=0;y<H;++y) for (int x=0;x<W;++x) {
        int l=(x-dx/128+W)%W,f=dx%128;
        const uint8_t *s=plane[0][0]+y*W;
        plane[1][0][y*W+x]=(s[l]*(128-f)+s[(l+W-1)%W]*f+64)/128;
    }
    for (unsigned s=0;s<2;++s) for (int i=1;i<4;++i) {
        int w=W>>i,h=H>>i;
        const uint8_t *in=plane[s][i-1];
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            int j=y*w*4+2*x;
            plane[s][i][y*w+x]=(in[j]+in[j+1]+in[j+2*w]+in[j+2*w+1]+2)/4;
        }
    }
}

static void seed_points(int dx)
{
    for (int i=0;i<N;++i) {
        points[i]=(openrve_point){(96+56*(i%8))*128,(72+36*(i/8))*128};
        prior[i]=(openrve_point){points[i].x+dx-128,points[i].y+64};
    }
}

static double sample(const uint8_t *img,int x,int y)
{
    int u=x&127,v=y&127;
    const uint8_t *p=img+(y/128)*W+x/128;
    return ((128-u)*((128-v)*p[0]+v*p[W])+u*((128-v)*p[1]+v*p[W+1]))/16384.;
}

static double residual(unsigned i,openrve_point q,int radius)
{
    double sad=0;
    for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
        double a=sample(plane[0][0],points[i].x+x*128,points[i].y+y*128);
        double b=sample(plane[1][0],q.x+x*128,q.y+y*128);
        sad+=fabs(a-b);
    }
    return sad/((2*radius+1)*(2*radius+1));
}

static void translation(void)
{
    texture();
    const int moves[]={64,384,1536,6144};
    for (unsigned last=0;last<4;++last) {
        openrve_lk *lk=workspace(last,0);
        for (unsigned m=0;m<4;++m) {
            int dx=moves[m];
            shift(dx); seed_points(dx); upload(lk,last);
            for (int init=0;init<2;++init) {
                double time[9],err[N];
                for (unsigned k=0;k<9;++k) {
                    uint64_t t=now_ns();
                    run(lk,result,init,10,100,0);
                    time[k]=(now_ns()-t)/1000.;
                }
                qsort(time,9,sizeof *time,compare);
                run(lk,other,init,10,100,1);
                unsigned ok=0,hit=0,bad=0;
                for (unsigned i=0;i<N;++i) {
                    openrve_track v=result[i],a=other[i];
                    err[i]=hypot(v.point.x-points[i].x-dx,v.point.y-points[i].y)/128.;
                    if (init && err[i]>=.5)
                        printf("miss point=%u src_q7=%d,%d end_q7=%d,%d valid=%u raw=%u distance=%.5f\n",
                               i,points[i].x,points[i].y,v.point.x,v.point.y,v.status,v.error,err[i]);
                    ok+=v.status==1;
                    hit+=v.status==1 && err[i]<.5;
                    bad+=a.status!=v.status || a.error!=v.error ||
                         a.point.x!=v.point.x || a.point.y!=v.point.y;
                }
                qsort(err,N,sizeof *err,compare);
                printf("track last=%u init=%d dx=%.1f valid=%u hit=%u p50=%.5f p95=%.5f median_us=%.3f async_diff=%u\n",
                       last,init,dx/128.,ok,hit,err[31],err[60],time[4],bad);
                failures+=bad;
            }
        }
        OK(openrve_lk_destroy(lk));
    }
}

static void capacity(void)
{
    static openrve_point p[500];
    static openrve_track out[500],first[500];
    const unsigned counts[]={1,2,63,64,80,127,128,255,256,499,500};
    texture(); shift(0);
    for (int j=0;j<500;++j) p[j]=(openrve_point){(64+j%25*20)*128,(48+j/25*16)*128};
    for (unsigned i=0;i<sizeof counts/sizeof *counts;++i) {
        unsigned n=counts[i];
        openrve_lk_config c={.width=W,.height=H,.capacity=n,.max_level=3};
        openrve_lk *lk;
        OK(openrve_lk_create(device,&c,&lk));
        upload(lk,3);
        openrve_lk_request r={.count=n,.max_iter=10,.eps=32,.min_eig=100,.points=p};
        OK(openrve_lk_run(lk,&r,first,n));
        OK(openrve_lk_submit(lk,&r));
        identify_fence(openrve_lk_fence_fd(lk));
        OK(openrve_lk_wait(lk,2000,out,n));
        unsigned wrong=0;
        for (unsigned k=0;k<n;++k)
            wrong+=!out[k].status || out[k].error || out[k].point.x!=p[k].x ||
                   out[k].point.y!=p[k].y || first[k].status!=out[k].status ||
                   first[k].error!=out[k].error || first[k].point.x!=out[k].point.x ||
                   first[k].point.y!=out[k].point.y;
        printf("capacity n=%u wrong=%u\n",n,wrong);
        failures+=wrong;
        OK(openrve_lk_destroy(lk));
    }
}

static void fractional(void)
{
    double e7[512],e11[512],end[512];
    unsigned n=0;
    texture();
    openrve_lk *lk=workspace(0,1);
    for (unsigned j=0;j<8;++j) {
        int dx=(int[]){32,64,96,160,224,384,472,1568}[j];
        shift(dx);seed_points(dx);upload(lk,0);
        for (int i=0;i<N;++i) {
            points[i].x+=i*11%128;points[i].y+=i*23%128;
            prior[i].x=points[i].x+dx-64;prior[i].y=points[i].y+32;
        }
        run(lk,result,1,10,100,0);
        for (unsigned i=0;i<N;++i) {
            openrve_point q=result[i].point;
            if (!result[i].status || q.x<6*128 || q.y<6*128 ||
                q.x>=(W-6)*128 || q.y>=(H-6)*128) continue;
            e7[n]=fabs(residual(i,q,3)-result[i].error/128.);
            e11[n]=fabs(residual(i,q,5)-result[i].error/128.);
            end[n]=hypot(q.x-points[i].x-dx,q.y-points[i].y)/128.;
            ++n;
        }
    }
    if (!n) exit(2);
    qsort(e7,n,sizeof *e7,compare);qsort(e11,n,sizeof *e11,compare);qsort(end,n,sizeof *end,compare);
    unsigned p50=(n-1)/2,p95=(95*n+99)/100-1;
    printf("fraction n=%u mae7=%.6f,%.6f,%.6f mae11=%.6f,%.6f,%.6f endpoint=%.6f,%.6f,%.6f\n",
           n,e7[p50],e7[p95],e7[n-1],e11[p50],e11[p95],e11[n-1],end[p50],end[p95],end[n-1]);
    OK(openrve_lk_destroy(lk));
}

/* Chain separate single-level calls. Keep image data identical for both
 * coordinate hypotheses and leave the hardware's native path untouched. */
static void phase(void)
{
    texture(); shift(472);
    openrve_lk *one[4];
    for (int l=0;l<4;++l) {
        openrve_lk_config c={.width=W>>l,.height=H>>l,.capacity=N};
        OK(openrve_lk_create(device,&c,&one[l]));
        for (int s=0;s<2;++s) {
            openrve_plane p={plane[s][l],W>>l,(W>>l)*(H>>l)};
            OK(openrve_lk_upload(one[l],s,&p,1));
        }
    }
    for (int last=1;last<=3;++last) {
        openrve_lk *native=workspace(last,1);
        upload(native,last);
        for (int it=1;it<=10;it+=9) {
            seed_points(472);
            openrve_point original[N],est[N];
            memcpy(original,points,sizeof original);
            memcpy(est,prior,sizeof est);
            run(native,result,1,it,100,0);
            for (int half=0;half<2;++half) {
                for (int l=last;l>=0;--l) {
                    int scale=1<<l,off=half*64*(scale-1);
                    for (int i=0;i<N;++i) {
                        points[i]=(openrve_point){(original[i].x-off)/scale,(original[i].y-off)/scale};
                        if (l==last) prior[i]=(openrve_point){(est[i].x-off)/scale,(est[i].y-off)/scale};
                        else prior[i]=(openrve_point){2*other[i].point.x+half*64,2*other[i].point.y+half*64};
                    }
                    run(one[l],other,1,it,100,0);
                }
                unsigned exact=0,valid=0;
                double worst=0;
                for (int i=0;i<N;++i) {
                    double e=hypot(result[i].point.x-other[i].point.x,result[i].point.y-other[i].point.y)/128.;
                    valid+=result[i].status && other[i].status;
                    exact+=e==0 && result[i].status && other[i].status;
                    if (e>worst) worst=e;
                }
                printf("phase last=%d it=%d half=%d valid=%u exact=%u max=%.5f\n",last,it,half,valid,exact,worst);
                if (!half) failures+=N-exact;
            }
        }
        OK(openrve_lk_destroy(native));
    }
    for (int i=0;i<4;++i) OK(openrve_lk_destroy(one[i]));
}

static unsigned magnitude(int i) { return (unsigned)abs(i); }

static void window(void)
{
    openrve_lk *lk=workspace(0,0);
    seed_points(0);
    memset(plane[0][0],20,W*H);
    for (int i=0;i<N;++i) {
        int cx=points[i].x/128,cy=points[i].y/128;
        for (int y=-12;y<=12;++y) for (int x=-12;x<=12;++x)
            plane[0][0][(cy+y)*W+cx+x]=2+(magnitude(17*x+29*y)*37+13*x*x+7*y*y)%46;
    }
    openrve_plane p={plane[1][0],W,W*H};
    openrve_plane a={plane[0][0],W,W*H};
    OK(openrve_lk_upload(lk,0,&a,1));
    unsigned moved=0,invalid=0,wrong=0,total=0;
    for (int k=-11;k<156;++k) {
        memcpy(plane[1][0],plane[0][0],W*H);
        for (int i=0;i<N;++i) {
            int cx=points[i].x/128,cy=points[i].y/128;
            int sad=k*N+i;
            int rad=k<0 ? -k-1 : 3;
            for (int y=-rad;y<=rad;++y) for (int x=-rad;x<=rad;++x) {
                int j=abs(7*y+x),delta;
                if (k<0) delta=abs(x)==rad || abs(y)==rad ? 64 : 0;
                else delta=sad/49+(j ? j<=(sad%49)/2 : sad%49%2);
                plane[1][0][(cy+y)*W+cx+x]+=delta;
            }
        }
        OK(openrve_lk_upload(lk,1,&p,1));
        run(lk,result,0,10,0,0);
        unsigned changed=0,miss=0,fail=0;
        for (int i=0;i<N;++i) {
            int rad=-k-1;
            int sad=k>=0 ? k*N+i : rad>3 ? 0 : rad ? 8*rad*64 : 64;
            unsigned raw=sad ? (128*sad-1)/49 : 0;
            changed+=points[i].x!=result[i].point.x || points[i].y!=result[i].point.y;
            miss+=!result[i].status;
            fail+=raw!=result[i].error;
            if (k>=0 && (sad==1960 || sad==1961 || sad==9983 || (raw!=result[i].error && !wrong && fail<4)))
                printf("sad=%d raw=%u predicted=%u\n",sad,result[i].error,raw);
        }
        if (k<0) printf("ring radius=%d raw=%u changed=%u invalid=%u errors=%u\n",
                        -k-1,result[0].error,changed,miss,fail);
        else { total+=N;moved+=changed;invalid+=miss;wrong+=fail; }
        failures+=changed+miss+fail;
    }
    printf("integer n=%u moved=%u invalid=%u errors=%u\n",total,moved,invalid,wrong);
    OK(openrve_lk_destroy(lk));
}

int optical(openrve_ctx *ctx,const char *mode)
{
    device=ctx;
    if (!strcmp(mode,"lk")) {
        translation();
        capacity();
        fractional();
        phase();
        window();
        printf("LK all failures=%u\n",failures);
    } else if (!strcmp(mode,"lk-track")) translation();
    else if (!strcmp(mode,"lk-phase")) phase();
    else if (!strcmp(mode,"lk-window")) window();
    else if (!strcmp(mode,"lk-cap")) capacity();
    else if (!strcmp(mode,"lk-frac")) fractional();
    else return 2;
    return failures ? 1 : 0;
}
