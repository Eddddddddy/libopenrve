// SPDX-License-Identifier: MIT
/* Independent scalar model. Window, border and convergence choices here are
 * test parameters, not claims about the silicon. */
#include "check.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

enum { W=256, H=192, R=4 };
typedef struct { uint8_t data[H][W]; int w,h; } image;
typedef struct { double x,y; } point;
static image a[4], b[4];

static int clip(int i, int n)
{
    return i < 0 ? 0 : (i < n ? i : n-1);
}

static void down(const image *src, image *out, int box)
{
    static const int g[] = {1,4,6,4,1};
    out->w=src->w/2;
    out->h=src->h/2;
    for (int y=0;y<out->h;++y) for (int x=0;x<out->w;++x) {
        int sum=0, scale=box?4:256;
        for (int j=box?0:-2;j<=(box?1:2);++j)
            for (int i=box?0:-2;i<=(box?1:2);++i)
                sum+=(box?1:g[j+2]*g[i+2]) *
                     src->data[clip(2*y+j,src->h)][clip(2*x+i,src->w)];
        out->data[y][x]=(uint8_t)((sum+scale/2)/scale);
    }
}

static void verify_sampling(void)
{
    a[0].w=32; a[0].h=24;
    for (int y=0;y<24;++y) for (int x=0;x<32;++x) a[0].data[y][x]=2*x+4*y;
    for (int box=0;box<2;++box) {
        down(a,a+1,box);
        for (int y=0;y<12;++y) for (int x=0;x<16;++x) {
            int expected=4*x+8*y+box*3;
            if (!box) {
                /* Exact replicated-border ramp response in sixteenths. */
                int delta=(x==0?12:x==15?-2:0)+(y==0?24:y==11?-4:0);
                expected=(16*expected+delta+8)/16;
            }
            CHECK(a[1].data[y][x]==expected);
        }
    }
}

static double sample(const image *im, double x, double y)
{
    int i=(int)x,j=(int)y;
    double u=x-i,v=y-j;
    const uint8_t *p=&im->data[j][i], *q=&im->data[j+1][i];
    return (1-v)*((1-u)*p[0]+u*p[1])+v*((1-u)*q[0]+u*q[1]);
}

static int fits(const image *im, point p)
{
    return p.x>=R+1 && p.y>=R+1 && p.x<im->w-R-2 && p.y<im->h-R-2;
}

static int solve(const image *src, const image *dst, point p, point *q)
{
    if (!fits(src,p)) return 0;
    for (int k=0;k<20;++k) {
        if (!fits(dst,*q)) return 0;
        double xx=0,xy=0,yy=0,xt=0,yt=0,cost=0;
        for (int j=-R;j<=R;++j) for (int i=-R;i<=R;++i) {
            double x=p.x+i,y=p.y+j;
            double gx=0.5*(sample(src,x+1,y)-sample(src,x-1,y));
            double gy=0.5*(sample(src,x,y+1)-sample(src,x,y-1));
            double dt=sample(src,x,y)-sample(dst,q->x+i,q->y+j);
            cost+=dt*dt;
            xx+=gx*gx; xy+=gx*gy; yy+=gy*gy; xt+=gx*dt; yt+=gy*dt;
        }
        double det=xx*yy-xy*xy;
        if (det<1e-6) return 0;
        double dx=(yy*xt-xy*yt)/det, dy=(xx*yt-xy*xt)/det;
        /* A full linearized step can overshoot on coarsely sampled texture.
         * Keep the estimate with lower measured patch residual. */
        for (;;) {
            if (dx*dx+dy*dy<1e-7) return 1;
            point trial={q->x+dx,q->y+dy};
            if (fits(dst,trial)) {
                double next=0;
                for (int j=-R;j<=R;++j) for (int i=-R;i<=R;++i) {
                    double diff=sample(src,p.x+i,p.y+j)-sample(dst,trial.x+i,trial.y+j);
                    next+=diff*diff;
                }
                if (next<cost) { *q=trial; break; }
            }
            dx*=.5;
            dy*=.5;
        }
    }
    return fits(dst,*q);
}

static int track(int last, int box, point p, point *q)
{
    double scale=1<<last, phase=box?(scale-1)*0.5:0;
    q->x=(q->x-phase)/scale; q->y=(q->y-phase)/scale;
    for (int i=last;i>=0;--i) {
        scale=1<<i;
        phase=box?(scale-1)*0.5:0;
        point u={(p.x-phase)/scale,(p.y-phase)/scale};
        if (!solve(&a[i],&b[i],u,q)) return 0;
        if (i) {
            q->x=q->x*2+box*0.5;
            q->y=q->y*2+box*0.5;
        }
    }
    return 1;
}

static void render(image *im, point d)
{
    im->w=W; im->h=H;
    for (int j=0;j<H;++j) for (int i=0;i<W;++i) {
        double x=i-d.x,y=j-d.y;
        double value=125+40*sin(.22*x+.09*y)+35*cos(.27*y-.04*x)
                     +21*sin(.11*x-.31*y)+18*cos(.17*x+.23*y);
        im->data[j][i]=(uint8_t)lround(value);
    }
}

int main(void)
{
    verify_sampling();
    const point shifts[]={{0,0},{3,-2},{.375,-.625},{48,0}};
    render(a,(point){0,0});
    double worst=0;
    unsigned count=0;
    for (unsigned m=0;m<sizeof(shifts)/sizeof(*shifts);++m) {
        point d=shifts[m];
        render(b,d);
        for (int box=0;box<2;++box) {
            for (int i=1;i<4;++i) {
                down(&a[i-1],&a[i],box);
                down(&b[i-1],&b[i],box);
            }
            for (int last=0;last<4;++last)
                for (int y=72;y<=120;y+=24) for (int x=72;x<=132;x+=20) {
                    point p={x+.25,y+.5}, q=p;
                    if (m==3) { q.x+=47; q.y+=.5; }
                    CHECK(track(last,box,p,&q));
                    double err=hypot(q.x-p.x-d.x,q.y-p.y-d.y);
                    if (err>worst) worst=err;
                    ++count;
                }
        }
    }
    printf("CPU reference: %u tracks, worst endpoint error %.6f px\n",count,worst);
    CHECK(worst<.10);
    memset(a[0].data,42,sizeof(a[0].data));
    point p={90,90};
    CHECK(!solve(a,b,p,&p));
    return 0;
}
