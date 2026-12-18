// SPDX-License-Identifier: MIT
#include "check.h"
#include "ops/lk.h"
#ifdef __linux__
#include <fcntl.h>
#include <unistd.h>

/* Exercise the real fd table without opening a device. A duplicate must
 * remain readable after the source fd closes and must not survive exec. */
static void export_fd(void)
{
    int p[2];
    CHECK(!pipe(p));
    openrve_buf b={.fd=p[0]};
    atomic_init(&b.retired,0);
    int fd=openrve_buf_export_fd(&b);
    CHECK(fd>=0 && fd!=p[0] && fcntl(fd,F_GETFD)==FD_CLOEXEC);
    CHECK(!close(p[0]) && write(p[1],"x",1)==1);
    char c;
    CHECK(read(fd,&c,1)==1 && c=='x');
    CHECK(!close(fd) && !close(p[1]));
}
#endif

static void matrix(void)
{
    const uint32_t bus = 0x800000;
    for (unsigned last = 0; last < 4; ++last) {
        openrve_lk_config c = {.width=640, .height=400, .max_level=last, .capacity=500,
            .stride={{640,320,160,80},{656,352,208,144}}};
        orve_layout l;
        CHECK(!orve_plan(&c,&l));
        CHECK(l.slot[0] == 0 && l.slot[1] < l.table[0]);
        for (unsigned n = 1; n <= 500; ++n) {
            for (unsigned init = 0; init <= 1; ++init) {
                unsigned a = n % 2, b = 1-a;
                openrve_lk_request r = {.prev_slot=a, .count=n, .max_iter=20,
                                        .eps=2047, .min_eig=255, .use_init_flow=init};
                orve_packet p;
                CHECK(!orve_pack(&l,bus,l.bytes,&r,&p));
                uint32_t *w = p.word;
                CHECK(w[18]==1 && w[22]==5 && w[27]==0x018f027f);
                CHECK(w[43]==(last*0x1000000u + 0xffa7ffu));
                CHECK(w[44]==(init*0x1000000u + n*256 + 33));
                CHECK(w[34]==w[47] && w[34]==bus+l.table[1]);
                CHECK(w[38]==bus+l.table[0] && w[35]==bus+l.table[2] && w[36]==bus+l.table[3]);
                for (unsigned i=0; i<4; ++i) {
                    uint32_t step=w[i<2 ? 28+i : 43+i];
                    if (i>last) {
                        CHECK(!step && !w[30+i] && !w[39+i]);
                        continue;
                    }
                    CHECK((step & 65535)==c.stride[a][i] && (step>>16)==c.stride[b][i]);
                    for (unsigned s=0; s<2; ++s) {
                        uint32_t addr=w[(s==a?30:39)+i];
                        CHECK(addr==bus+l.offset[s][i] && !(addr%64));
                        uint32_t stop=i<last ? l.offset[s][i+1] : (s ? l.table[0] : l.slot[1]);
                        CHECK(addr-bus + c.stride[s][i]*(c.height>>i) <= stop);
                    }
                }
                for (unsigned i=0;i<58;++i)
                    if (i!=18 && i!=22 && (i<27 || i==37 || i>47)) CHECK(!w[i]);
            }
        }
    }
}

int main(void)
{
#ifdef __linux__
    export_fd();
#else
    CHECK(openrve_buf_export_fd(NULL)==-ENOTSUP);
#endif
    matrix();
    CHECK(!orve_range(0xfffff000,4096,4096));
    CHECK(orve_range(0xfffff000,8192,4096)==-ERANGE);
    CHECK(orve_range(0x100000000ULL,4096,4096)==-ERANGE);
    CHECK(orve_range(0,4096,4096) && orve_range(4097,4096,4096));
    CHECK(orve_range(4096,4097,4096) && orve_range(4096,0,4096));
    CHECK(orve_range(4096,UINT64_MAX,4096) && orve_range(4096,4096,0));
    openrve_lk_config c = {.width=641,.height=401,.max_level=3,.capacity=1};
    orve_layout l;
    CHECK(!orve_plan(&c,&l));
    CHECK(l.pitch[0][0]==656 && l.pitch[1][3]==96);
    CHECK(l.table[1]-l.table[0]==128 && l.bytes==l.guard[3]+64);
    uint32_t small=l.bytes;
    c.capacity=500;
    CHECK(!orve_plan(&c,&l) && l.bytes>small);
#define BAD_CFG(field,value) do { openrve_lk_config bad=c; bad.field=(value); \
    CHECK(orve_plan(&bad,&l)==-EINVAL); } while (0)
    BAD_CFG(width,0); BAD_CFG(height,7); BAD_CFG(max_level,4); BAD_CFG(width,4097);
    BAD_CFG(height,4097); BAD_CFG(capacity,0); BAD_CFG(capacity,501);
    BAD_CFG(stride[0][1],320); BAD_CFG(stride[1][0],657); BAD_CFG(stride[1][3],65536);
    c.width=c.height=4096;
    c.stride[1][0]=65520;
    CHECK(!orve_plan(&c,&l));
    openrve_lk_request r={.count=1,.max_iter=1};
    orve_packet p;
    CHECK(!orve_pack(&l,4096,l.bytes,&r,&p));
    CHECK(p.word[27]==0xfff0fff && p.word[43]==0x3000800);
    CHECK(orve_pack(&l,4096,l.bytes-1,&r,&p)==-ERANGE);
    CHECK(orve_pack(&l,0xfffff000,l.bytes,&r,&p)==-ERANGE);
#define BAD_REQ(field,value) do { openrve_lk_request bad=r; bad.field=(value); \
    CHECK(orve_pack(&l,4096,l.bytes,&bad,&p)==-EINVAL); } while (0)
    BAD_REQ(max_iter,0); BAD_REQ(max_iter,21); BAD_REQ(eps,2048); BAD_REQ(min_eig,256);
    BAD_REQ(count,0); BAD_REQ(count,501); BAD_REQ(prev_slot,2); BAD_REQ(use_init_flow,2);
    puts("4000 packet cases plus layout, parameter and bus boundaries passed");
    return 0;
}
