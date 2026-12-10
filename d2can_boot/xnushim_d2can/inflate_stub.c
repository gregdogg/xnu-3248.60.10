#include <stdint.h>

/* Minimal freestanding DEFLATE/zlib decompressor for 0x80208000 -> 0x80301000 */
typedef struct {
    const uint8_t *src;
    uint32_t bitbuf, bitcnt;
} bs_t;

static inline uint32_t bits(bs_t *b, int n) {
    while (b->bitcnt < (uint32_t)n) {
        b->bitbuf |= (uint32_t)(*b->src++) << b->bitcnt;
        b->bitcnt += 8;
    }
    uint32_t v = b->bitbuf & ((1u << n) - 1u);
    b->bitbuf >>= n;
    b->bitcnt -= n;
    return v;
}

typedef struct { uint16_t cnt[16], sym[288]; } huff_t;

static void build_huff(huff_t *h, const uint8_t *len, int n) {
    uint16_t offs[16];
    for (int i = 0; i < 16; i++) h->cnt[i] = 0;
    for (int i = 0; i < n; i++) h->cnt[len[i]]++;
    h->cnt[0] = 0;
    uint16_t sum = 0;
    for (int i = 1; i < 16; i++) { offs[i] = sum; sum += h->cnt[i]; }
    for (int i = 0; i < n; i++) if (len[i]) h->sym[offs[len[i]]++] = i;
}

static int dec_sym(bs_t *b, const huff_t *h) {
    int code = 0, first = 0, idx = 0;
    for (int l = 1; l < 16; l++) {
        code |= bits(b, 1);
        int c = h->cnt[l];
        if (code - c < first) return h->sym[idx + (code - first)];
        idx += c; first = (first + c) << 1; code <<= 1;
    }
    return -1;
}

void inflate_boot(const uint8_t *zsrc, uint8_t *dst, uint32_t tramp) {
    static const uint16_t lbase[29] = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const uint8_t lext[29]   = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const uint16_t dbase[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const uint8_t dext[30]   = {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    static const uint8_t clord[19]  = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};

    bs_t b = { zsrc + 2, 0, 0 }; /* skip 2-byte zlib header */
    uint8_t *out = dst;
    int last = 0;
    while (!last) {
        last = bits(&b, 1);
        int type = bits(&b, 2);
        if (type == 0) {
            b.bitbuf = 0; b.bitcnt = 0;
            uint16_t len = b.src[0] | (b.src[1] << 8);
            b.src += 4;
            while (len--) *out++ = *b.src++;
        } else {
            huff_t hl, hd;
            uint8_t lens[320];
            if (type == 1) {
                for (int i = 0; i < 144; i++) lens[i] = 8;
                for (int i = 144; i < 256; i++) lens[i] = 9;
                for (int i = 256; i < 280; i++) lens[i] = 7;
                for (int i = 280; i < 288; i++) lens[i] = 8;
                build_huff(&hl, lens, 288);
                for (int i = 0; i < 32; i++) lens[i] = 5;
                build_huff(&hd, lens, 32);
            } else {
                int nlit = bits(&b, 5) + 257, ndist = bits(&b, 5) + 1, ncl = bits(&b, 4) + 4;
                for (int i = 0; i < 19; i++) lens[i] = 0;
                for (int i = 0; i < ncl; i++) lens[clord[i]] = bits(&b, 3);
                build_huff(&hl, lens, 19);
                int idx = 0;
                while (idx < nlit + ndist) {
                    int s = dec_sym(&b, &hl);
                    if (s < 16) lens[idx++] = s;
                    else if (s == 16) { int c = bits(&b, 2) + 3; uint8_t v = lens[idx - 1]; while (c--) lens[idx++] = v; }
                    else if (s == 17) { int c = bits(&b, 3) + 3; while (c--) lens[idx++] = 0; }
                    else { int c = bits(&b, 7) + 11; while (c--) lens[idx++] = 0; }
                }
                build_huff(&hl, lens, nlit);
                build_huff(&hd, lens + nlit, ndist);
            }
            for (;;) {
                int s = dec_sym(&b, &hl);
                if (s < 256) *out++ = (uint8_t)s;
                else if (s == 256) break;
                else {
                    s -= 257;
                    uint32_t len = lbase[s] + bits(&b, lext[s]);
                    int d = dec_sym(&b, &hd);
                    uint32_t dist = dbase[d] + bits(&b, dext[d]);
                    const uint8_t *ref = out - dist;
                    while (len--) *out++ = *ref++;
                }
            }
        }
    }
    __asm__ volatile("dsb\nisb\nbx %0" :: "r"(tramp));
}
