/* 实现授权所需的SHA-256摘要及HMAC-SHA256认证。
 * 算法依据FIPS 180-4和RFC 2104。
 */
#include "license_crypto.h"
#include <string.h>
typedef struct
{
    uint32_t h[8];
    uint64_t bytes;
    uint8_t block[64];
    size_t used;
} Sha;
static const uint32_t k[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
    0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
    0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
    0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
    0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
    0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
    0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
    0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
    0xc67178f2u};
/* 清除摘要及密钥中间值，使用volatile写避免被普通优化删除。 */
void lic_zero(void *p, size_t n)
{
    volatile uint8_t *v = (volatile uint8_t *)p;
    while (n--)
        *v++ = 0;
}
/* 比较认证值，逐字节累计差异，不提前退出。 */
int lic_equal(const uint8_t *a, const uint8_t *b, size_t n)
{
    size_t i;
    uint8_t d = 0;
    for (i = 0; i < n; i++)
        d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0;
}
/* 32位循环右移；调用中的位数均为1..31。 */
static uint32_t rr(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}
/* 单个512位分组压缩，所有整数按规范模2^32计算。 */
static void transform(Sha *s, const uint8_t p[64])
{
    uint32_t w[64], a, b, c, d, e, f, g, h, t1, t2;
    unsigned i;
    for (i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[i * 4] << 24) | ((uint32_t)p[i * 4 + 1] << 16) |
               ((uint32_t)p[i * 4 + 2] << 8) | p[i * 4 + 3];
    for (i = 16; i < 64; i++)
    {
        uint32_t x = w[i - 15], y = w[i - 2];
        w[i] = w[i - 16] + (rr(x, 7) ^ rr(x, 18) ^ (x >> 3)) + w[i - 7] +
               (rr(y, 17) ^ rr(y, 19) ^ (y >> 10));
    }
    a = s->h[0];
    b = s->h[1];
    c = s->h[2];
    d = s->h[3];
    e = s->h[4];
    f = s->h[5];
    g = s->h[6];
    h = s->h[7];
    for (i = 0; i < 64; i++)
    {
        t1 = h + (rr(e, 6) ^ rr(e, 11) ^ rr(e, 25)) + ((e & f) ^ ((~e) & g)) + k[i] + w[i];
        t2 = (rr(a, 2) ^ rr(a, 13) ^ rr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    s->h[0] += a;
    s->h[1] += b;
    s->h[2] += c;
    s->h[3] += d;
    s->h[4] += e;
    s->h[5] += f;
    s->h[6] += g;
    s->h[7] += h;
    lic_zero(w, sizeof(w));
}
/* 设置SHA-256初始链值。 */
static void start(Sha *s)
{
    static const uint32_t init[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                     0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    memset(s, 0, sizeof(*s));
    memcpy(s->h, init, sizeof(init));
}
/* 分组累计输入，维护64位字节数。 */
static void update(Sha *s, const uint8_t *p, size_t n)
{
    s->bytes += (uint64_t)n;
    while (n)
    {
        size_t take = 64 - s->used;
        if (take > n)
            take = n;
        memcpy(s->block + s->used, p, take);
        s->used += take;
        p += take;
        n -= take;
        if (s->used == 64)
        {
            transform(s, s->block);
            s->used = 0;
        }
    }
}
/* 按标准补位并以大端输出摘要，清理上下文。 */
static void finish(Sha *s, uint8_t out[32])
{
    uint64_t bits = s->bytes * 8u;
    uint8_t pad[128] = {0x80}, len[8];
    size_t n = s->used < 56 ? 56 - s->used : 120 - s->used;
    unsigned i;
    for (i = 0; i < 8; i++)
        len[7 - i] = (uint8_t)(bits >> (8 * i));
    update(s, pad, n);
    update(s, len, 8);
    for (i = 0; i < 8; i++)
    {
        out[4 * i] = (uint8_t)(s->h[i] >> 24);
        out[4 * i + 1] = (uint8_t)(s->h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(s->h[i] >> 8);
        out[4 * i + 3] = (uint8_t)s->h[i];
    }
    lic_zero(s, sizeof(*s));
    lic_zero(pad, sizeof(pad));
}
/* data可在n=0时为空；调用方须保证非零长度指针有效。 */
void lic_sha256(const uint8_t *data, size_t n, uint8_t out[32])
{
    Sha s;
    start(&s);
    if (n)
        update(&s, data, n);
    finish(&s, out);
}
/* 本协议固定32字节密钥，不提供任意长度密钥接口，减少误用。 */
void lic_hmac(const uint8_t key[32], const uint8_t *data, size_t n, uint8_t out[32])
{
    Sha s;
    uint8_t pad[64], inner[32];
    unsigned i;
    for (i = 0; i < 64; i++)
        pad[i] = (uint8_t)((i < 32 ? key[i] : 0) ^ 0x36);
    start(&s);
    update(&s, pad, 64);
    if (n)
        update(&s, data, n);
    finish(&s, inner);
    for (i = 0; i < 64; i++)
        pad[i] = (uint8_t)((i < 32 ? key[i] : 0) ^ 0x5c);
    start(&s);
    update(&s, pad, 64);
    update(&s, inner, 32);
    finish(&s, out);
    lic_zero(inner, sizeof(inner));
    lic_zero(pad, sizeof(pad));
}
