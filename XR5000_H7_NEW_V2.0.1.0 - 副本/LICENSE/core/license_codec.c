/* 生成申请码，解析正式授权码与调试码，并执行HMAC认证。 */
#include "license_internal.h"
#include <string.h>
static const char alphabet[] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";
/* 按最低有效位编号读取80位缓冲区。 */
static unsigned bit(const uint8_t b[10], unsigned i)
{
    return (unsigned)((b[9 - i / 8] >> (i % 8)) & 1u);
}
/* 按最低有效位编号写入80位缓冲区。 */
static void setbit(uint8_t b[10], unsigned i)
{
    b[9 - i / 8] |= (uint8_t)(1u << (i % 8));
}
/* 以固定大端顺序输出字段，避免CPU字节序依赖。 */
static void be(uint8_t *p, uint64_t v, unsigned n)
{
    unsigned i;
    for (i = 0; i < n; i++)
        p[n - 1 - i] = (uint8_t)(v >> (8 * i));
}
/* device必须为60位，sequence为1..最大值；out始终17字节含NUL。 */
LicenseResult lic_request(uint64_t device, uint32_t sequence, char out[17])
{
    uint8_t raw[10] = {0}, mixed[10] = {0};
    unsigned i, j;
    if (!out || device >> 60 || sequence == 0 || sequence > LICENSE_SEQUENCE_MAX)
        return LICENSE_E_ARGUMENT;
    for (i = 0; i < 20; i++)
        if ((sequence >> i) & 1u)
            setbit(raw, i);
    for (i = 0; i < 60; i++)
        if ((device >> i) & UINT64_C(1))
            setbit(raw, i + 20);
    for (i = 0; i < 80; i++)
        if (bit(raw, i))
            setbit(mixed, (37 * i) % 80);
    for (i = 0; i < 16; i++)
    {
        unsigned v = 0;
        for (j = 0; j < 5; j++)
            v = (v << 1) | bit(mixed, 79 - i * 5 - j);
        out[i] = alphabet[v];
    }
    out[16] = '\0';
    return LICENSE_OK;
}
/* 输入扫描上限128字符，避免不受限扫描；调用方必须传有效NUL字符串。 */
static int decode(const char *text, uint64_t *value)
{
    unsigned i, count = 0;
    uint64_t v = 0;
    if (!text)
        return 0;
    for (i = 0; i < 128; i++)
    {
        unsigned char c = (unsigned char)text[i];
        const char *p;
        if (c == 0)
        {
            if (count != 12)
                return 0;
            *value = v;
            return 1;
        }
        if (c == '-' || c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f')
            continue;
        if (c >= 'a' && c <= 'z')
            c = (unsigned char)(c - 'a' + 'A');
        p = strchr(alphabet, (int)c);
        if (!p || count == 12)
            return 0;
        v = (v << 5) | (uint64_t)(p - alphabet);
        count++;
    }
    return 0;
}
/* 只在认证成功后写duration；用途必须由主机入口显式指定。 */
LicenseResult lic_verify(uint64_t device, uint32_t sequence, LicensePurpose purpose,
                         const char *text, const uint8_t key[32], uint16_t *duration)
{
    static const uint8_t formal_domain[] = "XR5000-LICENSE", debug_domain[] = "XR5000-DEBUG";
    uint64_t v;
    uint16_t term;
    unsigned version, i;
    uint8_t data[30], mac[32], received[6];
    size_t n;
    if (!key || !duration || device >> 60 ||
        (purpose != LICENSE_FORMAL && purpose != LICENSE_DEBUG))
        return LICENSE_E_ARGUMENT;
    if (sequence == 0 || sequence > LICENSE_SEQUENCE_MAX)
        return LICENSE_E_SEQUENCE;
    if (!decode(text, &v))
        return LICENSE_E_CODE;
    version = (unsigned)(v >> 58);
    term = (uint16_t)((v >> 48) & 0x3ffu);
    if (version != (unsigned)purpose || term == 0 || (purpose == LICENSE_DEBUG && term != 12))
        return LICENSE_E_CODE;
    n = purpose == LICENSE_FORMAL ? sizeof(formal_domain) : sizeof(debug_domain);
    memcpy(data, purpose == LICENSE_FORMAL ? formal_domain : debug_domain, n);
    be(data + n, device, 8);
    n += 8;
    be(data + n, sequence, 4);
    n += 4;
    data[n++] = (uint8_t)version;
    be(data + n, term, 2);
    n += 2;
    lic_hmac(key, data, n, mac);
    for (i = 0; i < 6; i++)
        received[5 - i] = (uint8_t)(v >> (8 * i));
    i = (unsigned)lic_equal(received, mac, 6);
    lic_zero(mac, sizeof(mac));
    lic_zero(data, sizeof(data));
    if (!i)
        return LICENSE_E_CODE;
    *duration = term;
    return LICENSE_OK;
}
