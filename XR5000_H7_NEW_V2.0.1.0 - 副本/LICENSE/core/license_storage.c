/* 双槽保存授权记录：主体写入回读后提交，全部验证成功才更新内存状态。
 * 已提交记录认证失败时拒绝回退，防止旧授权码重新生效。
 */
#include "license_internal.h"
#include <string.h>
static const uint8_t committed[8] = {'C', 'O', 'M', 'M', 'I', 'T', '1', '!'};
/* 持久化整数统一小端编码，不直接写入C结构体。 */
static void put(uint8_t *p, uint64_t n, unsigned bytes)
{
    unsigned i;
    for (i = 0; i < bytes; i++)
        p[i] = (uint8_t)(n >> (8 * i));
}
/* 解码固定小端整数，避开对齐/填充差异。 */
static uint64_t get(const uint8_t *p, unsigned bytes)
{
    unsigned i;
    uint64_t n = 0;
    for (i = 0; i < bytes; i++)
        n |= (uint64_t)p[i] << (8 * i);
    return n;
}
/* 只有全FF才被认为是擦除态。 */
static int erased(const uint8_t *p, size_t n)
{
    size_t i;
    for (i = 0; i < n; i++)
        if (p[i] != 0xff)
            return 0;
    return 1;
}
/* 存储认证额外绑定完整身份摘要；不是只绑定被截断的60位短标识。 */
static void tag(LicCore *g, const uint8_t body[120], uint8_t out[32])
{
    static const uint8_t domain[] = "XR5000-STATE";
    uint8_t m[sizeof(domain) + 120 + 32];
    memcpy(m, domain, sizeof(domain));
    memcpy(m + sizeof(domain), body, 120);
    memcpy(m + sizeof(domain) + 120, g->identity_hash, 32);
    lic_hmac(g->key, m, sizeof(m), out);
    lic_zero(m, sizeof(m));
}
/* 构造带版本与认证标签的160字节记录，提交标记暂留FF。 */
static void pack(LicCore *g, const LicState *s, uint8_t b[160])
{
    memset(b, 0, 160);
    memcpy(b, "LIC1", 4);
    put(b + 4, 1, 4);
    put(b + 8, 160, 4);
    put(b + 16, g->device, 8);
    put(b + 24, s->generation, 8);
    put(b + 32, s->formal_seq, 4);
    put(b + 36, s->debug_seq, 4);
    put(b + 40, s->formal_until, 8);
    put(b + 48, s->debug_until, 8);
    put(b + 56, s->last_time, 8);
    put(b + 64, s->lock_until, 8);
    put(b + 72, s->flags, 4);
    put(b + 76, s->failures, 4);
    tag(g, b, b + 120);
    memset(b + 152, 0xff, 8);
}
/* 返回0表示未提交，1表示有效，-1表示已提交但损坏，必须故障关闭。 */
static int unpack(LicCore *g, const uint8_t b[160], LicState *s)
{
    uint8_t mac[32];
    unsigned i;
    if (!lic_equal(b + 152, committed, 8))
    {
        /* 全FF表示尚未开始提交；部分标记可能是断电或已提交标记损坏。
         * 无法可靠区分时不退回旧序号，要求受控维修，防止旧码重新有效。 */
        return erased(b + 152, 8) ? 0 : -1;
    }
    if (memcmp(b, "LIC1", 4) || get(b + 4, 4) != 1 || get(b + 8, 4) != 160 ||
        get(b + 16, 8) != g->device)
        return -1;
    for (i = 12; i < 16; i++)
        if (b[i])
            return -1;
    for (i = 80; i < 120; i++)
        if (b[i])
            return -1;
    tag(g, b, mac);
    i = (unsigned)lic_equal(mac, b + 120, 32);
    lic_zero(mac, sizeof(mac));
    if (!i)
        return -1;
    s->generation = get(b + 24, 8);
    s->formal_seq = (uint32_t)get(b + 32, 4);
    s->debug_seq = (uint32_t)get(b + 36, 4);
    s->formal_until = get(b + 40, 8);
    s->debug_until = get(b + 48, 8);
    s->last_time = get(b + 56, 8);
    s->lock_until = get(b + 64, 8);
    s->flags = (uint32_t)get(b + 72, 4);
    s->failures = (uint32_t)get(b + 76, 4);
    if (!s->generation || !s->formal_seq || s->formal_seq > LIC_SEQ_EXHAUSTED || !s->debug_seq ||
        s->debug_seq > LIC_SEQ_EXHAUSTED || (s->flags & ~(LIC_PERPETUAL | LIC_DEBUG_ACTIVE)) ||
        ((s->flags & LIC_PERPETUAL) && s->formal_until) ||
        (!(s->flags & LIC_DEBUG_ACTIVE) && s->debug_until) || s->last_time < g->config.min_time ||
        s->last_time > g->config.max_time)
        return -1;
    return 1;
}
/* 任意读取错误均报存储故障，不把读取失败的槽当作空白或旧副本。 */
LicenseResult lic_load(LicCore *g)
{
    uint8_t b[2][160];
    LicState s[2];
    int valid[2];
    unsigned i, selected;
    g->blank = 0;
    for (i = 0; i < 2; i++)
    {
        if (g->port.read_slot(g->port.user, i, 0, b[i], 160) != LICENSE_OK)
            return LICENSE_E_STORAGE;
        valid[i] = unpack(g, b[i], &s[i]);
        if (valid[i] < 0)
            return LICENSE_E_INTEGRITY;
    }
    g->blank = erased(b[0], 160) && erased(b[1], 160);
    if (valid[0] != 1 && valid[1] != 1)
        return g->blank ? LICENSE_E_NOT_PROVISIONED : LICENSE_E_INTEGRITY;
    if (valid[0] == 1 && valid[1] == 1 && s[0].generation == s[1].generation &&
        memcmp(b[0], b[1], 152))
        return LICENSE_E_INTEGRITY;
    selected = valid[0] == 1 ? 0u : 1u;
    if (valid[1] == 1 && (valid[0] != 1 || s[1].generation > s[0].generation))
        selected = 1;
    g->state = s[selected];
    g->active_slot = selected;
    g->loaded = 1;
    return LICENSE_OK;
}
/* 失败后RAM不生效，调用方锁定服务并要求重新Init；写入可能已经完成。 */
LicenseResult lic_save(LicCore *g, const LicState *next)
{
    uint8_t body[160], check[160];
    LicState n = *next;
    unsigned target = g->loaded ? 1u - g->active_slot : 0u;
    if (g->state.generation == UINT64_MAX)
        return LICENSE_E_OVERFLOW;
    n.generation = g->state.generation + 1;
    pack(g, &n, body);
    if (g->port.erase_slot(g->port.user, target) != LICENSE_OK)
        return LICENSE_E_STORAGE;
    if (g->port.write_slot(g->port.user, target, 0, body, 152) != LICENSE_OK)
        return LICENSE_E_STORAGE;
    if (g->port.read_slot(g->port.user, target, 0, check, 160) != LICENSE_OK ||
        !lic_equal(check, body, 160))
        return LICENSE_E_STORAGE;
    if (g->port.write_slot(g->port.user, target, 152, committed, 8) != LICENSE_OK)
        return LICENSE_E_STORAGE;
    memcpy(body + 152, committed, 8);
    if (g->port.read_slot(g->port.user, target, 0, check, 160) != LICENSE_OK ||
        !lic_equal(check, body, 160))
        return LICENSE_E_STORAGE;
    g->state = n;
    g->active_slot = target;
    g->loaded = 1;
    g->blank = 0;
    return LICENSE_OK;
}
