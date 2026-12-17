/* 管理正式授权、12小时调试授权、计时及维护操作。 */
#include "license_internal.h"
#include <string.h>
static LicCore g;
/* 锁为工程提供的非阻塞锁，初始化本身必须在单线程启动阶段执行。 */
static LicenseResult enter(void)
{
    if (!g.bound)
        return LICENSE_E_NOT_READY;
    return g.port.try_lock(g.port.user);
}
/* 释放工程提供的模块锁。 */
static void leave(void)
{
    g.port.unlock(g.port.user);
}
/* 检查已加载状态及锁存故障；失败不放行。 */
static LicenseResult ready(void)
{
    if (g.fault != LICENSE_OK)
        return g.fault;
    return g.loaded ? LICENSE_OK : LICENSE_E_NOT_PROVISIONED;
}
/* 读取可信时间并检查回拨，异常锁存直到受控重新初始化。 */
static LicenseResult clock_now(uint64_t *now)
{
    LicenseResult r = g.port.read_time(g.port.user, now);
    if (r != LICENSE_OK || *now < g.config.min_time || *now > g.config.max_time)
    {
        g.fault = LICENSE_E_TIME;
        return g.fault;
    }
    if (*now < g.last_observed && g.last_observed - *now > g.config.rollback_tolerance_seconds)
    {
        g.fault = LICENSE_E_TIME_ROLLBACK;
        return g.fault;
    }
    if (*now > g.last_observed)
        g.last_observed = *now;
    return LICENSE_OK;
}
/* 统一提交事务；结果不确定时关闭服务，防止盲目重试。 */
static LicenseResult persist(const LicState *s)
{
    LicenseResult r = lic_save(&g, s);
    if (r != LICENSE_OK)
        g.fault = r;
    return r;
}
/* 授权操作提交成功后记录审计事件。 */
static void audit(LicenseEvent e, uint64_t now)
{
    if (g.port.audit)
        g.port.audit(g.port.user, e, now);
}
/* 取相应用途序号，保持正式/调试互不影响。 */
static uint32_t *seq(LicState *s, LicensePurpose p)
{
    return p == LICENSE_FORMAL ? &s->formal_seq : &s->debug_seq;
}
/* 拒绝未定义用途。 */
static int purpose_ok(LicensePurpose p)
{
    return p == LICENSE_FORMAL || p == LICENSE_DEBUG;
}
/* 回调缺失/配置无效均拒绝；不自动生成密钥，不自动激活空白存储。 */
LicenseResult License_Init(const LicensePort *port, const LicenseConfig *config)
{
    uint8_t id[LICENSE_MAX_ID_BYTES], all0 = 0, allf = 0;
    size_t n = 0, i;
    uint64_t now;
    LicenseResult r;
    lic_zero(&g, sizeof(g));
    if (!port || !config || !port->read_identity || !port->read_key || !port->read_time ||
        !port->read_slot || !port->erase_slot || !port->write_slot || !port->try_lock ||
        !port->unlock || !port->authorize)
        return LICENSE_E_NOT_READY;
    if (config->min_time == 0 || config->max_time <= config->min_time ||
        config->checkpoint_seconds == 0 || config->checkpoint_seconds > 86400 ||
        config->rollback_tolerance_seconds > 60 || config->max_failures == 0 ||
        config->max_failures > 1000 || config->retry_delay_seconds == 0 ||
        config->retry_delay_seconds > 86400)
        return LICENSE_E_ARGUMENT;
    g.port = *port;
    g.config = *config;
    r = port->try_lock(port->user);
    if (r != LICENSE_OK)
        return r;
    r = port->read_key(port->user, g.key);
    if (r != LICENSE_OK)
    {
        lic_zero(g.key, 32);
        port->unlock(port->user);
        return LICENSE_E_NOT_READY;
    }
    for (i = 0; i < 32; i++)
    {
        all0 |= g.key[i];
        allf |= (uint8_t)(g.key[i] ^ 0xff);
    }
    if (!all0 || !allf)
    {
        lic_zero(g.key, 32);
        port->unlock(port->user);
        return LICENSE_E_NOT_READY;
    }
    r = port->read_identity(port->user, id, sizeof(id), &n);
    if (r != LICENSE_OK || n == 0 || n > sizeof(id))
    {
        lic_zero(g.key, 32);
        port->unlock(port->user);
        return LICENSE_E_NOT_READY;
    }
    lic_sha256(id, n, g.identity_hash);
    lic_zero(id, sizeof(id));
    for (i = 0; i < 8; i++)
        g.device = (g.device << 8) | g.identity_hash[i];
    g.device >>= 4;
    g.bound = 1;
    r = lic_load(&g);
    if (r != LICENSE_OK)
    {
        g.fault = r;
        leave();
        return r;
    }
    g.last_observed = g.state.last_time;
    r = clock_now(&now);
    leave();
    return r;
}
/* 此接口绝不能由普通上电流程无条件调用；生产维护权限必须由工程独立验证。 */
LicenseResult License_Provision(void)
{
    LicState s;
    uint64_t now;
    LicenseResult r = enter();
    if (r != LICENSE_OK)
        return r;
    if (!g.blank || g.loaded)
    {
        leave();
        return LICENSE_E_DENIED;
    }
    r = g.port.authorize(g.port.user, LICENSE_MAINT_PROVISION);
    if (r != LICENSE_OK)
    {
        leave();
        return r;
    }
    r = clock_now(&now);
    if (r == LICENSE_OK)
    {
        memset(&s, 0, sizeof(s));
        s.formal_seq = 1;
        s.debug_seq = 1;
        s.last_time = now;
        r = persist(&s);
        if (r == LICENSE_OK)
        {
            g.fault = LICENSE_OK;
            audit(LICENSE_EVENT_PROVISION, now);
        }
    }
    leave();
    return r;
}
/* 用途独立序号。序号达到耗尽哨兵后禁止生成新的申请，不循环使用旧序号。 */
LicenseResult License_GetRequest(LicensePurpose p, char *out, size_t cap)
{
    LicenseResult r;
    if (!out || cap < 17 || !purpose_ok(p))
        return LICENSE_E_ARGUMENT;
    out[0] = '\0';
    r = enter();
    if (r != LICENSE_OK)
        return r;
    r = ready();
    if (r == LICENSE_OK)
    {
        uint32_t s = *seq(&g.state, p);
        r = s > LICENSE_SEQUENCE_MAX ? LICENSE_E_SEQUENCE : lic_request(g.device, s, out);
    }
    leave();
    return r;
}
/* 每次失败先持久化次数，达到限制后持久化锁定时间；断电不能简单清次数。 */
LicenseResult License_Submit(LicensePurpose p, const char *code)
{
    LicenseResult r;
    uint64_t now, base;
    uint16_t term = 0;
    LicState n;
    if (!purpose_ok(p) || !code)
        return LICENSE_E_ARGUMENT;
    r = enter();
    if (r != LICENSE_OK)
        return r;
    r = ready();
    if (r != LICENSE_OK)
    {
        leave();
        return r;
    }
    r = clock_now(&now);
    if (r != LICENSE_OK)
    {
        leave();
        return r;
    }
    if (now < g.state.lock_until)
    {
        leave();
        return LICENSE_E_THROTTLED;
    }
    r = lic_verify(g.device, *seq(&g.state, p), p, code, g.key, &term);
    if (r != LICENSE_OK)
    {
        if (r == LICENSE_E_CODE)
        {
            n = g.state;
            n.last_time = now;
            if (++n.failures >= g.config.max_failures)
            {
                if (now > UINT64_MAX - g.config.retry_delay_seconds)
                {
                    leave();
                    return LICENSE_E_OVERFLOW;
                }
                n.failures = 0;
                n.lock_until = now + g.config.retry_delay_seconds;
            }
            if (persist(&n) != LICENSE_OK)
                r = g.fault;
        }
        leave();
        return r;
    }
    if (p == LICENSE_FORMAL && (g.state.flags & LIC_PERPETUAL))
    {
        leave();
        return LICENSE_E_PERMANENT;
    }
    if (p == LICENSE_DEBUG && (g.state.flags & LIC_DEBUG_ACTIVE) && now < g.state.debug_until)
    {
        leave();
        return LICENSE_E_ALREADY;
    }
    n = g.state;
    n.failures = 0;
    n.lock_until = 0;
    n.last_time = now;
    (*seq(&n, p))++;
    if (p == LICENSE_FORMAL)
    {
        if (term == 1023)
        {
            n.flags |= LIC_PERPETUAL;
            n.formal_until = 0;
        }
        else
        {
            base = n.formal_until > now ? n.formal_until : now;
            if (base > UINT64_MAX - (uint64_t)term * 86400)
            {
                leave();
                return LICENSE_E_OVERFLOW;
            }
            n.formal_until = base + (uint64_t)term * 86400;
            if (n.formal_until > g.config.max_time)
            {
                leave();
                return LICENSE_E_OVERFLOW;
            }
        }
    }
    else
    {
        if (now > UINT64_MAX - 43200)
        {
            leave();
            return LICENSE_E_OVERFLOW;
        }
        n.flags |= LIC_DEBUG_ACTIVE;
        n.debug_until = now + 43200;
        if (n.debug_until > g.config.max_time)
        {
            leave();
            return LICENSE_E_OVERFLOW;
        }
    }
    r = persist(&n);
    if (r == LICENSE_OK)
        audit(p == LICENSE_FORMAL ? LICENSE_EVENT_FORMAL : LICENSE_EVENT_DEBUG, now);
    leave();
    return r;
}
/* 查询授权状态；故障时禁止授权放行，本接口不写存储。 */
LicenseResult License_GetStatus(LicenseStatus *out)
{
    LicenseResult r;
    uint64_t now = 0;
    if (!out)
        return LICENSE_E_ARGUMENT;
    memset(out, 0, sizeof(*out));
    out->result = LICENSE_E_NOT_READY;
    r = enter();
    if (r != LICENSE_OK)
    {
        out->result = r;
        return r;
    }
    r = ready();
    if (r == LICENSE_OK)
        r = clock_now(&now);
    out->formal_sequence = g.state.formal_seq;
    out->debug_sequence = g.state.debug_seq;
    out->formal_until = g.state.formal_until;
    out->debug_until = g.state.debug_until;
    if (r == LICENSE_OK)
    {
        out->perpetual = (g.state.flags & LIC_PERPETUAL) ? 1u : 0u;
        out->formal_valid = (out->perpetual || now < g.state.formal_until) ? 1u : 0u;
        out->debug_valid =
            ((g.state.flags & LIC_DEBUG_ACTIVE) && now < g.state.debug_until) ? 1u : 0u;
        out->operation_allowed = (out->formal_valid || out->debug_valid) ? 1u : 0u;
        if (out->formal_valid && !out->perpetual)
            out->formal_remaining_seconds = g.state.formal_until - now;
        if (out->debug_valid)
            out->debug_remaining_seconds = g.state.debug_until - now;
    }
    out->result = r;
    leave();
    return r;
}
/* 记录可信时间锚点，限制写入频率；到期退出调试时立即可靠保存。 */
LicenseResult License_Poll(void)
{
    LicenseResult r;
    uint64_t now;
    LicState n;
    int expired;
    r = enter();
    if (r != LICENSE_OK)
        return r;
    r = ready();
    if (r == LICENSE_OK)
        r = clock_now(&now);
    if (r == LICENSE_OK)
    {
        expired = (g.state.flags & LIC_DEBUG_ACTIVE) && now >= g.state.debug_until;
        if (expired ||
            (now >= g.state.last_time && now - g.state.last_time >= g.config.checkpoint_seconds))
        {
            n = g.state;
            n.last_time = now;
            if (expired)
            {
                n.flags &= ~LIC_DEBUG_ACTIVE;
                n.debug_until = 0;
            }
            r = persist(&n);
            if (r == LICENSE_OK && expired)
                audit(LICENSE_EVENT_DEBUG_EXPIRED, now);
        }
    }
    leave();
    return r;
}
/* 现场权限与二次确认由工程实现；仅在持久化提交后报告操作完成。 */
static LicenseResult maintenance(LicenseMaintenance action)
{
    LicenseResult r;
    uint64_t now;
    LicState n;
    LicensePurpose p = action == LICENSE_MAINT_CLEAR_FORMAL ? LICENSE_FORMAL : LICENSE_DEBUG;
    r = enter();
    if (r != LICENSE_OK)
        return r;
    r = ready();
    if (r == LICENSE_OK)
        r = g.port.authorize(g.port.user, action);
    if (r == LICENSE_OK)
        r = clock_now(&now);
    if (r != LICENSE_OK)
    {
        leave();
        return r;
    }
    n = g.state;
    if (*seq(&n, p) <= LICENSE_SEQUENCE_MAX)
        (*seq(&n, p))++;
    n.last_time = now;
    if (p == LICENSE_FORMAL)
    {
        n.flags &= ~LIC_PERPETUAL;
        n.formal_until = 0;
    }
    else
    {
        n.flags &= ~LIC_DEBUG_ACTIVE;
        n.debug_until = 0;
    }
    r = persist(&n);
    if (r == LICENSE_OK)
        audit(p == LICENSE_FORMAL ? LICENSE_EVENT_CLEAR : LICENSE_EVENT_STOP_DEBUG, now);
    leave();
    return r;
}
/* 工程维护入口：仅清正式授权并前移序号。 */
LicenseResult License_ClearFormal(void)
{
    return maintenance(LICENSE_MAINT_CLEAR_FORMAL);
}
/* 工程维护入口：停止调试，保留正式授权。 */
LicenseResult License_StopDebug(void)
{
    return maintenance(LICENSE_MAINT_STOP_DEBUG);
}
