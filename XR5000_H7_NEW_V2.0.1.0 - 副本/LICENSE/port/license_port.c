/* 授权适配接口：密钥读取已配置，身份、时间、存储和维护权限待接入。 */
#include "license_port.h"
#if defined(XR5000_LICENSE_LOCAL_KEY_ENABLED) && XR5000_LICENSE_LOCAL_KEY_ENABLED
#include "license_key_local.h"
#include <string.h>
#endif
/* 待接入：读取稳定、完整的设备身份字节。 */
static LicenseResult identity(void *u, uint8_t *p, size_t cap, size_t *n)
{
    (void)u;
    (void)p;
    (void)cap;
    if (n)
        *n = 0;
    return LICENSE_E_NOT_READY;
}
/* 读取32字节授权密钥；未启用密钥配置时返回NOT_READY。 */
static LicenseResult key(void *u, uint8_t p[32])
{
    (void)u;
#if defined(XR5000_LICENSE_LOCAL_KEY_ENABLED) && XR5000_LICENSE_LOCAL_KEY_ENABLED
    memcpy(p, license_project_key, LICENSE_KEY_BYTES);
    return LICENSE_OK;
#else
    (void)p;
    return LICENSE_E_NOT_READY;
#endif
}
/* 待接入：读取可信UTC秒，RTC异常返回TIME。 */
static LicenseResult utc(void *u, uint64_t *p)
{
    (void)u;
    if (p)
        *p = 0;
    return LICENSE_E_NOT_READY;
}
/* 待接入：读取授权存储槽，成功时必须填满缓冲区。 */
static LicenseResult read_slot(void *u, unsigned s, uint32_t o, uint8_t *p, size_t n)
{
    (void)u;
    (void)s;
    (void)o;
    (void)p;
    (void)n;
    return LICENSE_E_NOT_READY;
}
/* 待接入：擦除指定授权槽，两槽使用独立擦除单元。 */
static LicenseResult erase_slot(void *u, unsigned s)
{
    (void)u;
    (void)s;
    return LICENSE_E_NOT_READY;
}
/* 待接入：写入授权槽，确认实际写入完成后返回OK。 */
static LicenseResult write_slot(void *u, unsigned s, uint32_t o, const uint8_t *p, size_t n)
{
    (void)u;
    (void)s;
    (void)o;
    (void)p;
    (void)n;
    return LICENSE_E_NOT_READY;
}
/* 待接入：非阻塞获取授权模块锁，占用时返回BUSY。 */
static LicenseResult lock(void *u)
{
    (void)u;
    return LICENSE_E_NOT_READY;
}
/* 待接入：释放授权模块锁。 */
static void unlock(void *u)
{
    (void)u;
}
/* 待接入：验证本次企业维护操作权限。 */
static LicenseResult authorize(void *u, LicenseMaintenance a)
{
    (void)u;
    (void)a;
    return LICENSE_E_NOT_READY;
}
/* 返回授权模块的适配接口表。 */
const LicensePort *LicensePort_Template(void)
{
    static const LicensePort p = {0,          identity, key,    utc,       read_slot, erase_slot,
                                  write_slot, lock,     unlock, authorize, 0};
    return &p;
}
