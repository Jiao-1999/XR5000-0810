/* 授权模块所需的身份、密钥、时间、存储及维护权限接口。 */
#ifndef LICENSE_PORT_H
#define LICENSE_PORT_H
#include "license.h"
typedef struct LicensePort
{
    void *user;
    /* 身份1..64字节，稳定且完整。STM32协议v0使用w0/w1/w2各大端4字节。
     * 其他芯片的长度/平台前缀必须先定协议，不能随意截取或补零。
     * 该接口只提供数据，不把UID当作密钥。 */
    LicenseResult (*read_identity)(void *, uint8_t *, size_t, size_t *);
    /* 读取32字节授权密钥，配置缺失时返回NOT_READY。 */
    LicenseResult (*read_key)(void *, uint8_t key[LICENSE_KEY_BYTES]);
    /* UTC秒，备份供电/RTC错误/不可信时间必须返回TIME或NOT_READY。 */
    LicenseResult (*read_time)(void *, uint64_t *utc_seconds);
    /* 两个逻辑槽必须处于独立擦除单元，且不得与其他工程数据重叠。
     * read成功须填满全部字节；擦除后读FF。write不能越界；返回OK必须
     * 表示已完成写入而非仅排队。地址、驱动、刷缓存/忙等待均在适配层。
     * 末尾8字节为提交标记，必须支持与前152字节分开写入。
     * 两槽地址生命周期需跨升级保留；全Flash恢复不在软件防回滚保证内。 */
    LicenseResult (*read_slot)(void *, unsigned slot, uint32_t offset, uint8_t *, size_t);
    LicenseResult (*erase_slot)(void *, unsigned slot);
    LicenseResult (*write_slot)(void *, unsigned slot, uint32_t offset, const uint8_t *, size_t);
    /* 非阻塞锁；返回BUSY而不是等待。所有调用均在任务上下文。 */
    LicenseResult (*try_lock)(void *);
    void (*unlock)(void *);
    /* 每次验证授权维护操作权限。 */
    LicenseResult (*authorize)(void *, LicenseMaintenance);
    /* 可选：保存已提交动作的审计。不可重入授权API；不得打印密钥或码。 */
    void (*audit)(void *, LicenseEvent, uint64_t utc_seconds);
} LicensePort;
/* 返回适配接口表，未实现的接口返回NOT_READY。 */
const LicensePort *LicensePort_Template(void);
#endif
