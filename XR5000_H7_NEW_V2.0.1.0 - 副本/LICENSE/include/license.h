/* 授权模块公共接口，提供初始化、激活、状态查询及维护操作。
 * 所有调用在任务上下文进行；写入类接口可能阻塞，禁止从中断调用。
 * Init须单线程调用。其余接口通过port.try_lock防止重入，不等待锁。
 */
#ifndef LICENSE_H
#define LICENSE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif
#define LICENSE_REQUEST_CHARS 16u
#define LICENSE_CODE_CHARS 12u
#define LICENSE_SEQUENCE_MAX 1048575u
#define LICENSE_STORAGE_BYTES 160u
#define LICENSE_KEY_BYTES 32u
#define LICENSE_MAX_ID_BYTES 64u
/* 正式授权和12小时调试授权分别管理状态与申请序号。 */
    typedef enum
    {
        LICENSE_OK = 0,
        LICENSE_E_ARGUMENT,
        LICENSE_E_NOT_READY,
        LICENSE_E_NOT_PROVISIONED,
        LICENSE_E_STORAGE,
        LICENSE_E_INTEGRITY,
        LICENSE_E_TIME,
        LICENSE_E_TIME_ROLLBACK,
        LICENSE_E_CODE,
        LICENSE_E_SEQUENCE,
        LICENSE_E_PERMANENT,
        LICENSE_E_THROTTLED,
        LICENSE_E_BUSY,
        LICENSE_E_OVERFLOW,
        LICENSE_E_DENIED,
        LICENSE_E_ALREADY
    } LicenseResult;
    typedef enum
    {
        LICENSE_FORMAL = 0,
        LICENSE_DEBUG = 1
    } LicensePurpose;
    typedef enum
    {
        LICENSE_MAINT_PROVISION = 1,
        LICENSE_MAINT_CLEAR_FORMAL = 2,
        LICENSE_MAINT_STOP_DEBUG = 3
    } LicenseMaintenance;
    typedef enum
    {
        LICENSE_EVENT_PROVISION = 1,
        LICENSE_EVENT_FORMAL = 2,
        LICENSE_EVENT_DEBUG = 3,
        LICENSE_EVENT_CLEAR = 4,
        LICENSE_EVENT_STOP_DEBUG = 5,
        LICENSE_EVENT_DEBUG_EXPIRED = 6
    } LicenseEvent;
    /* UTC秒；RTC可信性由工程判断。回拨容差和写入周期必须结合存储寿命配置。 */
    typedef struct
    {
        uint64_t min_time, max_time;
        uint32_t checkpoint_seconds, rollback_tolerance_seconds;
        uint32_t retry_delay_seconds, max_failures;
    } LicenseConfig;
    typedef struct
    {
        LicenseResult result;
        uint8_t formal_valid, perpetual, debug_valid, operation_allowed;
        uint64_t formal_until, debug_until;
        uint64_t formal_remaining_seconds, debug_remaining_seconds;
        uint32_t formal_sequence, debug_sequence;
    } LicenseStatus;
    struct LicensePort;
    /* 初始化不自动创建授权记录；空存储返回NOT_PROVISIONED。失败不放行。 */
    LicenseResult License_Init(const struct LicensePort *port, const LicenseConfig *config);
    /* 首次生产配置专用。必须通过port.authorize；仅允许两槽均空白时执行。 */
    LicenseResult License_Provision(void);
    /* out至少17字节。用途各有独立序号；本接口不读RTC；已锁存的时钟/存储故障仍拒绝操作。 */
    LicenseResult License_GetRequest(LicensePurpose purpose, char *out, size_t out_size);
    /* 认证后可靠保存成功才生效。code须NUL结尾，允许分组横线/ASCII空白。 */
    LicenseResult License_Submit(LicensePurpose purpose, const char *code);
    /* 查询不写存储；故障时operation_allowed一定为0。 */
    LicenseResult License_GetStatus(LicenseStatus *out);
    /* 工程定期调用，推荐每秒；可能执行checkpoint或过期写入。 */
    LicenseResult License_Poll(void);
    /* 两个维护接口均要求port.authorize现场验证，不在核心内存储维护密码。
     * 清正式授权不动调试；关闭调试不动正式；均前移相应用途序号。 */
    LicenseResult License_ClearFormal(void);
    LicenseResult License_StopDebug(void);
#ifdef __cplusplus
}
#endif
#endif
