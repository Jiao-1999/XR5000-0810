#ifndef __BSP_MBUS_CONTROL_H
#define __BSP_MBUS_CONTROL_H

#include "main.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "bsp_device_registry.h"

/* ============================================================================
 * 模块名称: MBus/回路2设备控制模块 (MBus Control Module)
 * 功能描述: 管理回路2(USART2) MBus总线设备(声光报警器/手动报警器/火灾显示盘)的
 *          轮询调度、Modbus RTU通信、状态管理、Flash持久化。
 * 通信协议: Modbus RTU, 功能码04(读输入寄存器)/05(写单线圈)/10(写多寄存器),
 *          USART2/9600/8N1, MBUS2SITE=1
 * 轮询机制: FreeRTOS任务每200ms(10×20ms)轮询一个在线设备, 地址范围1~63
 * 设备类型: 声光报警器(XR-SGBJQ,地址60)/手动报警器(XR2200,地址61)/火灾显示盘(XR1530,地址62)
 * 掉线检测: 连续10次无响应判定掉线
 * 回路标识: 回路2, Flash存储地址0x110000, 故障簇ID=0x52(82簇)
 * ============================================================================ */

/* -------------------- 可配置常量 -------------------- */
#define MBUS_CONTROL_MAX_DEVICES         64    /* 最大设备数(地址1~63, 预留扩展) */

/* 从远端(origin/master 91925b1)合入的自动通知开关, 默认 0=由外部策略定向控制 */
#define MBUS_HAND_AUTO_SOUND_LIGHT_ENABLE      0U  /* 1=手报自动启动全部在线声光 */
#define MBUS_HAND_AUTO_DISPLAY_ENABLE          0U  /* 1=手报自动通知全部在线显示盘 */
#define MBUS_DETECTOR_AUTO_SOUND_LIGHT_ENABLE  0U  /* 1=烟温火警自动启动全部在线声光 */
#define MBUS_DETECTOR_AUTO_DISPLAY_ENABLE      0U  /* 1=探测器事件自动通知全部在线显示盘 */
#define MBUS_CONTROL_DISCONNECT_THRESHOLD 3    /* 连续无响应次数阈值, 超过判定掉线 */
#define MBUS_CONTROL_FLASH_ADDR          0x110000UL /* Flash在线状态存储地址 */
#define MBUS_CONTROL_LOOP_ID             2     /* 回路编号, 用于故障记录显示 */
#define MBUS_CONTROL_FLASH_ID            0x52U /* 故障簇ID(82簇) */

/* 回路2固定设备地址 */

/* 火灾显示盘探测器类型码(用于10功能码事件上报) */
#define MBUS_FIRE_DISPLAY_DETECT_TEMP          1U  /* 温度探测器 */
#define MBUS_FIRE_DISPLAY_DETECT_SMOKE         2U  /* 烟雾探测器 */
#define MBUS_FIRE_DISPLAY_DETECT_CO            3U  /* CO探测器 */
#define MBUS_FIRE_DISPLAY_DETECT_H2            4U  /* H2探测器 */
#define MBUS_FIRE_DISPLAY_DETECT_MANUAL        5U  /* 手动报警按钮 */

/* 火灾显示盘报警类型 */
#define MBUS_FIRE_DISPLAY_ALARM_FIRE           1U  /* 火警 */
#define MBUS_FIRE_DISPLAY_ALARM_FAULT          2U  /* 故障 */

/* -------------------- 设备类型枚举 -------------------- */
typedef enum {
    MBUS_CONTROL_DEV_UNKNOWN = 0,        /* 未知类型 */
    MBUS_CONTROL_DEV_SGBJQ   = 1,        /* XR-SGBJQ 声光报警器 */
    MBUS_CONTROL_DEV_XR2200  = 2,        /* XR2200 手动报警器 */
    MBUS_CONTROL_DEV_FIRE_DISPLAY = 3,
    MBUS_CONTROL_DEV_GCM1002 = 4,
    MBUS_CONTROL_DEV_FIM1017 = 5,   /* XR1530 火灾显示盘 */
    MBUS_CONTROL_DEV_FCM1011 = 6,
    MBUS_CONTROL_DEV_FAN_BUTTON = 7, /* 风机启停按钮，内部产品码18 */
    MBUS_CONTROL_DEV_FCM1012 = 8,    /* FCM-1012两路有源输出模块 */
    MBUS_CONTROL_DEV_SPRAY_BUTTON = 9, /* 灭火装置启停按钮，内部产品码19 */
} MBusCtrlDevType;

/* FCM-1011输入触点经上线学习和运行消抖后的查询状态。 */
typedef enum {
    MBUS_FCM_INPUT_IDENTIFYING = 0,
    MBUS_FCM_INPUT_UNSTABLE,
    MBUS_FCM_INPUT_NC_NORMAL,
    MBUS_FCM_INPUT_NC_FEEDBACK,
    MBUS_FCM_INPUT_NO_NORMAL,
    MBUS_FCM_INPUT_NO_FEEDBACK,
    MBUS_FCM_INPUT_ABNORMAL
} MBusFcmInputMonitorState;

/* 当前XR-SGBJQ协议把声音和灯光作为一个整体线圈控制。 */
#define MBUS_OUTPUT_SOUND             DEVICE_OUTPUT_1
#define MBUS_OUTPUT_LIGHT             DEVICE_OUTPUT_2
#define MBUS_OUTPUT_SOUND_LIGHT       (MBUS_OUTPUT_SOUND | MBUS_OUTPUT_LIGHT)

/* 通用控制操作。暂未实现的操作会返回MBUS_CTRL_UNSUPPORTED，不发送任何报文。 */
typedef enum {
    MBUS_OPERATION_SET_OUTPUT = 0,
    MBUS_OPERATION_RESET,
    MBUS_OPERATION_SET_PARAMETER
} MBusCtrlOperation;

/* 提交请求的同步返回值，仅表示是否进入异步控制流程。 */
typedef enum {
    MBUS_CTRL_ACCEPTED = 0,
    MBUS_CTRL_INVALID_ADDR,
    MBUS_CTRL_NOT_CONFIGURED,
    MBUS_CTRL_DISCONNECTED,
    MBUS_CTRL_UNIDENTIFIED,
    MBUS_CTRL_UNSUPPORTED,
    MBUS_CTRL_INVALID_PARAMETER,
    MBUS_CTRL_QUEUE_FULL
} MBusCtrlResult;

/* 每个地址最近一次控制请求的异步执行状态。 */
typedef enum {
    MBUS_CTRL_STATUS_IDLE = 0,
    MBUS_CTRL_STATUS_PENDING,
    MBUS_CTRL_STATUS_SENDING,
    MBUS_CTRL_STATUS_SUCCESS,
    MBUS_CTRL_STATUS_TIMEOUT,
    MBUS_CTRL_STATUS_RESPONSE_ERROR
} MBusCtrlStatus;

typedef struct {
    uint8_t addr;                  /* 回路2真实物理地址 */
    uint8_t operation;             /* MBusCtrlOperation */
    uint32_t target_mask;          /* 本次需要修改的输出通道 */
    uint32_t target_value;         /* 目标值，仅target_mask覆盖的位有效 */
    uint16_t parameter_id;         /* 为后续复位/参数操作预留 */
    uint16_t parameter_value;      /* 为后续复位/参数操作预留 */
} MBusCtrlRequest;

/* -------------------- 设备实例(每个地址维护一份) -------------------- */
typedef struct {
    uint8_t online;              /* 在线标志(屏幕下发设置) */
    uint8_t disconnect_count;    /* 掉线累计计数(连续无响应次数) */
    uint8_t dev_type;            /* 设备类型(MBusCtrlDevType) */
    uint8_t sensor_state;        /* 传感器状态(04功能码读取的寄存器值) */
    uint8_t input_state;         /* Module input channel 1 raw state (0..4). */
    uint8_t output_state;        /* Module output channel 1 raw state (0..4). */
    uint8_t output_state_2;      /* FCM-1012 output channel 2 raw state (0..4). */
    uint8_t disconnect_memory;
    uint16_t product_code;
    uint16_t national_type_code;
    uint8_t type_confirmed;
    uint8_t identify_stage;
    uint8_t identify_fail_count;
    uint8_t identify_request_pending;
    uint32_t last_identify_tick;   /* 掉线记忆(0=在线, 1=已记录掉线) */
} MBusCtrlDevice;

/* FreeRTOS消息队列句柄(MBus2轮询数据发送队列) */
extern QueueHandle_t xMBus2QueueHandle;

/* ==================== 对外接口 ==================== */

/* ---- 初始化 ---- */
void MBusCtrl_Init(void);

/* ---- 在线状态设置(屏幕下发) ---- */
void MBusCtrl_SetOnline(uint8_t addr, uint8_t state);                    /* 设置单个设备在线状态 */
void MBusCtrl_SetOnlineRange(uint8_t start, uint8_t end, uint8_t state); /* 批量设置在线状态(start~end) */

/* ---- 状态查询 ---- */
uint8_t MBusCtrl_GetOnline(uint8_t addr);            /* 获取在线标志(屏幕下发值) */
uint8_t MBusCtrl_IsDisconnected(uint8_t addr);       /* 判断是否掉线(计数>=阈值) */
uint8_t MBusCtrl_GetOnlineCount(void);
uint8_t MBusCtrl_IsIdentified(uint8_t addr);
uint8_t MBusCtrl_GetActiveCount(void);               /* 回路2在线设备总数 */
uint8_t MBusCtrl_GetDisconnectCount(void);           /* 回路2掉线设备总数 */
uint8_t MBusCtrl_GetAlarmCount(void);                /* 回路2报警设备总数 */

/* ---- 设备信息查询 ---- */
const char* MBusCtrl_GetDeviceName(uint8_t addr);    /* 根据地址获取设备名称(中文) */
uint8_t MBusCtrl_GetDeviceState(uint8_t addr);       /* 获取设备传感器状态值 */
uint8_t MBusCtrl_HasActiveFanButton(void);            /* 任一风机启停按钮处于启动状态 */
uint8_t MBusCtrl_GetInputChannelState(uint8_t addr, uint8_t channel, uint8_t *state);
uint8_t MBusCtrl_GetInputMonitorState(uint8_t addr, uint8_t channel);
uint8_t MBusCtrl_IsInputFeedbackActive(uint8_t addr, uint8_t channel);
uint8_t MBusCtrl_GetOutputChannelState(uint8_t addr, uint8_t channel, uint8_t *state);
uint8_t MBusCtrl_IsModuleStarted(uint8_t addr);
void MBusCtrl_InjectSensorState(uint8_t addr, uint8_t state);       /* 注入传感器状态(测试用) */
uint8_t MBusCtrl_GetDeviceType(uint8_t addr);        /* 获取设备类型(MBusCtrlDevType) */
uint16_t MBusCtrl_GetProductCode(uint8_t addr);       /* 获取已识别设备的产品码 */
uint8_t MBusCtrl_IsAlarmState(uint8_t addr);         /* 判断设备是否处于报警状态 */
uint16_t MBusCtrl_GetNationalCode(uint8_t addr);     /* 获取设备国标设备类型码(供联动逻辑显示用) */

/* ---- 火灾显示盘事件上报(10功能码写多寄存器) ---- */
uint8_t MBusCtrl_PostFireDisplayEvent(uint8_t loop, uint8_t addr, uint8_t detector_type, uint8_t alarm_type);
uint8_t MBusCtrl_PostFireDisplayEventTo(uint8_t display_addr, uint8_t source_loop,
                                       uint8_t source_addr, uint8_t detector_type,
                                       uint8_t alarm_type);   /* 只发给指定显示盘(远端合入) */

/* ---- 通用异步控制 ---- */
MBusCtrlResult MBusCtrl_Request(const MBusCtrlRequest *request); /* 唯一正式控制入口：只入队，不阻塞等待设备 */
MBusCtrlStatus MBusCtrl_GetStatus(uint8_t addr);                 /* 查询指定地址最近一次控制执行状态 */
uint8_t MBusCtrl_GetConfirmedOutputs(uint8_t addr, uint32_t *outputs);  /* V8: 读已确认的输出位图 */
uint8_t MBusCtrl_GetActualOutputs(uint8_t addr, uint32_t *outputs);     /* 读周期轮询的实际输出状态(反馈灯用) */
/* 回路1/3固定温烟火警汇总；火警期间声光强制启动，恢复后回到逻辑编程目标。 */
void MBusCtrl_SetDetectorFireAlarmActive(uint8_t active);
void MBusCtrl_RequestBroadcastReset(void);
void MBusCtrl_SetFixedSoundLightMask(uint64_t mask);
void MBusCtrl_ClearFireDisplayDedup(void);  /* XR5000_FIRE_LATCH_20261112: 分区复位清显示盘去重 */
void MBusCtrl_ResetFireAlarmLatch(void);    /* XR5000_FIRE_LATCH_20261112: 系统复位解除火警锁存 */ /* 火警强制点亮声光的位掩码(按分区) */
void MBusCtrl_RequestDeviceReset(uint8_t addr);   /* 单台设备复位(分区复位用) */
uint8_t MBusCtrl_GetBroadcastResetStatus(void);

/* ---- Flash持久化 ---- */
void MBusCtrl_SaveOnlineState(void);                 /* 将在线状态表保存到Flash(0x110000) */
void MBusCtrl_LoadOnlineState(void);                 /* 从Flash加载在线状态表 */

/* ---- FreeRTOS消息队列接口 ---- */
int8_t SendDataToMBus2Queue(uint8_t *buf, uint8_t buf_len);  /* 将Modbus帧发送到MBus2队列 */
int8_t ReceiveDataFromMBus2Queue(uint8_t *buf);              /* 从MBus2队列接收数据 */

/* ---- RTOS轮询任务 ---- */
void MBusControlPollSlaveAndReceiveTask(void* parameter);    /* 回路2轮询任务(发送查询→接收解析→控制服务) */

#endif

