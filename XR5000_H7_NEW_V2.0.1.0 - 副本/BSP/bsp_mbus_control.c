/* ============================================================================
 * 模块名称: MBus/回路2设备控制模块 (MBus Control Module)
 * 功能描述: 实现回路2(USART2) MBus总线设备的轮询调度、Modbus RTU通信、
 *          状态管理、声光报警器控制、火灾显示盘事件上报、Flash持久化。
 * 通信协议: Modbus RTU, 功能码01(读线圈)/04(读输入寄存器)/05(写单线圈)/10(写多寄存器),
 *          USART2/9600/8N1, MBUS2SITE=1
 * 设备类型: 声光报警器(XR-SGBJQ,地址60)/手动报警器(XR2200,地址61)/火灾显示盘(XR1530,地址62)
 * 轮询流程: 单事务响应驱动，手报/显示盘用04，声光用01读取状态
 * 控制服务: 声光报警器通过05功能码控制, 火灾显示盘通过10功能码上报事件
 * 掉线检测: 仅真实问询超时累计失败，连续3次无有效回复判定掉线
 * 回路标识: 回路2, Flash存储地址0x110000, 故障簇ID=0x52(82簇)
 * ============================================================================ */

#include "bsp_mbus_control.h"
#include "bsp_spray_output_policy.h"
#include "bsp_device_registry.h"
#include "bsp_device_registration.h"
#include "bsp_internal_board.h"
#include "bsp_mbus.h"          
#include "bsp_itcallback.h"     
#include "system.h"             
#include "w25qxx.h"             
#include "cmsis_os.h"           

/* ============================================================
 * 内部常量与数据结构
 * ============================================================ */

static MBusCtrlDevice g_mbus_ctrl_devices[MBUS_CONTROL_MAX_DEVICES]; /* 设备实例数组(索引=地址) */
static uint8_t g_mbus_ctrl_polling_addr = 1U; /* 本次选中的地址，仅用于构造发送帧 */
static uint8_t g_mbus_hand_poll_cursor = 1U;  /* 手报独立轮询位置，避免重置其他设备进度 */
static uint8_t g_mbus_other_poll_cursor = 1U; /* 声光/显示盘/模块共用的公平轮询位置 */
#define MBUS_NORMAL_POLL_RESPONSE_WAIT_TICKS    6U  /* 9600波特率下约120ms无回复则释放总线 */
#define MBUS_HAND_REPORT_POLL_INTERVAL_MS       80U
#define MBUS_SOUND_LIGHT_POLL_INTERVAL_MS      200U /* 声光状态无需高频刷新，降低设备通信负载 */
#define MBUS_FIRE_DISPLAY_POLL_INTERVAL_MS     200U
#define MBUS_FCM1011_POLL_INTERVAL_MS          200U
#define MBUS_FCM1012_POLL_INTERVAL_MS          200U
#define MBUS_HAND_REPORT_MAX_POLL_BURST          3U
#define MBUS2_INTER_FRAME_GUARD_MS               20U
static uint8_t g_mbus_poll_wait_response = 0U;       /* 普通状态问询只允许一个在途事务 */
static uint8_t g_mbus_poll_registration = 0U;
static uint8_t g_mbus_normal_since_probe = 0U;
static uint8_t g_mbus_poll_wait_ticks = 0U;
static uint8_t g_mbus_poll_active_addr = 0U;
static uint8_t g_mbus_poll_active_function = 0U;
static uint16_t g_mbus_poll_active_start_addr = 0U;
static uint32_t g_mbus_poll_last_send_tick[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_mbus_hand_report_poll_burst = 0U;
static uint32_t g_mbus2_last_rx_tick = 0U;
static uint8_t g_mbus2_rx_guard_active = 0U;
static uint8_t g_mbus_priority_yield_pending = 0U;
static uint8_t g_mbus2_rx_frame[64U];
static uint8_t g_mbus2_rx_chunk[64U];
static uint16_t g_mbus2_rx_frame_len = 0U;
static uint8_t g_mbus2_tx_request[17U];
static uint8_t g_mbus2_tx_request_len = 0U;
static volatile uint8_t g_mbus2_reset_requested = 0U;
static volatile uint8_t g_mbus2_reset_status = 0U;
static uint32_t g_mbus2_reset_grace_until = 0U;
#define MBUS_NORMAL_POLL_RECOVERY_THRESHOLD      2U
static uint8_t g_mbus_poll_recovery_count[MBUS_CONTROL_MAX_DEVICES];
#define MBUS_SGBJQ_SOUND_COIL_ADDR             0x0018U
#define MBUS_SGBJQ_LIGHT_COIL_ADDR             0x0021U
#define MBUS_SGBJQ_SOUND_STATE_BIT                0x01U
#define MBUS_SGBJQ_LIGHT_STATE_BIT                0x02U
#define MBUS_SGBJQ_ALL_STATE_BITS                 0x03U
#define MBUS_FCM1011_INPUT_START_ADDR          0x0007U
#define MBUS_FCM1011_OUTPUT_COIL_ADDR           0x0000U
#define MBUS_FCM1012_OUTPUT_START_ADDR          0x0009U
#define MBUS_FCM1012_OUTPUT1_COIL_ADDR          0x0000U
#define MBUS_FCM1012_OUTPUT2_COIL_ADDR          0x0001U
#define MBUS_FCM1011_IDENTIFY_STABLE_COUNT       5U
#define MBUS_FCM1011_UNSTABLE_SAMPLE_COUNT      10U
#define MBUS_FCM1011_FEEDBACK_CONFIRM_COUNT      2U
static uint8_t g_fcm1011_input_baseline[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_input_candidate[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_input_candidate_count[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_input_sample_count[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_input_unstable[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_input_abnormal[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_feedback_active[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fcm1011_feedback_confirm_count[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_mbus_sgbjq_pair_pending_addr = 0U;
static uint8_t g_mbus_sgbjq_cycle_response_mask = 0U;
static uint8_t g_mbus_sgbjq_cycle_value_mask = 0U;
static uint8_t g_mbus_sgbjq_output_state[MBUS_CONTROL_MAX_DEVICES];

#define MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN       64U  /* 火灾显示盘事件队列最大长度 */
#define MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR 100U
#define MBUS_FIRE_DISPLAY_RESPONSE_WAIT_TICKS   15U  /* 火灾显示盘响应等待超时(tick) */
#define MBUS_FIRE_DISPLAY_MAX_RETRY             3U   /* 火灾显示盘最大重试次数 */
#define MBUS_SOUND_LIGHT_FIRST_WAIT_TICKS        3U   /* 首轮通道最多等待约60ms，优先完成声光双发 */
#define MBUS_SOUND_LIGHT_RESPONSE_WAIT_TICKS    15U  /* 后补重试响应等待超时(tick) */
#define MBUS_SOUND_LIGHT_MAX_RETRY              3U   /* 声光报警器最大重试次数 */
#define MBUS_SOUND_LIGHT_RETRY_DEFER_TICKS     10U   /* 首轮双发后为显示盘预留约200ms */
#define MBUS_CONTROL_REQUEST_QUEUE_LEN          64U   /* 通用控制请求静态队列长度 */

/* 火灾显示盘事件定义(环形队列元素) */
typedef struct
{
    uint8_t loop;          /* 回路编号 */
    uint8_t addr;          /* 探测器地址 */
    uint8_t detector_type; /* 探测器类型(MBUS_FIRE_DISPLAY_DETECT_*) */
    uint8_t alarm_type;    /* 报警类型(MBUS_FIRE_DISPLAY_ALARM_*) */
    uint64_t target_displays;  /* 本事件已登记的全部目标，防止同一目标重复入队 */
    uint64_t pending_displays; /* 尚未接收本事件的显示盘地址位图 */
} MBusFireDisplayEvent;

/* 火灾显示盘事件环形队列 */
static MBusFireDisplayEvent g_fire_display_event_queue[MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN];
static uint8_t g_fire_display_event_head = 0;    /* 队列头指针(出队位置) */
static uint8_t g_fire_display_event_count = 0;   /* 当前队列中的事件数 */
static uint8_t g_fire_display_wait_response = 0; /* 是否等待显示盘响应 */
static uint8_t g_fire_display_wait_ticks = 0;    /* 等待响应已计tick数 */
static uint8_t g_fire_display_retry_count = 0;   /* 当前事件重试计数 */
static uint8_t g_fire_display_active_addr = 0U;  /* 当前正在发送事件的显示盘地址 */
static uint32_t g_fire_display_last_send_tick[MBUS_CONTROL_MAX_DEVICES]; /* 各显示盘上次发送完成时间 */
static uint8_t g_fire_display_last_event_valid[4U][MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR];
static uint8_t g_fire_display_last_detector_type[4U][MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR];
static uint8_t g_fire_display_last_alarm_type[4U][MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR];
static uint8_t g_fire_display_wait_for_first_control = 0U;

/* 通用控制队列元素。final_outputs是合并update_mask后的完整目标快照。 */
typedef struct
{
    MBusCtrlRequest request;
    uint32_t final_outputs;
    uint8_t driver_id;
} MBusQueuedControl;

/* 固定RAM环形队列，不使用动态内存，也不在调用者栈中保存待执行请求。 */
static MBusQueuedControl g_control_queue[MBUS_CONTROL_REQUEST_QUEUE_LEN];
static uint8_t g_control_queue_head = 0U;
static uint8_t g_control_queue_tail = 0U;
static uint8_t g_control_queue_count = 0U;
static MBusQueuedControl g_active_control;
static uint8_t g_active_control_valid = 0U;
static uint8_t g_control_wait_response = 0U;
static uint8_t g_control_wait_ticks = 0U;
static uint8_t g_control_retry_count = 0U;
static uint32_t g_active_control_sent_mask = 0U;
static uint16_t g_active_control_coil_addr = 0U;
static uint16_t g_active_control_coil_value = 0U;
static uint8_t g_active_control_result = MBUS_CTRL_STATUS_SUCCESS; /* 双通道后补重试后的汇总结果 */
static uint32_t g_active_control_attempted_mask = 0U; /* 首轮已经发送过的通道 */
static uint8_t g_active_control_retry_phase = 0U;     /* 首轮双发完成后进入失败通道重试 */
static uint8_t g_active_control_retry_defer_ticks = 0U; /* 后台重试启动前的让行计数 */

/* 每个物理地址独立保存目标值、确认值和异步结果，便于后续扩展更多输出设备。 */
static uint32_t g_control_target_outputs[MBUS_CONTROL_MAX_DEVICES];
/* 逻辑编程最后要求的目标独立保存；固定火警解除后恢复该目标。 */
static uint32_t g_control_requested_outputs[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_soundlight_policy_valid[MBUS_CONTROL_MAX_DEVICES];
static uint32_t g_control_confirmed_outputs[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_control_confirmed_valid[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_control_pending_count[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_control_status[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_control_last_result[MBUS_CONTROL_MAX_DEVICES];
static uint8_t g_fixed_detector_fire_active;
static uint8_t g_fixed_manual_fire_active;
/* 火警时允许强制启动的声光位掩码: 默认全允许(兼容原行为), 应用层按分区覆盖 */
static uint64_t g_fixed_soundlight_mask = 0xFFFFFFFFFFFFFFFFULL;

static void MBusCtrl_ResetActiveControl(void);

/* 固定地址设备类型映射表(索引=地址, 值=MBusCtrlDevType) */
/* 设备中文名称映射表(索引=MBusCtrlDevType) */
#define MBUS2_IDENTIFY_FAIL_THRESHOLD 3U
#define MBUS2_IDENTIFY_RETRY_GAP_TICKS 1000U /* 已标记未知产品后的重试间隔(ms): 不永久放弃 */
#define MBUS2_IDENTIFY_RETRY_MS 1000U
#define MBUS2_STAGE_NATIONAL 0U
#define MBUS2_STAGE_PRODUCT  1U
#define MBUS2_STAGE_COMPLETE 2U

static uint8_t MBusCtrl_MapProductType(uint16_t product_code)
{
    uint8_t parser;
    if(DeviceRegistry_IsSupportedOnLoop(product_code, DEVICE_REGISTRY_LOOP2) == 0U) return MBUS_CONTROL_DEV_UNKNOWN;
    parser = DeviceRegistry_GetParserType(product_code);
    if(parser == DEVICE_PARSER_SGBJQ) return MBUS_CONTROL_DEV_SGBJQ;
    if(parser == DEVICE_PARSER_XR2200) return MBUS_CONTROL_DEV_XR2200;
    if(parser == DEVICE_PARSER_XR1503) return MBUS_CONTROL_DEV_FIRE_DISPLAY;
    if(parser == DEVICE_PARSER_GCM1002) return MBUS_CONTROL_DEV_GCM1002;
    if(parser == DEVICE_PARSER_FIM1017) return MBUS_CONTROL_DEV_FIM1017;
    if(parser == DEVICE_PARSER_FCM1011) return MBUS_CONTROL_DEV_FCM1011;
    if(parser == DEVICE_PARSER_FCM1012) return MBUS_CONTROL_DEV_FCM1012;
    if(parser == DEVICE_PARSER_FAN_BUTTON) return MBUS_CONTROL_DEV_FAN_BUTTON;
    if(parser == DEVICE_PARSER_SPRAY_BUTTON) return MBUS_CONTROL_DEV_SPRAY_BUTTON;
    return MBUS_CONTROL_DEV_UNKNOWN;
}

static uint8_t MBusCtrl_IsFastInputType(uint8_t dev_type)
{
    return (dev_type == MBUS_CONTROL_DEV_XR2200 ||
            dev_type == MBUS_CONTROL_DEV_FAN_BUTTON ||
            dev_type == MBUS_CONTROL_DEV_SPRAY_BUTTON) ? 1U : 0U;
}


static void MBusCtrl_MarkIdentifyFailure(uint8_t addr, DeviceIdentifyError error)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return;
    if(error == DEVICE_IDENTIFY_NATIONAL_UNKNOWN || error == DEVICE_IDENTIFY_CODE_MISMATCH)
        g_mbus_ctrl_devices[addr].identify_stage = MBUS2_STAGE_NATIONAL;
    if(g_mbus_ctrl_devices[addr].identify_fail_count < MBUS2_IDENTIFY_FAIL_THRESHOLD)
        g_mbus_ctrl_devices[addr].identify_fail_count++;
    g_mbus_ctrl_devices[addr].last_identify_tick = osKernelGetTickCount();
    if(g_mbus_ctrl_devices[addr].identify_fail_count >= MBUS2_IDENTIFY_FAIL_THRESHOLD)
        DeviceRegistry_SetIdentifyError(DEVICE_REGISTRY_LOOP2, addr, error);
}

/* 所有回路2发送共用同一入口：发送前丢弃上一事务残片，并保存读请求用于过滤本机回显。 */
static HAL_StatusTypeDef MBusCtrl_SendFrame(const uint8_t *frame, uint8_t length)
{
    HAL_StatusTypeDef status;
    if(frame == 0 || length == 0U || length > sizeof(g_mbus2_tx_request)) return HAL_ERROR;
    MBus2UartClearRx();
    g_mbus2_rx_frame_len = 0U;
    memcpy(g_mbus2_tx_request, frame, length);
    g_mbus2_tx_request_len = length;
    status = MBus2SendString((uint8_t *)frame, length);
    if(status != HAL_OK) g_mbus2_tx_request_len = 0U;
    return status;
}

/* 复位请求队列: 分区复位连续下发多台时逐条排队, 避免原单槽位被覆盖后只复位最后一台。
 * 0xFF 表示广播复位。 */
#define MBUS2_RESET_QUEUE_LEN 128U

static volatile uint8_t g_mbus2_reset_queue[MBUS2_RESET_QUEUE_LEN];
static volatile uint8_t g_mbus2_reset_qhead = 0U;   /* 队首下标 */
static volatile uint8_t g_mbus2_reset_qcount = 0U;  /* 待发请求数 */

static void MBusCtrl_ResetQueuePush(uint8_t addr)
{
    uint8_t tail;

    taskENTER_CRITICAL();
    if(g_mbus2_reset_qcount < MBUS2_RESET_QUEUE_LEN)
    {
        tail = (uint8_t)((g_mbus2_reset_qhead + g_mbus2_reset_qcount) % MBUS2_RESET_QUEUE_LEN);
        g_mbus2_reset_queue[tail] = addr;
        g_mbus2_reset_qcount++;
        g_mbus2_reset_requested = 1U;
        g_mbus2_reset_status = 1U;
    }
    taskEXIT_CRITICAL();
}

void MBusCtrl_RequestDeviceReset(uint8_t addr)
{
    if((addr < 1U) || (addr >= (uint8_t)MBUS_CONTROL_MAX_DEVICES)) return;
    MBusCtrl_ResetQueuePush(addr);
}

void MBusCtrl_RequestBroadcastReset(void)
{
    if(GetLoopEnableState(2U) == 0U)
    {
        g_mbus2_reset_requested = 0U;
        g_mbus2_reset_status = 2U;
        SprayOutputPolicy_Reset();
        return;
    }
    /* 广播复位优先: 丢弃残留的单台请求 */
    taskENTER_CRITICAL();
    g_mbus2_reset_qhead = 0U;
    g_mbus2_reset_qcount = 0U;
    taskEXIT_CRITICAL();
    MBusCtrl_ResetQueuePush(0xFFU);
    SprayOutputPolicy_Reset();
}

uint8_t MBusCtrl_GetBroadcastResetStatus(void)
{
    return g_mbus2_reset_status;
}

static void MBusCtrl_ServiceBroadcastReset(void)
{
    uint8_t frame[8] = {0xFFU, 0x05U, 0x00U, 0x2AU, 0xFFU, 0x00U, 0U, 0U};
    uint16_t crc;
    HAL_StatusTypeDef first_status;
    HAL_StatusTypeDef second_status;

    uint8_t addr;
    uint8_t req_addr;   /* 队首请求地址(0xFF=广播) */

    if(g_mbus2_reset_requested == 0U || g_mbus_poll_wait_response != 0U ||
       g_control_wait_response != 0U || g_fire_display_wait_response != 0U) return;

    /* 取队首请求 */
    taskENTER_CRITICAL();
    req_addr = g_mbus2_reset_queue[g_mbus2_reset_qhead];
    taskEXIT_CRITICAL();

    /* 广播: 清全部设备控制状态; 单台复位: 只清目标设备, 不波及另一分区。 */
    taskENTER_CRITICAL();
    if(req_addr == 0xFFU)
    {
        g_control_queue_head = 0U;
        g_control_queue_tail = 0U;
        g_control_queue_count = 0U;
        MBusCtrl_ResetActiveControl();
    }
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if((req_addr != 0xFFU) && (addr != req_addr)) continue;
        g_control_target_outputs[addr] = 0U;
        g_control_requested_outputs[addr] = 0U;
        g_control_confirmed_outputs[addr] = 0U;
        g_control_confirmed_valid[addr] = 0U;
        g_control_pending_count[addr] = 0U;
        g_control_status[addr] = MBUS_CTRL_STATUS_IDLE;
        g_control_last_result[addr] = MBUS_CTRL_STATUS_IDLE;
        g_soundlight_policy_valid[addr] = 0U;
    }
    taskEXIT_CRITICAL();

    frame[0] = req_addr;   /* 0xFF=广播, 其它=单台 */
    crc = CalcCrc16(frame, 6U);
    frame[6] = (uint8_t)crc;
    frame[7] = (uint8_t)(crc >> 8);
    first_status = MBusCtrl_SendFrame(frame, sizeof(frame));
    osDelay(50U);
    second_status = MBusCtrl_SendFrame(frame, sizeof(frame));
    g_mbus2_tx_request_len = 0U;
    g_mbus2_last_rx_tick = osKernelGetTickCount();
    g_mbus2_rx_guard_active = 1U;
    g_mbus2_reset_grace_until = g_mbus2_last_rx_tick + 3000U;
    /* 出队: 队列还有请求则继续, 空了才算完成 */
    taskENTER_CRITICAL();
    /* 只有队首仍是本次发送的地址才出队(防止系统复位清队时下标错乱) */
    if((g_mbus2_reset_qcount > 0U) && (g_mbus2_reset_queue[g_mbus2_reset_qhead] == req_addr))
    {
        g_mbus2_reset_qhead = (uint8_t)((g_mbus2_reset_qhead + 1U) % MBUS2_RESET_QUEUE_LEN);
        g_mbus2_reset_qcount--;
    }
    if(g_mbus2_reset_qcount == 0U)
    {
        g_mbus2_reset_requested = 0U;
        g_mbus2_reset_status = (first_status == HAL_OK || second_status == HAL_OK) ? 2U : 3U;
    }
    else
    {
        g_mbus2_reset_status = 1U;   /* 队列中还有待发请求 */
    }
    taskEXIT_CRITICAL();
}
/* ============================================================
 * 火灾显示盘事件处理: 10功能码写多寄存器, 环形队列+重试机制
 * ============================================================ */

/* 从当前事件中选择满足1秒发送间隔的显示盘。 */
static uint8_t MBusCtrl_FindPendingDisplay(const MBusFireDisplayEvent *event)
{
    uint8_t display_addr;
    uint32_t now = osKernelGetTickCount();
    for(display_addr = 1U; display_addr < MBUS_CONTROL_MAX_DEVICES; display_addr++)
    {
        if((event->pending_displays & (1ULL << display_addr)) != 0U &&
           (g_fire_display_last_send_tick[display_addr] == 0U ||
            (uint32_t)(now - g_fire_display_last_send_tick[display_addr]) >= 1000U))
            return display_addr;
    }
    return 0U;
}

/* 10功能码从0x004E开始写入回路、地址、探测器类型和报警类型。 */
static void MBusCtrl_SendFireDisplayEvent(uint8_t display_addr)
{
    uint8_t frame[17] = {0};
    uint16_t crc16;
    MBusFireDisplayEvent *event = &g_fire_display_event_queue[g_fire_display_event_head];

    frame[0] = display_addr;
    frame[1] = 0x10;
    frame[3] = 0x4E;
    frame[5] = 0x04;
    frame[6] = 0x08;
    frame[8] = event->loop;
    frame[10] = event->addr;
    frame[12] = event->detector_type;
    frame[14] = event->alarm_type;
    crc16 = CalcCrc16(frame, 15);
    frame[15] = crc16 & 0xFF;
    frame[16] = crc16 >> 8;
    (void)MBusCtrl_SendFrame(frame, sizeof(frame));
    g_fire_display_active_addr = display_addr;
    g_fire_display_wait_response = 1U;
    g_fire_display_wait_ticks = 0U;
}

/* 同一事件依次发送给全部在线显示盘，单个显示盘失败不阻塞其他显示盘。 */
static uint8_t MBusCtrl_ServiceFireDisplayEvents(void)
{
    MBusFireDisplayEvent *event;
    uint8_t display_addr;
    if(g_fire_display_event_count == 0U) return 0U;
    event = &g_fire_display_event_queue[g_fire_display_event_head];
    if(event->pending_displays == 0U)
    {
        g_fire_display_event_head = (g_fire_display_event_head + 1U) % MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN;
        g_fire_display_event_count--;
        return 1U;
    }
    if(g_fire_display_wait_response == 0U)
    {
        display_addr = MBusCtrl_FindPendingDisplay(event);
        if(display_addr != 0U) MBusCtrl_SendFireDisplayEvent(display_addr);
        else return 0U;
    }
    else if(++g_fire_display_wait_ticks >= MBUS_FIRE_DISPLAY_RESPONSE_WAIT_TICKS)
    {
        if(g_fire_display_retry_count++ < MBUS_FIRE_DISPLAY_MAX_RETRY)
            MBusCtrl_SendFireDisplayEvent(g_fire_display_active_addr);
        else
        {
            event->pending_displays &= ~(1ULL << g_fire_display_active_addr);
            g_fire_display_last_send_tick[g_fire_display_active_addr] = osKernelGetTickCount();
            g_fire_display_wait_response = 0U;
            g_fire_display_retry_count = 0U;
            g_fire_display_active_addr = 0U;
            g_mbus_priority_yield_pending = 1U;
        }
    }
    return 1U;
}

/* ============================================================
 * 通用异步控制: 单一外部入口、静态队列、产品驱动分派
 * ============================================================ */

/* 完成当前事务并更新该地址的最终状态；若同地址仍有排队请求则继续显示等待。 */
static void MBusCtrl_ResetActiveControl(void)
{
    g_active_control_valid = 0U;
    g_control_wait_response = 0U;
    g_control_wait_ticks = 0U;
    g_control_retry_count = 0U;
    g_active_control_sent_mask = 0U;
    g_active_control_coil_addr = 0U;
    g_active_control_coil_value = 0U;
    g_active_control_result = MBUS_CTRL_STATUS_SUCCESS;
    g_active_control_attempted_mask = 0U;
    g_active_control_retry_phase = 0U;
    g_active_control_retry_defer_ticks = 0U;
}

static void MBusCtrl_FinishActiveControl(MBusCtrlStatus result)
{
    uint8_t addr = g_active_control.request.addr;
    if(addr > 0U && addr < MBUS_CONTROL_MAX_DEVICES)
    {
        if(g_control_pending_count[addr] > 0U) g_control_pending_count[addr]--;
        g_control_last_result[addr] = (uint8_t)result;
        g_control_status[addr] = g_control_pending_count[addr] > 0U ?
                                 MBUS_CTRL_STATUS_PENDING : g_control_last_result[addr];
    }
    /* 一笔控制请求结束后，先给状态/识别轮询保留一次调度机会，再启动下一笔控制。 */
    g_mbus_priority_yield_pending = 1U;
    MBusCtrl_ResetActiveControl();
}

/* A superseded queued target must not overwrite the result of the newest target. */
static void MBusCtrl_DiscardActiveControl(void)
{
    uint8_t addr = g_active_control.request.addr;
    if(addr > 0U && addr < MBUS_CONTROL_MAX_DEVICES)
    {
        if(g_control_pending_count[addr] > 0U) g_control_pending_count[addr]--;
        g_control_status[addr] = g_control_pending_count[addr] > 0U ?
                                 MBUS_CTRL_STATUS_PENDING : g_control_last_result[addr];
    }
    MBusCtrl_ResetActiveControl();
}

/* 请求执行前再次检查设备，防止排队期间设备被下线或重新识别。 */
static uint8_t MBusCtrl_CanExecute(const MBusQueuedControl *control)
{
    uint8_t addr = control->request.addr;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return 0U;
    if(g_mbus_ctrl_devices[addr].online == 0U || g_mbus_ctrl_devices[addr].type_confirmed == 0U) return 0U;
    if(g_mbus_ctrl_devices[addr].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD) return 0U;
    return DeviceRegistry_GetControlDriver(g_mbus_ctrl_devices[addr].product_code) == control->driver_id ? 1U : 0U;
}

/* 按产品驱动和通道位生成单线圈控制帧；多通道设备每次只发送一个通道。 */
static uint8_t MBusCtrl_BuildControlFrame(const MBusQueuedControl *control, uint8_t *frame, uint8_t *length)
{
    uint16_t crc16;
    uint32_t pending_mask;
    uint32_t channel_bit;
    uint16_t coil_addr;
    uint16_t coil_value;

    if(control == 0 || frame == 0 || length == 0) return 0U;
    if(control->request.operation != MBUS_OPERATION_SET_OUTPUT) return 0U;

    if(control->driver_id == DEVICE_CONTROL_DRIVER_FCM1011)
    {
        if(control->request.target_mask != DEVICE_OUTPUT_1) return 0U;
        channel_bit = DEVICE_OUTPUT_1;
        coil_addr = MBUS_FCM1011_OUTPUT_COIL_ADDR;
    }
    else if(control->driver_id == DEVICE_CONTROL_DRIVER_FCM1012)
    {
        if(g_active_control_retry_phase == 0U)
            pending_mask = control->request.target_mask & (DEVICE_OUTPUT_1 | DEVICE_OUTPUT_2) &
                           ~g_active_control_attempted_mask;
        else
            pending_mask = control->request.target_mask & (DEVICE_OUTPUT_1 | DEVICE_OUTPUT_2) &
                           ~g_active_control_sent_mask;
        if((pending_mask & DEVICE_OUTPUT_1) != 0U)
        {
            channel_bit = DEVICE_OUTPUT_1;
            coil_addr = MBUS_FCM1012_OUTPUT1_COIL_ADDR;
        }
        else if((pending_mask & DEVICE_OUTPUT_2) != 0U)
        {
            channel_bit = DEVICE_OUTPUT_2;
            coil_addr = MBUS_FCM1012_OUTPUT2_COIL_ADDR;
        }
        else
        {
            return 0U;
        }
    }
    else if(control->driver_id == DEVICE_CONTROL_DRIVER_SGBJQ)
    {
        if(g_active_control_retry_phase == 0U)
            pending_mask = control->request.target_mask & (MBUS_OUTPUT_SOUND | MBUS_OUTPUT_LIGHT) &
                           ~g_active_control_attempted_mask;
        else
            pending_mask = control->request.target_mask & (MBUS_OUTPUT_SOUND | MBUS_OUTPUT_LIGHT) &
                           ~g_active_control_sent_mask;
        if((pending_mask & MBUS_OUTPUT_SOUND) != 0U)
        {
            channel_bit = MBUS_OUTPUT_SOUND;
            coil_addr = 0x0018U;
        }
        else if((pending_mask & MBUS_OUTPUT_LIGHT) != 0U)
        {
            channel_bit = MBUS_OUTPUT_LIGHT;
            coil_addr = 0x0021U;
        }
        else
        {
            return 0U;
        }
    }
    else
    {
        return 0U;
    }

    coil_value = (control->final_outputs & channel_bit) != 0U ? 0xFF00U : 0x0000U;
    g_active_control_coil_addr = coil_addr;
    g_active_control_coil_value = coil_value;

    frame[0] = control->request.addr;
    frame[1] = 0x05U;
    frame[2] = (uint8_t)(coil_addr >> 8);
    frame[3] = (uint8_t)coil_addr;
    frame[4] = (uint8_t)(coil_value >> 8);
    frame[5] = (uint8_t)coil_value;
    crc16 = CalcCrc16(frame, 6U);
    frame[6] = (uint8_t)(crc16 & 0xFFU);
    frame[7] = (uint8_t)(crc16 >> 8);
    *length = 8U;
    return 1U;
}

static uint8_t MBusCtrl_SendActiveControl(void)
{
    uint8_t frame[8] = {0};
    uint8_t length = 0U;
    if(MBusCtrl_BuildControlFrame(&g_active_control, frame, &length) == 0U) return 0U;
    if(MBusCtrl_SendFrame(frame, length) != HAL_OK) return 0U;
    g_control_wait_response = 1U;
    g_control_wait_ticks = 0U;
    g_control_status[g_active_control.request.addr] = MBUS_CTRL_STATUS_SENDING;
    return 1U;
}

/* 多通道首轮依次发送全部目标通道；未确认通道在首轮结束后单独补发。 */
static void MBusCtrl_CompleteActiveChannel(MBusCtrlStatus channel_result)
{
    uint8_t addr = g_active_control.request.addr;
    uint32_t target_mask = 0U;
    uint32_t done_bit = 0U;

    if(g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1012)
    {
        target_mask = g_active_control.request.target_mask & (DEVICE_OUTPUT_1 | DEVICE_OUTPUT_2);
        done_bit = (g_active_control_coil_addr == MBUS_FCM1012_OUTPUT1_COIL_ADDR) ? DEVICE_OUTPUT_1 :
                   (g_active_control_coil_addr == MBUS_FCM1012_OUTPUT2_COIL_ADDR) ? DEVICE_OUTPUT_2 : 0U;
    }
    else if(g_active_control.driver_id == DEVICE_CONTROL_DRIVER_SGBJQ)
    {
        target_mask = g_active_control.request.target_mask & (MBUS_OUTPUT_SOUND | MBUS_OUTPUT_LIGHT);
        done_bit = (g_active_control_coil_addr == MBUS_SGBJQ_SOUND_COIL_ADDR) ? MBUS_OUTPUT_SOUND :
                   (g_active_control_coil_addr == MBUS_SGBJQ_LIGHT_COIL_ADDR) ? MBUS_OUTPUT_LIGHT : 0U;
    }

    g_control_wait_response = 0U;
    g_control_wait_ticks = 0U;
    if(g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1011)
    {
        if(channel_result == MBUS_CTRL_STATUS_SUCCESS)
        {
            g_control_confirmed_valid[addr] = 1U;
            g_control_confirmed_outputs[addr] = g_active_control.final_outputs;
            MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_SUCCESS);
        }
        else if(g_control_retry_count < MBUS_SOUND_LIGHT_MAX_RETRY)
        {
            g_control_retry_count++;
            if(MBusCtrl_SendActiveControl() == 0U)
                MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_RESPONSE_ERROR);
        }
        else
        {
            MBusCtrl_FinishActiveControl(channel_result);
        }
        return;
    }

    if(target_mask == 0U || done_bit == 0U)
    {
        MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_RESPONSE_ERROR);
        return;
    }

    g_control_retry_count = 0U;
    if(g_active_control_retry_phase == 0U)
    {
        g_active_control_attempted_mask |= done_bit;
        if(channel_result == MBUS_CTRL_STATUS_SUCCESS)
            g_active_control_sent_mask |= done_bit;

        if((target_mask & ~g_active_control_attempted_mask) == 0U)
        {
            if((target_mask & ~g_active_control_sent_mask) == 0U)
            {
                g_control_confirmed_valid[addr] = 1U;
                g_control_confirmed_outputs[addr] = g_active_control.final_outputs;
                MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_SUCCESS);
                return;
            }
            g_active_control_retry_phase = 1U;
            g_active_control_retry_defer_ticks = MBUS_SOUND_LIGHT_RETRY_DEFER_TICKS;
            return;
        }
    }
    else
    {
        g_active_control_sent_mask |= done_bit;
        if(channel_result != MBUS_CTRL_STATUS_SUCCESS &&
           g_active_control_result == MBUS_CTRL_STATUS_SUCCESS)
            g_active_control_result = (uint8_t)channel_result;

        if((target_mask & ~g_active_control_sent_mask) == 0U)
        {
            if(g_active_control_result == MBUS_CTRL_STATUS_SUCCESS)
            {
                g_control_confirmed_valid[addr] = 1U;
                g_control_confirmed_outputs[addr] = g_active_control.final_outputs;
            }
            MBusCtrl_FinishActiveControl((MBusCtrlStatus)g_active_control_result);
            return;
        }
    }

    if(MBusCtrl_SendActiveControl() == 0U)
    {
        if(g_active_control_result == MBUS_CTRL_STATUS_SUCCESS)
            g_active_control_result = MBUS_CTRL_STATUS_RESPONSE_ERROR;
        MBusCtrl_FinishActiveControl((MBusCtrlStatus)g_active_control_result);
    }
}

/* 取出一条请求并执行；控制事务期间暂停普通轮询，超时后自动释放总线。 */
static uint8_t MBusCtrl_ServiceControlRequest(void)
{
    if(g_active_control_valid == 0U)
    {
        taskENTER_CRITICAL();
        if(g_control_queue_count == 0U)
        {
            taskEXIT_CRITICAL();
            return 0U;
        }
        g_active_control = g_control_queue[g_control_queue_head];
        g_control_queue_head = (uint8_t)((g_control_queue_head + 1U) % MBUS_CONTROL_REQUEST_QUEUE_LEN);
        g_control_queue_count--;
        taskEXIT_CRITICAL();
        g_active_control_valid = 1U;
        g_active_control_sent_mask = 0U;
        g_active_control_coil_addr = 0U;
        g_active_control_coil_value = 0U;
        g_active_control_result = MBUS_CTRL_STATUS_SUCCESS;
        g_active_control_attempted_mask = 0U;
        g_active_control_retry_phase = 0U;
        g_active_control_retry_defer_ticks = 0U;

        if(g_active_control.final_outputs !=
           g_control_target_outputs[g_active_control.request.addr])
        {
            MBusCtrl_DiscardActiveControl();
            return 0U;
        }
        if(MBusCtrl_CanExecute(&g_active_control) == 0U || MBusCtrl_SendActiveControl() == 0U)
        {
            MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_RESPONSE_ERROR);
            return 0U;
        }
    }
    else if(g_active_control_retry_phase != 0U && g_control_wait_response == 0U)
    {
        if(g_active_control_retry_defer_ticks > 0U)
        {
            g_active_control_retry_defer_ticks--;
            return 0U;
        }
        if(MBusCtrl_SendActiveControl() == 0U)
            MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_RESPONSE_ERROR);
    }
    else if(g_control_wait_response != 0U)
    {
        uint8_t wait_limit = (g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1011 ||
                              g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1012) ?
                             MBUS_NORMAL_POLL_RESPONSE_WAIT_TICKS :
                             (g_active_control_retry_phase == 0U ?
                              MBUS_SOUND_LIGHT_FIRST_WAIT_TICKS :
                              MBUS_SOUND_LIGHT_RESPONSE_WAIT_TICKS);
        if(++g_control_wait_ticks >= wait_limit)
        {
            if(g_active_control_retry_phase == 0U)
            {
                MBusCtrl_CompleteActiveChannel(MBUS_CTRL_STATUS_TIMEOUT);
            }
            else if(g_control_retry_count++ < MBUS_SOUND_LIGHT_MAX_RETRY)
            {
                if(MBusCtrl_SendActiveControl() == 0U)
                    MBusCtrl_FinishActiveControl(MBUS_CTRL_STATUS_RESPONSE_ERROR);
            }
            else
            {
                MBusCtrl_CompleteActiveChannel(MBUS_CTRL_STATUS_TIMEOUT);
            }
        }
    }
    return g_active_control_valid != 0U ? 1U : 0U;
}

/* Shared queue path. Alarm-originated requests may enter at the head. */
static MBusCtrlResult MBusCtrl_QueueRequest(const MBusCtrlRequest *request,
                                            uint8_t high_priority,
                                            uint8_t remember_requested)
{
    MBusCtrlRequest effective_request;
    uint8_t addr;
    uint8_t driver_id;
    uint32_t capabilities;
    uint32_t supported_outputs;
    uint32_t final_outputs;
    uint32_t requested_outputs;

    if(request == 0) return MBUS_CTRL_INVALID_PARAMETER;
    if(GetLoopEnableState(2U) == 0U) return MBUS_CTRL_UNSUPPORTED;
    effective_request = *request;
    addr = request->addr;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return MBUS_CTRL_INVALID_ADDR;
    if(g_mbus_ctrl_devices[addr].online == 0U) return MBUS_CTRL_NOT_CONFIGURED;
    if(g_mbus_ctrl_devices[addr].type_confirmed == 0U) return MBUS_CTRL_UNIDENTIFIED;
    if(g_mbus_ctrl_devices[addr].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD) return MBUS_CTRL_DISCONNECTED;
    if(request->operation != MBUS_OPERATION_SET_OUTPUT) return MBUS_CTRL_UNSUPPORTED;

    capabilities = DeviceRegistry_GetCapabilities(g_mbus_ctrl_devices[addr].product_code);
    supported_outputs = DeviceRegistry_GetSupportedOutputs(g_mbus_ctrl_devices[addr].product_code);
    driver_id = DeviceRegistry_GetControlDriver(g_mbus_ctrl_devices[addr].product_code);
    if((capabilities & DEVICE_CAP_OUTPUT_CONTROL) == 0U || driver_id == DEVICE_CONTROL_DRIVER_NONE)
        return MBUS_CTRL_UNSUPPORTED;
    if(request->target_mask == 0U || (request->target_mask & ~supported_outputs) != 0U ||
       (request->target_value & ~request->target_mask) != 0U)
        return MBUS_CTRL_INVALID_PARAMETER;

    taskENTER_CRITICAL();
    requested_outputs = g_control_requested_outputs[addr];
    if(remember_requested != 0U)
        requested_outputs =
            (requested_outputs & ~request->target_mask) |
            (request->target_value & request->target_mask);
    if(driver_id == DEVICE_CONTROL_DRIVER_SGBJQ &&
       (g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U))
    {
        /* 只允许被应用层按分区置位的声光被火警强制点亮;
         * 未置位的声光不属于当前报警分区, 火警期间强制静音, 保证分区声光隔离。 */
        effective_request.target_mask = MBUS_OUTPUT_SOUND_LIGHT;
        if((g_fixed_soundlight_mask & (1ULL << addr)) != 0U)
            effective_request.target_value = MBUS_OUTPUT_SOUND_LIGHT;
        else
            effective_request.target_value = 0U;
    }
    final_outputs = (g_control_target_outputs[addr] & ~effective_request.target_mask) |
                    (effective_request.target_value & effective_request.target_mask);
    /* 相同目标已经确认，或相同目标正在排队时，不重复占用队列。 */
    if(final_outputs == g_control_target_outputs[addr] &&
       ((g_control_pending_count[addr] > 0U) ||
        (g_control_confirmed_valid[addr] != 0U && g_control_confirmed_outputs[addr] == final_outputs)))
    {
        if(remember_requested != 0U)
        {
            g_control_requested_outputs[addr] = requested_outputs;
            if(driver_id == DEVICE_CONTROL_DRIVER_SGBJQ)
                g_soundlight_policy_valid[addr] = 1U;
        }
        taskEXIT_CRITICAL();
        return MBUS_CTRL_ACCEPTED;
    }
    if(g_control_queue_count >= MBUS_CONTROL_REQUEST_QUEUE_LEN)
    {
        taskEXIT_CRITICAL();
        return MBUS_CTRL_QUEUE_FULL;
    }
    if(remember_requested != 0U)
    {
        g_control_requested_outputs[addr] = requested_outputs;
        if(driver_id == DEVICE_CONTROL_DRIVER_SGBJQ)
            g_soundlight_policy_valid[addr] = 1U;
    }
    g_control_target_outputs[addr] = final_outputs;
    if(high_priority != 0U)
    {
        g_control_queue_head = g_control_queue_head == 0U ?
                               (MBUS_CONTROL_REQUEST_QUEUE_LEN - 1U) :
                               (uint8_t)(g_control_queue_head - 1U);
        g_control_queue[g_control_queue_head].request = effective_request;
        g_control_queue[g_control_queue_head].final_outputs = final_outputs;
        g_control_queue[g_control_queue_head].driver_id = driver_id;
    }
    else
    {
        g_control_queue[g_control_queue_tail].request = effective_request;
        g_control_queue[g_control_queue_tail].final_outputs = final_outputs;
        g_control_queue[g_control_queue_tail].driver_id = driver_id;
        g_control_queue_tail = (uint8_t)((g_control_queue_tail + 1U) % MBUS_CONTROL_REQUEST_QUEUE_LEN);
    }
    g_control_queue_count++;
    if(g_control_pending_count[addr] < 0xFFU) g_control_pending_count[addr]++;
    g_control_status[addr] = MBUS_CTRL_STATUS_PENDING;
    taskEXIT_CRITICAL();
    return MBUS_CTRL_ACCEPTED;
}

/* Stable public entry used by the logic engine and other modules. */
/* 设置"火警时允许被强制启动"的声光位掩码(应用层按分区设置)。 */
void MBusCtrl_SetFixedSoundLightMask(uint64_t mask)
{
    taskENTER_CRITICAL();
    g_fixed_soundlight_mask = mask;
    taskEXIT_CRITICAL();
}

MBusCtrlResult MBusCtrl_Request(const MBusCtrlRequest *request)
{
    return MBusCtrl_QueueRequest(request, 0U, 1U);
}

MBusCtrlStatus MBusCtrl_GetStatus(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return MBUS_CTRL_STATUS_IDLE;
    return (MBusCtrlStatus)g_control_status[addr];
}

/* V8: 读设备已确认的输出位图(画面86 联动监测用它判断"已启动")
 * 返回值: 1=该设备存在有效确认状态, 0=尚无确认 */
/*--------------------------------------------------------------
 * 函数名称：MBusCtrl_GetActualOutputs
 * 功能说明：读取设备"实际输出状态"(周期轮询结果)，供喷洒反馈灯等使用。
 *           SGBJQ: 线圈0x0018/0x0021 轮询结果 g_mbus_sgbjq_output_state
 *           FCM1011/1012: 输出寄存器轮询结果 output_state/output_state_2
 *           与 GetConfirmedOutputs(控制回执, 非周期) 区分开。
 * 返回值：1=该类型有实际状态, 0=无(调用方应跳过)
 *--------------------------------------------------------------*/
uint8_t MBusCtrl_GetActualOutputs(uint8_t addr, uint32_t *outputs)
{
    if (addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || outputs == NULL)
    {
        return 0U;
    }
    *outputs = 0U;

    if (g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_SGBJQ)
    {
        if ((g_mbus_sgbjq_output_state[addr] & MBUS_SGBJQ_SOUND_STATE_BIT) != 0U)
        {
            *outputs |= DEVICE_OUTPUT_1;
        }
        if ((g_mbus_sgbjq_output_state[addr] & MBUS_SGBJQ_LIGHT_STATE_BIT) != 0U)
        {
            *outputs |= DEVICE_OUTPUT_2;
        }
        return 1U;
    }
    if (g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1011)
    {
        *outputs = (uint32_t)g_mbus_ctrl_devices[addr].output_state;
        return 1U;
    }
    if (g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1012)
    {
        *outputs = (uint32_t)g_mbus_ctrl_devices[addr].output_state |
                   ((uint32_t)g_mbus_ctrl_devices[addr].output_state_2 << 8);
        return 1U;
    }
    return 0U;
}

uint8_t MBusCtrl_GetConfirmedOutputs(uint8_t addr, uint32_t *outputs)
{
    if((addr == 0U) || (addr >= MBUS_CONTROL_MAX_DEVICES) || (outputs == NULL))
    {
        return 0U;
    }
    taskENTER_CRITICAL();
    *outputs = g_control_confirmed_outputs[addr];
    taskEXIT_CRITICAL();
    return (g_control_confirmed_valid[addr] != 0U) ? 1U : 0U;
}


/* 手报自动控制也复用通用入口，避免另建一套声光控制状态机。 */
static void MBusCtrl_QueueFixedSoundLightTarget(uint8_t addr)
{
    MBusCtrlRequest request = {0};
    g_soundlight_policy_valid[addr] = 1U;
    request.addr = addr;
    request.operation = MBUS_OPERATION_SET_OUTPUT;
    request.target_mask = MBUS_OUTPUT_SOUND_LIGHT;
    request.target_value =
        (g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U) ?
        MBUS_OUTPUT_SOUND_LIGHT :
        (g_control_requested_outputs[addr] & MBUS_OUTPUT_SOUND_LIGHT);
    (void)MBusCtrl_QueueRequest(&request, 1U, 0U);
}

static void MBusCtrl_RefreshFixedSoundLightTargets(void)
{
    uint8_t addr;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if(g_mbus_ctrl_devices[addr].online == 0U ||
           g_mbus_ctrl_devices[addr].type_confirmed == 0U ||
           g_mbus_ctrl_devices[addr].dev_type != MBUS_CONTROL_DEV_SGBJQ) continue;
        MBusCtrl_QueueFixedSoundLightTarget(addr);
    }
}

void MBusCtrl_SetDetectorFireAlarmActive(uint8_t active)
{
    uint8_t changed = 0U;
    active = active != 0U ? 1U : 0U;
    taskENTER_CRITICAL();
    if(g_fixed_detector_fire_active != active)
    {
        g_fixed_detector_fire_active = active;
        changed = 1U;
    }
    taskEXIT_CRITICAL();
    if(changed != 0U) MBusCtrl_RefreshFixedSoundLightTargets();
}

static void MBusCtrl_UpdateManualSoundLightTarget(uint8_t manual_state)
{
    uint8_t addr;
    uint8_t any_manual_alarm = 0U;
    uint8_t changed = 0U;
    if(manual_state > 1U) return;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if(g_mbus_ctrl_devices[addr].online != 0U &&
           g_mbus_ctrl_devices[addr].type_confirmed != 0U &&
           g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_XR2200 &&
           g_mbus_ctrl_devices[addr].sensor_state == 1U)
        {
            any_manual_alarm = 1U;
            break;
        }
    }
    taskENTER_CRITICAL();
    /* XR5000_FIRE_LATCH_20261112: 手报火警锁存, 只在出现报警时置位,
     * 按钮状态回落不撤销; 复位/重新上电才解除。 */
    if((any_manual_alarm != 0U) && (g_fixed_manual_fire_active == 0U))
    {
        g_fixed_manual_fire_active = 1U;
        changed = 1U;
    }
    taskEXIT_CRITICAL();
    if(changed != 0U) MBusCtrl_RefreshFixedSoundLightTargets();
}

/* Publish business actions only on a real state edge; polling remains transport-only. */
static void MBusCtrl_ApplyDeviceState(uint8_t addr, uint8_t state)
{
    uint8_t previous_state;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || state > 1U) return;
    previous_state = g_mbus_ctrl_devices[addr].sensor_state;
    g_mbus_ctrl_devices[addr].sensor_state = state;
    if(previous_state == state) return;
    if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_SPRAY_BUTTON)
    {
        SprayOutputPolicy_OnButtonState(addr, state);
        return;
    }
    if(g_mbus_ctrl_devices[addr].dev_type != MBUS_CONTROL_DEV_XR2200) return;

    MBusCtrl_UpdateManualSoundLightTarget(state);
    (void)MBusCtrl_PostFireDisplayEvent(2U, addr, MBUS_FIRE_DISPLAY_DETECT_MANUAL,
        state != 0U ? MBUS_FIRE_DISPLAY_ALARM_FIRE : 0U);
}

/* ============================================================
 * 初始化: 清零设备表, 从Flash恢复在线状态
 * ============================================================ */

/* FCM-1011反馈只占用一个来源位，系统反馈灯仍与其他业务来源做“或”汇总。 */
static void MBusCtrl_RefreshFcm1011FeedbackLed(void)
{
    uint8_t addr;
    LED_STATE state = LED_OFF;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if(g_mbus_ctrl_devices[addr].online != 0U &&
           g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1011 &&
           g_fcm1011_feedback_active[addr] != 0U)
        {
            state = LED_ON;
            break;
        }
    }
    SysFeedbackLedSourceCtrl(SYSTEM_FEEDBACK_SOURCE_FCM1011, state);
}

static void MBusCtrl_ResetFcm1011Input(uint8_t addr)
{
    if(addr >= MBUS_CONTROL_MAX_DEVICES) return;
    g_fcm1011_input_baseline[addr] = 0U;
    g_fcm1011_input_candidate[addr] = 0U;
    g_fcm1011_input_candidate_count[addr] = 0U;
    g_fcm1011_input_sample_count[addr] = 0U;
    g_fcm1011_input_unstable[addr] = 0U;
    g_fcm1011_input_abnormal[addr] = 0U;
    g_fcm1011_feedback_active[addr] = 0U;
    g_fcm1011_feedback_confirm_count[addr] = 0U;
}

/* 上线连续5次学习常开/常闭；运行中连续2次变化才更新真实反馈。 */
static void MBusCtrl_RecordFcm1011Input(uint8_t addr, uint16_t raw_state)
{
    uint8_t desired_feedback;
    uint8_t old_feedback;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return;

    g_mbus_ctrl_devices[addr].input_state =
        raw_state <= 0xFFU ? (uint8_t)raw_state : 0xFFU;
    if(raw_state != 2U && raw_state != 3U)
    {
        g_fcm1011_input_abnormal[addr] = 1U;
        if(g_fcm1011_input_baseline[addr] == 0U)
        {
            g_fcm1011_input_candidate_count[addr] = 0U;
            if(g_fcm1011_input_sample_count[addr] < 0xFFU)
                g_fcm1011_input_sample_count[addr]++;
            if(g_fcm1011_input_sample_count[addr] >= MBUS_FCM1011_UNSTABLE_SAMPLE_COUNT)
                g_fcm1011_input_unstable[addr] = 1U;
        }
        return;
    }

    g_fcm1011_input_abnormal[addr] = 0U;
    if(g_fcm1011_input_baseline[addr] == 0U)
    {
        if(g_fcm1011_input_sample_count[addr] < 0xFFU)
            g_fcm1011_input_sample_count[addr]++;
        if(g_fcm1011_input_candidate[addr] == (uint8_t)raw_state)
        {
            if(g_fcm1011_input_candidate_count[addr] < MBUS_FCM1011_IDENTIFY_STABLE_COUNT)
                g_fcm1011_input_candidate_count[addr]++;
        }
        else
        {
            g_fcm1011_input_candidate[addr] = (uint8_t)raw_state;
            g_fcm1011_input_candidate_count[addr] = 1U;
        }
        if(g_fcm1011_input_candidate_count[addr] >= MBUS_FCM1011_IDENTIFY_STABLE_COUNT)
        {
            g_fcm1011_input_baseline[addr] = (uint8_t)raw_state;
            g_fcm1011_input_unstable[addr] = 0U;
            g_fcm1011_feedback_confirm_count[addr] = 0U;
        }
        else if(g_fcm1011_input_sample_count[addr] >= MBUS_FCM1011_UNSTABLE_SAMPLE_COUNT)
        {
            g_fcm1011_input_unstable[addr] = 1U;
        }
        return;
    }

    desired_feedback = raw_state != g_fcm1011_input_baseline[addr] ? 1U : 0U;
    old_feedback = g_fcm1011_feedback_active[addr];
    if(desired_feedback == old_feedback)
    {
        g_fcm1011_feedback_confirm_count[addr] = 0U;
        return;
    }
    if(g_fcm1011_feedback_confirm_count[addr] < MBUS_FCM1011_FEEDBACK_CONFIRM_COUNT)
        g_fcm1011_feedback_confirm_count[addr]++;
    if(g_fcm1011_feedback_confirm_count[addr] >= MBUS_FCM1011_FEEDBACK_CONFIRM_COUNT)
    {
        g_fcm1011_feedback_active[addr] = desired_feedback;
        g_fcm1011_feedback_confirm_count[addr] = 0U;
        MBusCtrl_RefreshFcm1011FeedbackLed();
    }
}
void MBusCtrl_Init(void)
{
    /* 通用控制状态全部使用静态RAM，上电初始化时统一清零。 */
    g_control_queue_head = 0U;
    g_control_queue_tail = 0U;
    g_control_queue_count = 0U;
    g_active_control_valid = 0U;
    g_control_wait_response = 0U;
    g_control_wait_ticks = 0U;
    g_control_retry_count = 0U;
    g_fire_display_event_head = 0U;
    g_fire_display_event_count = 0U;
    g_fire_display_wait_response = 0U;
    g_fire_display_wait_ticks = 0U;
    g_fire_display_retry_count = 0U;
    g_fire_display_active_addr = 0U;
    g_fire_display_wait_for_first_control = 0U;
    g_mbus_poll_wait_response = 0U;
    g_mbus_poll_registration = 0U;
    g_mbus_normal_since_probe = 0U;
    g_mbus_poll_wait_ticks = 0U;
    g_mbus_poll_active_addr = 0U;
    g_mbus_poll_active_function = 0U;
    g_mbus_poll_active_start_addr = 0U;
    g_mbus_ctrl_polling_addr = 1U;
    g_mbus_hand_poll_cursor = 1U;
    g_mbus_other_poll_cursor = 1U;
    g_mbus_hand_report_poll_burst = 0U;
    g_mbus_priority_yield_pending = 0U;
    g_mbus2_rx_frame_len = 0U;
    g_mbus2_tx_request_len = 0U;
    g_mbus2_reset_requested = 0U;
    g_mbus2_reset_status = 0U;
    g_mbus2_reset_qhead = 0U;
    g_mbus2_reset_qcount = 0U;
    g_mbus2_reset_grace_until = 0U;
    g_fixed_detector_fire_active = 0U;
    g_fixed_manual_fire_active = 0U;
    MBus2UartClearRx();
    g_mbus_sgbjq_pair_pending_addr = 0U;
    g_mbus_sgbjq_cycle_response_mask = 0U;
    g_mbus_sgbjq_cycle_value_mask = 0U;
    memset(g_fire_display_last_event_valid, 0, sizeof(g_fire_display_last_event_valid));
    memset(g_fire_display_last_detector_type, 0, sizeof(g_fire_display_last_detector_type));
    memset(g_fire_display_last_alarm_type, 0, sizeof(g_fire_display_last_alarm_type));
    for (uint8_t i = 0; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        g_mbus_ctrl_devices[i].online = 0;
        g_mbus_ctrl_devices[i].disconnect_count = 0;
        g_mbus_ctrl_devices[i].dev_type = MBUS_CONTROL_DEV_UNKNOWN;
        g_mbus_ctrl_devices[i].sensor_state = 0;
        g_mbus_ctrl_devices[i].input_state = 0U;
        g_mbus_ctrl_devices[i].output_state = 0U;
        g_mbus_ctrl_devices[i].output_state_2 = 0U;
        MBusCtrl_ResetFcm1011Input(i);
        g_mbus_ctrl_devices[i].disconnect_memory = 0;
        g_mbus_ctrl_devices[i].product_code = 0U;
        g_mbus_ctrl_devices[i].national_type_code = 0U;
        g_mbus_ctrl_devices[i].type_confirmed = 0U;
        g_mbus_ctrl_devices[i].identify_stage = MBUS2_STAGE_NATIONAL;
        g_mbus_ctrl_devices[i].identify_fail_count = 0U;
        g_mbus_ctrl_devices[i].identify_request_pending = 0U;
        g_mbus_ctrl_devices[i].last_identify_tick = 0U;
        g_mbus_poll_recovery_count[i] = 0U;
        g_mbus_poll_last_send_tick[i] = 0U;
        g_mbus_sgbjq_output_state[i] = 0U;
        g_control_target_outputs[i] = 0U;
        g_control_requested_outputs[i] = 0U;
        g_soundlight_policy_valid[i] = 0U;
        g_control_confirmed_outputs[i] = 0U;
        g_control_confirmed_valid[i] = 0U;
        g_control_pending_count[i] = 0U;
        g_control_status[i] = MBUS_CTRL_STATUS_IDLE;
        g_control_last_result[i] = MBUS_CTRL_STATUS_IDLE;
        g_fire_display_last_send_tick[i] = 0U;
    }
    MBusCtrl_LoadOnlineState();
    SprayOutputPolicy_Init();
    SysFeedbackLedSourceCtrl(SYSTEM_FEEDBACK_SOURCE_FCM1011, LED_OFF);
}

/* ============================================================
 * 在线状态管理: 屏幕下发设置/清除设备在线
 * ============================================================ */

/* 设置单个设备在线状态: 下线时同时清零掉线计数/传感器状态/掉线记忆 */
void MBusCtrl_SetOnline(uint8_t addr, uint8_t state)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return;
    g_mbus_ctrl_devices[addr].online = state;
    if (state == 0)
    {
        g_mbus_ctrl_devices[addr].disconnect_count = 0;
        g_mbus_ctrl_devices[addr].sensor_state = 0;
        g_mbus_ctrl_devices[addr].input_state = 0U;
        g_mbus_ctrl_devices[addr].output_state = 0U;
        g_mbus_ctrl_devices[addr].output_state_2 = 0U;
        MBusCtrl_ResetFcm1011Input(addr);
        g_mbus_ctrl_devices[addr].disconnect_memory = 0;
        g_mbus_ctrl_devices[addr].product_code = 0U;
        g_mbus_ctrl_devices[addr].national_type_code = 0U;
        g_mbus_ctrl_devices[addr].dev_type = MBUS_CONTROL_DEV_UNKNOWN;
        g_mbus_ctrl_devices[addr].type_confirmed = 0U;
        g_mbus_ctrl_devices[addr].identify_stage = MBUS2_STAGE_NATIONAL;
        g_mbus_ctrl_devices[addr].identify_fail_count = 0U;
        g_mbus_ctrl_devices[addr].identify_request_pending = 0U;
        g_mbus_poll_recovery_count[addr] = 0U;
        g_mbus_poll_last_send_tick[addr] = 0U;
        g_mbus_sgbjq_output_state[addr] = 0U;
        if(g_mbus_sgbjq_pair_pending_addr == addr)
        {
            g_mbus_sgbjq_pair_pending_addr = 0U;
            g_mbus_sgbjq_cycle_response_mask = 0U;
            g_mbus_sgbjq_cycle_value_mask = 0U;
        }
        g_control_target_outputs[addr] = 0U;
        g_control_requested_outputs[addr] = 0U;
        g_soundlight_policy_valid[addr] = 0U;
        g_control_confirmed_outputs[addr] = 0U;
        g_control_confirmed_valid[addr] = 0U;
        g_control_pending_count[addr] = 0U;
        g_control_status[addr] = MBUS_CTRL_STATUS_IDLE;
        g_control_last_result[addr] = MBUS_CTRL_STATUS_IDLE;
        DeviceRegistry_SetProductUnknown(DEVICE_REGISTRY_LOOP2, addr, 0U);
        MBusCtrl_RefreshFcm1011FeedbackLed();
    }
}

/* 批量设置在线状态(start~end地址范围) */
void MBusCtrl_SetOnlineRange(uint8_t start, uint8_t end, uint8_t state)
{
    for (uint8_t addr = start; addr <= end; addr++)
    {
        MBusCtrl_SetOnline(addr, state);
    }
}

/* ============================================================
 * 状态查询接口
 * ============================================================ */

/* 获取在线标志(屏幕下发值, 非实时在线状态) */
uint8_t MBusCtrl_GetOnline(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0;
    return g_mbus_ctrl_devices[addr].online;
}

/* 判断是否掉线(连续无响应次数>=阈值) */
uint8_t MBusCtrl_IsDisconnected(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0;
    return g_mbus_ctrl_devices[addr].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD ? 1 : 0;
}

/* 获取回路2在线设备总数 */
uint8_t MBusCtrl_GetOnlineCount(void)
{
    uint8_t count = 0;
    for (uint8_t i = 1; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        if (g_mbus_ctrl_devices[i].online)
            count++;
    }
    return count;
}

uint8_t MBusCtrl_IsIdentified(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0U;
    return g_mbus_ctrl_devices[addr].type_confirmed != 0U ? 1U : 0U;
}

uint16_t MBusCtrl_GetNationalTypeCode(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return 0U;
    return g_mbus_ctrl_devices[addr].national_type_code;
}

uint16_t MBusCtrl_GetProductCode(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return 0U;
    return g_mbus_ctrl_devices[addr].product_code;
}

uint8_t MBusCtrl_GetActiveCount(void)
{
    uint8_t count = 0U;
    uint8_t addr;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if(g_mbus_ctrl_devices[addr].online != 0U &&
           g_mbus_ctrl_devices[addr].type_confirmed != 0U &&
           g_mbus_ctrl_devices[addr].disconnect_count < MBUS_CONTROL_DISCONNECT_THRESHOLD)
        {
            count++;
        }
    }
    return count;
}

/* 统计回路2掉线设备数量(上线但掉线计数>=阈值) */
uint8_t MBusCtrl_GetDisconnectCount(void)
{
    uint8_t count = 0;
    for (uint8_t i = 1; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        if (g_mbus_ctrl_devices[i].online &&
            g_mbus_ctrl_devices[i].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD)
            count++;
    }
    return count;
}

/* 统计回路2报警设备数(在线且未掉线且处于报警状态) */
uint8_t MBusCtrl_GetAlarmCount(void)
{
    uint8_t count = 0;
    for (uint8_t i = 1; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        if (g_mbus_ctrl_devices[i].online &&
            g_mbus_ctrl_devices[i].disconnect_count < MBUS_CONTROL_DISCONNECT_THRESHOLD &&
            MBusCtrl_IsAlarmState(i))
            count++;
    }
    return count;
}

/* 根据地址获取设备中文名称(XR-SGBJQ/XR2200/FireDisplay) */
const char* MBusCtrl_GetDeviceName(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES || g_mbus_ctrl_devices[addr].type_confirmed == 0U) return NULL;
    return DeviceRegistry_GetName(g_mbus_ctrl_devices[addr].product_code);
}

/* 获取设备传感器状态值(04功能码读取的寄存器值) */
uint8_t MBusCtrl_GetDeviceState(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0;
    return g_mbus_ctrl_devices[addr].sensor_state;
}

uint8_t MBusCtrl_HasActiveFanButton(void)
{
    uint8_t addr;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        if(g_mbus_ctrl_devices[addr].online != 0U &&
           g_mbus_ctrl_devices[addr].type_confirmed != 0U &&
           g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FAN_BUTTON &&
           g_mbus_ctrl_devices[addr].sensor_state == 1U)
            return 1U;
    }
    return 0U;
}

uint8_t MBusCtrl_GetInputChannelState(uint8_t addr, uint8_t channel, uint8_t *state)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || channel != 1U || state == 0 ||
       g_mbus_ctrl_devices[addr].dev_type != MBUS_CONTROL_DEV_FCM1011)
        return 0U;
    *state = g_mbus_ctrl_devices[addr].input_state;
    return 1U;
}

uint8_t MBusCtrl_GetInputMonitorState(uint8_t addr, uint8_t channel)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || channel != 1U ||
       g_mbus_ctrl_devices[addr].dev_type != MBUS_CONTROL_DEV_FCM1011)
        return MBUS_FCM_INPUT_IDENTIFYING;
    if(g_fcm1011_input_abnormal[addr] != 0U)
        return MBUS_FCM_INPUT_ABNORMAL;
    if(g_fcm1011_input_baseline[addr] == 0U)
        return g_fcm1011_input_unstable[addr] != 0U ?
               MBUS_FCM_INPUT_UNSTABLE : MBUS_FCM_INPUT_IDENTIFYING;
    if(g_fcm1011_input_baseline[addr] == 2U)
        return g_fcm1011_feedback_active[addr] != 0U ?
               MBUS_FCM_INPUT_NC_FEEDBACK : MBUS_FCM_INPUT_NC_NORMAL;
    return g_fcm1011_feedback_active[addr] != 0U ?
           MBUS_FCM_INPUT_NO_FEEDBACK : MBUS_FCM_INPUT_NO_NORMAL;
}

uint8_t MBusCtrl_IsInputFeedbackActive(uint8_t addr, uint8_t channel)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || channel != 1U ||
       g_mbus_ctrl_devices[addr].dev_type != MBUS_CONTROL_DEV_FCM1011)
        return 0U;
    return g_fcm1011_feedback_active[addr] != 0U ? 1U : 0U;
}

uint8_t MBusCtrl_GetOutputChannelState(uint8_t addr, uint8_t channel, uint8_t *state)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES || state == 0)
        return 0U;
    if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1011 && channel == 1U)
    {
        *state = g_mbus_ctrl_devices[addr].output_state;
        return 1U;
    }
    if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1012)
    {
        if(channel == 1U)
            *state = g_mbus_ctrl_devices[addr].output_state;
        else if(channel == 2U)
            *state = g_mbus_ctrl_devices[addr].output_state_2;
        else
            return 0U;
        return 1U;
    }
    return 0U;
}

uint8_t MBusCtrl_IsModuleStarted(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0U;
    if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1011)
        return (g_fcm1011_feedback_active[addr] != 0U ||
                g_mbus_ctrl_devices[addr].output_state == 1U) ? 1U : 0U;
    if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1012)
        return (g_mbus_ctrl_devices[addr].output_state == 1U ||
                g_mbus_ctrl_devices[addr].output_state_2 == 1U) ? 1U : 0U;
    return 0U;
}

/* 获取设备国标设备类型码(供联动逻辑显示用), 地址无效返回0 */
uint16_t MBusCtrl_GetNationalCode(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0;
    return g_mbus_ctrl_devices[addr].national_type_code;
}

/* 获取设备类型(MBusCtrlDevType) */
uint8_t MBusCtrl_GetDeviceType(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return MBUS_CONTROL_DEV_UNKNOWN;
    return g_mbus_ctrl_devices[addr].dev_type;
}

/* 判断设备是否处于报警状态: SGBJQ(state=1)/XR2200(state=2)/FireDisplay(state=1) */
uint8_t MBusCtrl_IsAlarmState(uint8_t addr)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return 0;
    uint8_t state = g_mbus_ctrl_devices[addr].sensor_state;
    switch (g_mbus_ctrl_devices[addr].dev_type)
    {
        case MBUS_CONTROL_DEV_SGBJQ:  return (state == 1);
        case MBUS_CONTROL_DEV_XR2200: return (state == 1);
        case MBUS_CONTROL_DEV_FIRE_DISPLAY: return (state == 1);
        default: return 0;
    }
}

/* ============================================================
 * Flash持久化: 在线状态表存储与加载
 * ============================================================ */

/* 将当前在线状态表保存到Flash(地址0x110000) */
void MBusCtrl_SaveOnlineState(void)
{
    uint8_t online_state[MBUS_CONTROL_MAX_DEVICES];
    for (uint8_t i = 0; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        online_state[i] = g_mbus_ctrl_devices[i].online;
    }
    W25QXX_Write(online_state, MBUS_CONTROL_FLASH_ADDR, sizeof(online_state));
}

/* 从Flash加载在线状态表(0xFF视为未配置, 设为离线) */
void MBusCtrl_LoadOnlineState(void)
{
    uint8_t online_state[MBUS_CONTROL_MAX_DEVICES];
    W25QXX_Read(online_state, MBUS_CONTROL_FLASH_ADDR, sizeof(online_state));
    for (uint8_t i = 0; i < MBUS_CONTROL_MAX_DEVICES; i++)
    {
        if (online_state[i] == 0xFF)
        {
            g_mbus_ctrl_devices[i].online = 0;
        }
        else
        {
            g_mbus_ctrl_devices[i].online = online_state[i];
        }
    }
}

/* ============================================================
 * 轮询管理: 按设备协议读取状态
 * ============================================================ */

static uint8_t MBusCtrl_IsNormalPollDue(uint8_t addr, uint32_t now)
{
    uint32_t interval_ms = 0U;
    uint32_t last_tick;
    if(g_mbus_ctrl_devices[addr].type_confirmed != 0U)
    {
        if(MBusCtrl_IsFastInputType(g_mbus_ctrl_devices[addr].dev_type) != 0U)
            interval_ms = MBUS_HAND_REPORT_POLL_INTERVAL_MS;
        else if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_SGBJQ)
            interval_ms = MBUS_SOUND_LIGHT_POLL_INTERVAL_MS;
        else if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FIRE_DISPLAY)
            interval_ms = MBUS_FIRE_DISPLAY_POLL_INTERVAL_MS;
        else if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1011)
            interval_ms = MBUS_FCM1011_POLL_INTERVAL_MS;
        else if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_FCM1012)
            interval_ms = MBUS_FCM1012_POLL_INTERVAL_MS;
    }
    if(interval_ms == 0U) return 1U;
    last_tick = g_mbus_poll_last_send_tick[addr];
    return (last_tick == 0U || (uint32_t)(now - last_tick) >= interval_ms) ? 1U : 0U;
}

/* mode: 0=all, 1=hand reports only, 2=non-hand devices only. */
static uint8_t MBusCtrl_FindNextPollAddress(uint32_t now, uint8_t mode)
{
    uint8_t addr = mode == 1U ? g_mbus_hand_poll_cursor : g_mbus_other_poll_cursor;
    uint8_t i;
    for(i = 0U; i < (MBUS_CONTROL_MAX_DEVICES - 1U); i++)
    {
        uint8_t is_hand_report;
        addr++;
        if(addr >= MBUS_CONTROL_MAX_DEVICES) addr = 1U;
        is_hand_report = (g_mbus_ctrl_devices[addr].type_confirmed != 0U &&
                          MBusCtrl_IsFastInputType(g_mbus_ctrl_devices[addr].dev_type) != 0U) ? 1U : 0U;
        if((mode == 1U && is_hand_report == 0U) ||
           (mode == 2U && is_hand_report != 0U)) continue;
        if(g_mbus_ctrl_devices[addr].online == 0U ||
           MBusCtrl_IsNormalPollDue(addr, now) == 0U) continue;
        if(DeviceRegistry_IsProductUnknown(DEVICE_REGISTRY_LOOP2, addr) != 0U &&
           (uint32_t)(now - g_mbus_ctrl_devices[addr].last_identify_tick) < MBUS2_IDENTIFY_RETRY_MS) continue;
        return addr;
    }
    return 0U;
}

/* Hand reports use a bounded high-priority burst; other devices always retain bus time. */
static void MBusControlPollingManage(void)
{
    uint8_t modbus_buff[8];
    uint16_t crc16;
    uint8_t selected_addr = 0U;
    uint32_t now = osKernelGetTickCount();
    if(g_mbus_poll_wait_response != 0U) return;
    if(g_mbus_sgbjq_pair_pending_addr != 0U)
    {
        uint8_t pending_addr = g_mbus_sgbjq_pair_pending_addr;
        if(g_mbus_ctrl_devices[pending_addr].online != 0U &&
           g_mbus_ctrl_devices[pending_addr].type_confirmed != 0U &&
           g_mbus_ctrl_devices[pending_addr].dev_type == MBUS_CONTROL_DEV_SGBJQ)
        {
            selected_addr = pending_addr;
            g_mbus_hand_report_poll_burst = 0U;
        }
        else
        {
            g_mbus_sgbjq_pair_pending_addr = 0U;
            g_mbus_sgbjq_cycle_response_mask = 0U;
            g_mbus_sgbjq_cycle_value_mask = 0U;
        }
    }
    if(selected_addr == 0U)
    {
        if(g_mbus_hand_report_poll_burst < MBUS_HAND_REPORT_MAX_POLL_BURST)
            selected_addr = MBusCtrl_FindNextPollAddress(now, 1U);
        if(selected_addr != 0U)
        {
            g_mbus_hand_report_poll_burst++;
        }
        else
        {
            selected_addr = MBusCtrl_FindNextPollAddress(now, 2U);
            if(selected_addr != 0U)
                g_mbus_hand_report_poll_burst = 0U;
            else
            {
                selected_addr = MBusCtrl_FindNextPollAddress(now, 1U);
                if(selected_addr != 0U) g_mbus_hand_report_poll_burst = 1U;
            }
        }
    }
    if(selected_addr == 0U) return;
    g_mbus_ctrl_polling_addr = selected_addr;
    if(g_mbus_ctrl_devices[selected_addr].type_confirmed != 0U &&
       MBusCtrl_IsFastInputType(g_mbus_ctrl_devices[selected_addr].dev_type) != 0U)
        g_mbus_hand_poll_cursor = selected_addr;
    else
        g_mbus_other_poll_cursor = selected_addr;
    if(g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].type_confirmed == 0U)
    {
        if(g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].identify_request_pending != 0U)
        {
            MBusCtrl_MarkIdentifyFailure(g_mbus_ctrl_polling_addr,
                g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].identify_stage == MBUS2_STAGE_NATIONAL ? DEVICE_IDENTIFY_NATIONAL_NO_RESPONSE : DEVICE_IDENTIFY_PRODUCT_NO_RESPONSE);
            if(DeviceRegistry_IsProductUnknown(DEVICE_REGISTRY_LOOP2, g_mbus_ctrl_polling_addr) != 0U)
            {
                /* 已标记未知产品: 不永久放弃识别, 每隔固定间隔重试一次。
                 * 设备复位重启期间识别请求容易连续超时, 若永久跳过,
                 * type_confirmed 将一直为0, 联动控制被永久拒绝。 */
                if((osKernelGetTickCount() -
                    g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].last_identify_tick) <
                   MBUS2_IDENTIFY_RETRY_GAP_TICKS)
                {
                    g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].identify_request_pending = 0U;
                    return;
                }
            }
        }
        modbus_buff[2]=0U;
        modbus_buff[3]=0U;
        modbus_buff[4]=0U;
        modbus_buff[5]=3U;
        g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].identify_request_pending = 1U;
        g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].last_identify_tick = now;
    }
    else
    {
        if(g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].dev_type == MBUS_CONTROL_DEV_SGBJQ)
        {
            uint16_t coil_addr = g_mbus_sgbjq_pair_pending_addr == g_mbus_ctrl_polling_addr ?
                                 MBUS_SGBJQ_LIGHT_COIL_ADDR : MBUS_SGBJQ_SOUND_COIL_ADDR;
            modbus_buff[1]=0x01U;
            modbus_buff[2]=(uint8_t)(coil_addr >> 8);
            modbus_buff[3]=(uint8_t)coil_addr;
        }
        else
        {
            uint8_t dev_type = g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].dev_type;
            modbus_buff[1]=0x04U;
            modbus_buff[2]=0U;
            if(dev_type == MBUS_CONTROL_DEV_FIRE_DISPLAY)
                modbus_buff[3]=0x1FU;
            else if(dev_type == MBUS_CONTROL_DEV_FCM1012)
                modbus_buff[3]=(uint8_t)MBUS_FCM1012_OUTPUT_START_ADDR;
            else
                modbus_buff[3]=0x07U;
        }
        modbus_buff[4]=0U;
        modbus_buff[5]=DeviceRegistry_GetRegisterCount(
                          g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].product_code);
        if(modbus_buff[5] == 0U) modbus_buff[5]=1U;
    }
    modbus_buff[0]=g_mbus_ctrl_polling_addr;
    if(g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].type_confirmed == 0U)
        modbus_buff[1]=0x04U;
    crc16=CalcCrc16(modbus_buff,6U); modbus_buff[6]=crc16 & 0xFFU; modbus_buff[7]=crc16 >> 8;
    if(SendDataToMBus2Queue(modbus_buff,8U) != 1 &&
       g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].type_confirmed == 0U)
    {
        g_mbus_ctrl_devices[g_mbus_ctrl_polling_addr].identify_request_pending = 0U;
    }
}

/* 仅匹配当前在途地址的有效04/84回复，防止迟到帧释放其他设备事务。 */
static void MBusCtrl_FinishNormalPoll(uint8_t addr)
{
    if(g_mbus_poll_wait_response != 0U && addr == g_mbus_poll_active_addr)
    {
        g_mbus_poll_wait_response = 0U;
        g_mbus_poll_wait_ticks = 0U;
        g_mbus_poll_active_addr = 0U;
        g_mbus_poll_active_function = 0U;
        g_mbus_poll_active_start_addr = 0U;
    }
}

static uint8_t MBusCtrl_IsActiveNormalPoll(uint8_t addr, uint8_t function)
{
    return (g_mbus_poll_wait_response != 0U && addr == g_mbus_poll_active_addr &&
            function == g_mbus_poll_active_function) ? 1U : 0U;
}

/* A disconnected device must answer twice in succession before recovery. */
static void MBusCtrl_MarkCommunicationAlive(uint8_t addr)
{
    uint8_t was_disconnected;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return;
    was_disconnected = g_mbus_ctrl_devices[addr].disconnect_count >=
                       MBUS_CONTROL_DISCONNECT_THRESHOLD ? 1U : 0U;
    if(g_mbus_ctrl_devices[addr].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD)
    {
        if(g_mbus_poll_recovery_count[addr] < MBUS_NORMAL_POLL_RECOVERY_THRESHOLD)
            g_mbus_poll_recovery_count[addr]++;
        if(g_mbus_poll_recovery_count[addr] >= MBUS_NORMAL_POLL_RECOVERY_THRESHOLD)
        {
            g_mbus_ctrl_devices[addr].disconnect_count = 0U;
            g_mbus_poll_recovery_count[addr] = 0U;
        }
    }
    else
    {
        g_mbus_ctrl_devices[addr].disconnect_count = 0U;
        g_mbus_poll_recovery_count[addr] = 0U;
    }
    if(was_disconnected != 0U &&
       g_mbus_ctrl_devices[addr].disconnect_count == 0U &&
       g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_SGBJQ &&
       ((g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U) ||
        g_soundlight_policy_valid[addr] != 0U))
        MBusCtrl_QueueFixedSoundLightTarget(addr);
}

static void MBusCtrl_MarkCommunicationFailed(uint8_t addr)
{
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES) return;
    g_mbus_poll_recovery_count[addr] = 0U;
    if(g_mbus_ctrl_devices[addr].disconnect_count < MBUS_CONTROL_DISCONNECT_THRESHOLD)
        g_mbus_ctrl_devices[addr].disconnect_count++;
}

/* 声音1和灯光1组成一次状态周期：任一有效响应即在线，只有两位都明确为OFF才清除报警。 */
static void MBusCtrl_RecordSoundLightPoll(uint8_t addr, uint16_t coil_addr,
                                         uint8_t has_response, uint8_t has_value,
                                         uint8_t coil_on)
{
    uint8_t state_bit;
    if(addr == 0U || addr >= MBUS_CONTROL_MAX_DEVICES ||
       g_mbus_sgbjq_pair_pending_addr != addr) return;
    if(coil_addr == MBUS_SGBJQ_SOUND_COIL_ADDR)
        state_bit = MBUS_SGBJQ_SOUND_STATE_BIT;
    else if(coil_addr == MBUS_SGBJQ_LIGHT_COIL_ADDR)
        state_bit = MBUS_SGBJQ_LIGHT_STATE_BIT;
    else
        return;

    if(has_response != 0U) g_mbus_sgbjq_cycle_response_mask |= state_bit;
    if(has_value != 0U)
    {
        g_mbus_sgbjq_cycle_value_mask |= state_bit;
        if(coil_on != 0U)
            g_mbus_sgbjq_output_state[addr] |= state_bit;
        else
            g_mbus_sgbjq_output_state[addr] &= (uint8_t)(~state_bit);
        if(g_mbus_sgbjq_output_state[addr] != 0U)
            MBusCtrl_ApplyDeviceState(addr, 1U);
    }

    if(coil_addr != MBUS_SGBJQ_LIGHT_COIL_ADDR) return;
    if(g_mbus_sgbjq_cycle_response_mask != 0U)
        MBusCtrl_MarkCommunicationAlive(addr);
    else
        MBusCtrl_MarkCommunicationFailed(addr);
    if(g_mbus_sgbjq_cycle_value_mask == MBUS_SGBJQ_ALL_STATE_BITS &&
       g_mbus_sgbjq_output_state[addr] == 0U)
        MBusCtrl_ApplyDeviceState(addr, 0U);
    {
        uint8_t expected_outputs =
            (g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U) ?
            MBUS_SGBJQ_ALL_STATE_BITS :
            (uint8_t)(g_control_requested_outputs[addr] & MBUS_SGBJQ_ALL_STATE_BITS);
        if(((g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U) ||
            g_soundlight_policy_valid[addr] != 0U) &&
           g_mbus_sgbjq_output_state[addr] != expected_outputs)
            MBusCtrl_QueueFixedSoundLightTarget(addr);
    }
    g_mbus_sgbjq_pair_pending_addr = 0U;
    g_mbus_sgbjq_cycle_response_mask = 0U;
    g_mbus_sgbjq_cycle_value_mask = 0U;
}

/* 普通轮询超时不会阻塞控制首发；识别超时在这里记录，正常设备保留失败计数。 */
static uint8_t MBusCtrl_ServiceNormalPollWait(void)
{
    uint8_t addr;
    uint8_t function;
    uint16_t start_addr;
    if(g_mbus_poll_wait_response == 0U) return 0U;
    if(++g_mbus_poll_wait_ticks < MBUS_NORMAL_POLL_RESPONSE_WAIT_TICKS) return 1U;

    addr = g_mbus_poll_active_addr;
    function = g_mbus_poll_active_function;
    start_addr = g_mbus_poll_active_start_addr;
    MBusCtrl_FinishNormalPoll(addr);
    if(g_mbus_poll_registration != 0U)
    {
        g_mbus_poll_registration = 0U;
        DeviceReg_CompleteProbe(DEVICE_REG_LOOP2, addr,
                                DEVICE_REG_PROBE_NO_RESPONSE, 0U);
        return 0U; /* 登记问询不改变正式在线或掉线状态。 */
    }
    if(addr > 0U && addr < MBUS_CONTROL_MAX_DEVICES)
    {
        if(g_mbus_ctrl_devices[addr].type_confirmed != 0U)
        {
            if(g_mbus_ctrl_devices[addr].dev_type == MBUS_CONTROL_DEV_SGBJQ &&
               function == 0x01U &&
               (start_addr == MBUS_SGBJQ_SOUND_COIL_ADDR ||
                start_addr == MBUS_SGBJQ_LIGHT_COIL_ADDR))
                MBusCtrl_RecordSoundLightPoll(addr, start_addr, 0U, 0U, 0U);
            else
                MBusCtrl_MarkCommunicationFailed(addr);
        }
        else if(g_mbus_ctrl_devices[addr].identify_request_pending != 0U)
        {
            g_mbus_ctrl_devices[addr].identify_request_pending = 0U;
            MBusCtrl_MarkIdentifyFailure(addr,
                g_mbus_ctrl_devices[addr].identify_stage == MBUS2_STAGE_NATIONAL ?
                DEVICE_IDENTIFY_NATIONAL_NO_RESPONSE : DEVICE_IDENTIFY_PRODUCT_NO_RESPONSE);
        }
    }
    return 0U;
}

/* ============================================================
 * 接收数据处理: 校验CRC→解析04/05/10/06/03功能码响应
 * ============================================================ */

/* 处理已经完成组帧和CRC校验的单个响应。 */
static void MBus2ProcessReceivedFrame(const uint8_t *buf, uint16_t len)
{
    uint8_t dev_addr;
    if(len < 5U) return;
    dev_addr = buf[0];
    if(dev_addr == 0U || dev_addr >= MBUS_CONTROL_MAX_DEVICES) return;

    if(g_mbus_poll_registration != 0U &&
       MBusCtrl_IsActiveNormalPoll(dev_addr, 0x04U) != 0U)
    {
        DeviceRegProbeResult result = DEVICE_REG_PROBE_UNIDENTIFIED;
        uint16_t product_code = 0U;
        if(buf[1] == 0x04U && len == 11U && buf[2] == 6U)
        {
            uint16_t national_code = ((uint16_t)buf[3] << 8) | buf[4];
            uint16_t sensor_mask = ((uint16_t)buf[7] << 8) | buf[8];
            product_code = ((uint16_t)buf[5] << 8) | buf[6];
            if(MBusCtrl_MapProductType(product_code) != MBUS_CONTROL_DEV_UNKNOWN &&
               DeviceRegistry_IsNationalProductMatch(national_code, product_code) != 0U &&
               (DeviceRegistry_RequiresSensorMask(product_code) == 0U ||
                DeviceRegistry_IsSensorMaskValid(product_code, sensor_mask) != 0U))
                result = DEVICE_REG_PROBE_IDENTIFIED;
        }
        MBusCtrl_FinishNormalPoll(dev_addr);
        g_mbus_poll_registration = 0U;
        DeviceReg_CompleteProbe(DEVICE_REG_LOOP2, dev_addr, result, product_code);
        return;
    }

    if(buf[1] == 0x01U && MBusCtrl_IsActiveNormalPoll(dev_addr, 0x01U) != 0U)
    {
        uint16_t start_addr = g_mbus_poll_active_start_addr;
        uint8_t coil_on;
        if(len != 6U || buf[2] != 1U || (buf[3] & 0xFEU) != 0U)
        {
            g_mbus2_uart_diag.rx_invalid_length_count++;
            return;
        }
        coil_on = (buf[3] & 0x01U) != 0U ? 1U : 0U;
        MBusCtrl_FinishNormalPoll(dev_addr);
        MBusCtrl_RecordSoundLightPoll(dev_addr, start_addr, 1U, 1U, coil_on);
    }
    else if(buf[1] == 0x81U && len == 5U &&
            MBusCtrl_IsActiveNormalPoll(dev_addr, 0x01U) != 0U)
    {
        uint16_t start_addr = g_mbus_poll_active_start_addr;
        MBusCtrl_FinishNormalPoll(dev_addr);
        MBusCtrl_RecordSoundLightPoll(dev_addr, start_addr, 1U, 0U, 0U);
    }
    else if(buf[1] == 0x04U && MBusCtrl_IsActiveNormalPoll(dev_addr, 0x04U) != 0U)
    {
        uint8_t register_count = DeviceRegistry_GetRegisterCount(
                                     g_mbus_ctrl_devices[dev_addr].product_code);
        uint8_t expected_byte_count =
            g_mbus_ctrl_devices[dev_addr].identify_request_pending != 0U ? 6U :
            (register_count != 0U ? (uint8_t)(register_count * 2U) : 2U);
        if(len != (uint16_t)(expected_byte_count + 5U) || buf[2] != expected_byte_count)
        {
            g_mbus2_uart_diag.rx_invalid_length_count++;
            return;
        }
        MBusCtrl_FinishNormalPoll(dev_addr);
        if(g_mbus_ctrl_devices[dev_addr].identify_request_pending != 0U)
        {
            g_mbus_ctrl_devices[dev_addr].identify_request_pending = 0U;
            if(expected_byte_count == 6U)
            {
                uint16_t national_code = ((uint16_t)buf[3] << 8) | buf[4];
                uint16_t product_code = ((uint16_t)buf[5] << 8) | buf[6];
                uint8_t type = MBusCtrl_MapProductType(product_code);
                g_mbus_ctrl_devices[dev_addr].national_type_code = national_code;
                if(type == MBUS_CONTROL_DEV_UNKNOWN)
                    MBusCtrl_MarkIdentifyFailure(dev_addr, DEVICE_IDENTIFY_PRODUCT_UNKNOWN);
                else if(DeviceRegistry_IsNationalProductMatch(national_code, product_code) == 0U)
                    MBusCtrl_MarkIdentifyFailure(dev_addr, DeviceRegistry_IsNationalTypeKnown(national_code) != 0U ?
                                                DEVICE_IDENTIFY_CODE_MISMATCH : DEVICE_IDENTIFY_NATIONAL_UNKNOWN);
                else
                {
                    g_mbus_ctrl_devices[dev_addr].product_code = product_code;
                    g_mbus_ctrl_devices[dev_addr].dev_type = type;
                    g_mbus_ctrl_devices[dev_addr].type_confirmed = 1U;
                    g_mbus_ctrl_devices[dev_addr].identify_stage = MBUS2_STAGE_COMPLETE;
                    g_mbus_ctrl_devices[dev_addr].identify_fail_count = 0U;
                    MBusCtrl_MarkCommunicationAlive(dev_addr);
                    DeviceRegistry_SetIdentifyError(DEVICE_REGISTRY_LOOP2, dev_addr, DEVICE_IDENTIFY_OK);
                    if(type == MBUS_CONTROL_DEV_SGBJQ &&
                       (g_fixed_detector_fire_active != 0U || g_fixed_manual_fire_active != 0U))
                        MBusCtrl_QueueFixedSoundLightTarget(dev_addr);
                }
            }
        }
        else
        {
            if(g_mbus_ctrl_devices[dev_addr].dev_type == MBUS_CONTROL_DEV_FCM1011)
            {
                uint16_t input_state = ((uint16_t)buf[3] << 8) | buf[4];
                uint16_t output_state = ((uint16_t)buf[7] << 8) | buf[8];
                MBusCtrl_MarkCommunicationAlive(dev_addr);
                MBusCtrl_RecordFcm1011Input(dev_addr, input_state);
                if(output_state <= 4U)
                    g_mbus_ctrl_devices[dev_addr].output_state = (uint8_t)output_state;
            }
            else if(g_mbus_ctrl_devices[dev_addr].dev_type == MBUS_CONTROL_DEV_FCM1012)
            {
                uint16_t output1_state = ((uint16_t)buf[3] << 8) | buf[4];
                uint16_t output2_state = ((uint16_t)buf[5] << 8) | buf[6];
                MBusCtrl_MarkCommunicationAlive(dev_addr);
                if(output1_state <= 4U)
                    g_mbus_ctrl_devices[dev_addr].output_state = (uint8_t)output1_state;
                else
                    g_mbus2_uart_diag.rx_protocol_exception_count++;
                if(output2_state <= 4U)
                    g_mbus_ctrl_devices[dev_addr].output_state_2 = (uint8_t)output2_state;
                else
                    g_mbus2_uart_diag.rx_protocol_exception_count++;
            }
            else
            {
                MBusCtrl_MarkCommunicationAlive(dev_addr);
                if(expected_byte_count == 2U)
                {
                    uint16_t data = ((uint16_t)buf[3] << 8) | buf[4];
                    if(g_mbus_ctrl_devices[dev_addr].dev_type == MBUS_CONTROL_DEV_FIRE_DISPLAY)
                    {
                        if(data == 0U || data == 1U || data == 8U)
                            g_mbus_ctrl_devices[dev_addr].sensor_state = (uint8_t)data;
                    }
                    else if(data <= 1U)
                    {
                        MBusCtrl_ApplyDeviceState(dev_addr, (uint8_t)data);
                    }
                }
            }
        }
    }
    else if(buf[1] == 0x84U && len == 5U &&
            MBusCtrl_IsActiveNormalPoll(dev_addr, 0x04U) != 0U)
    {
        g_mbus2_uart_diag.rx_protocol_exception_count++;
        MBusCtrl_FinishNormalPoll(dev_addr);
        if(g_mbus_ctrl_devices[dev_addr].identify_request_pending != 0U)
        {
            g_mbus_ctrl_devices[dev_addr].identify_request_pending = 0U;
            MBusCtrl_MarkIdentifyFailure(dev_addr,
                g_mbus_ctrl_devices[dev_addr].identify_stage == MBUS2_STAGE_NATIONAL ?
                DEVICE_IDENTIFY_NATIONAL_NO_RESPONSE : DEVICE_IDENTIFY_PRODUCT_NO_RESPONSE);
        }
        else
        {
            MBusCtrl_MarkCommunicationAlive(dev_addr);
        }
    }
    else if(buf[1] == 0x05U &&
            g_active_control_valid != 0U &&
            g_control_wait_response != 0U &&
            dev_addr == g_active_control.request.addr &&
            (g_active_control.driver_id == DEVICE_CONTROL_DRIVER_SGBJQ ||
             g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1011 ||
             g_active_control.driver_id == DEVICE_CONTROL_DRIVER_FCM1012) &&
            len == 8U &&
            (((uint16_t)buf[2] << 8) | buf[3]) == g_active_control_coil_addr &&
            (((uint16_t)buf[4] << 8) | buf[5]) == g_active_control_coil_value)
    {
        MBusCtrl_CompleteActiveChannel(MBUS_CTRL_STATUS_SUCCESS);
    }
    else if(buf[1] == 0x85U && len == 5U &&
            g_active_control_valid != 0U &&
            g_control_wait_response != 0U &&
            dev_addr == g_active_control.request.addr)
    {
        g_mbus2_uart_diag.rx_protocol_exception_count++;
        MBusCtrl_CompleteActiveChannel(MBUS_CTRL_STATUS_RESPONSE_ERROR);
    }
    else if(buf[1] == 0x10U &&
            g_mbus_ctrl_devices[dev_addr].dev_type == MBUS_CONTROL_DEV_FIRE_DISPLAY &&
            g_fire_display_wait_response != 0U &&
            dev_addr == g_fire_display_active_addr &&
            len == 8U &&
            buf[2] == 0U && buf[3] == 0x4EU &&
            buf[4] == 0U && buf[5] == 4U)
    {
        MBusFireDisplayEvent *event = &g_fire_display_event_queue[g_fire_display_event_head];
        event->pending_displays &= ~(1ULL << dev_addr);
        g_fire_display_last_send_tick[dev_addr] = osKernelGetTickCount();
        g_fire_display_wait_response = 0U;
        g_fire_display_wait_ticks = 0U;
        g_fire_display_retry_count = 0U;
        g_fire_display_active_addr = 0U;
        g_mbus_priority_yield_pending = 1U;
        if(event->pending_displays == 0U)
        {
            g_fire_display_event_head = (g_fire_display_event_head + 1U) % MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN;
            g_fire_display_event_count--;
        }
    }
}

static uint8_t MBusCtrl_GetActiveRxTransaction(uint8_t *addr, uint8_t *function)
{
    if(g_mbus_poll_wait_response != 0U)
    {
        *addr = g_mbus_poll_active_addr;
        *function = g_mbus_poll_active_function;
        return 1U;
    }
    if(g_control_wait_response != 0U && g_active_control_valid != 0U)
    {
        *addr = g_active_control.request.addr;
        *function = 0x05U;
        return 1U;
    }
    if(g_fire_display_wait_response != 0U && g_fire_display_active_addr != 0U)
    {
        *addr = g_fire_display_active_addr;
        *function = 0x10U;
        return 1U;
    }
    return 0U;
}

static void MBusCtrl_DropRxBytes(uint16_t count)
{
    if(count >= g_mbus2_rx_frame_len)
    {
        g_mbus2_rx_frame_len = 0U;
        return;
    }
    memmove(g_mbus2_rx_frame, &g_mbus2_rx_frame[count], g_mbus2_rx_frame_len - count);
    g_mbus2_rx_frame_len = (uint16_t)(g_mbus2_rx_frame_len - count);
}

static void MBusCtrl_ResyncRxFrame(uint8_t addr, uint8_t function)
{
    uint16_t pos;
    for(pos = 1U; pos + 1U < g_mbus2_rx_frame_len; pos++)
    {
        if(g_mbus2_rx_frame[pos] == addr &&
           (g_mbus2_rx_frame[pos + 1U] == function ||
            g_mbus2_rx_frame[pos + 1U] == (uint8_t)(function | 0x80U))) break;
    }
    MBusCtrl_DropRxBytes(pos < g_mbus2_rx_frame_len ? pos : g_mbus2_rx_frame_len);
    g_mbus2_uart_diag.rx_resync_count++;
}

static void MBusCtrl_TryProcessRxFrame(void)
{
    uint8_t addr;
    uint8_t function;
    uint8_t received_function;
    uint16_t expected_length;
    uint16_t crc16;

    while(g_mbus2_rx_frame_len > 0U)
    {
        if(MBusCtrl_GetActiveRxTransaction(&addr, &function) == 0U)
        {
            g_mbus2_rx_frame_len = 0U;
            return;
        }
        if(g_mbus2_rx_frame[0] != addr)
        {
            MBusCtrl_ResyncRxFrame(addr, function);
            continue;
        }
        if(g_mbus2_rx_frame_len < 2U) return;
        received_function = g_mbus2_rx_frame[1];
        if(received_function != function &&
           received_function != (uint8_t)(function | 0x80U))
        {
            MBusCtrl_ResyncRxFrame(addr, function);
            continue;
        }

        /* 读请求及10写多寄存器请求可与响应区分；05写响应本身就是标准回显格式。 */
        if((function == 0x01U || function == 0x04U || function == 0x10U) &&
           g_mbus2_tx_request_len != 0U)
        {
            uint16_t compare_length = g_mbus2_rx_frame_len < g_mbus2_tx_request_len ?
                                      g_mbus2_rx_frame_len : g_mbus2_tx_request_len;
            if(memcmp(g_mbus2_rx_frame, g_mbus2_tx_request, compare_length) == 0)
            {
                if(g_mbus2_rx_frame_len < g_mbus2_tx_request_len) return;
                MBusCtrl_DropRxBytes(g_mbus2_tx_request_len);
                g_mbus2_uart_diag.rx_echo_count++;
                continue;
            }
        }

        if((received_function & 0x80U) != 0U)
            expected_length = 5U;
        else if(received_function == 0x05U || received_function == 0x10U)
            expected_length = 8U;
        else
        {
            if(g_mbus2_rx_frame_len < 3U) return;
            expected_length = (uint16_t)g_mbus2_rx_frame[2] + 5U;
        }
        if(expected_length < 5U || expected_length > sizeof(g_mbus2_rx_frame))
        {
            g_mbus2_uart_diag.rx_invalid_length_count++;
            MBusCtrl_ResyncRxFrame(addr, function);
            continue;
        }
        if(g_mbus2_rx_frame_len < expected_length) return;

        crc16 = ((uint16_t)g_mbus2_rx_frame[expected_length - 1U] << 8) |
                g_mbus2_rx_frame[expected_length - 2U];
        if(CalcCrc16(g_mbus2_rx_frame, expected_length - 2U) != crc16)
        {
            g_mbus2_uart_diag.rx_crc_error_count++;
            MBusCtrl_ResyncRxFrame(addr, function);
            continue;
        }

        MBus2ProcessReceivedFrame(g_mbus2_rx_frame, expected_length);
        MBusCtrl_DropRxBytes(expected_length);
    }
}

/* 将任意DMA片段按连续字节流消费，允许一帧分段到达，也允许一次回调包含多帧。 */
static void MBus2ReceiveSlaveDataDeal(void)
{
    uint16_t count;
    uint16_t i;
    while((count = MBus2UartRead(g_mbus2_rx_chunk, sizeof(g_mbus2_rx_chunk))) != 0U)
    {
        g_mbus2_last_rx_tick = osKernelGetTickCount();
        g_mbus2_rx_guard_active = 1U;
        for(i = 0U; i < count; i++)
        {
            if(g_mbus2_rx_frame_len >= sizeof(g_mbus2_rx_frame))
            {
                uint8_t addr = 0U;
                uint8_t function = 0U;
                g_mbus2_uart_diag.rx_invalid_length_count++;
                if(MBusCtrl_GetActiveRxTransaction(&addr, &function) != 0U)
                    MBusCtrl_ResyncRxFrame(addr, function);
                else
                    g_mbus2_rx_frame_len = 0U;
            }
            g_mbus2_rx_frame[g_mbus2_rx_frame_len++] = g_mbus2_rx_chunk[i];
            MBusCtrl_TryProcessRxFrame();
        }
    }
}

/* 登记用同一USART2单事务路径发送身份问询，不借用正式上线标志。 */
static uint8_t MBusCtrl_TryStartRegistrationProbe(void)
{
    uint8_t address;
    uint8_t frame[8];
    uint16_t crc;
    if(g_mbus_poll_wait_response != 0U ||
       g_mbus_sgbjq_pair_pending_addr != 0U ||
       DeviceReg_TakeProbe(DEVICE_REG_LOOP2, &address) == 0U) return 0U;
    frame[0] = address;
    frame[1] = 0x04U;
    frame[2] = 0U;
    frame[3] = 0U;
    frame[4] = 0U;
    frame[5] = 3U;
    crc = CalcCrc16(frame, 6U);
    frame[6] = (uint8_t)crc;
    frame[7] = (uint8_t)(crc >> 8);
    if(MBusCtrl_SendFrame(frame, sizeof(frame)) != HAL_OK)
    {
        DeviceReg_ReportSendFailure(DEVICE_REG_LOOP2, address);
        return 0U;
    }
    g_mbus_poll_active_addr = address;
    g_mbus_poll_active_function = 0x04U;
    g_mbus_poll_active_start_addr = 0U;
    g_mbus_poll_wait_response = 1U;
    g_mbus_poll_wait_ticks = 0U;
    g_mbus_poll_registration = 1U;
    g_mbus_normal_since_probe = 0U;
    return 1U;
}

/* 最多构造并发送一笔普通状态/识别事务；公平让行和常规轮询共用此路径，避免逻辑分叉。 */
static uint8_t MBusCtrl_TryStartNormalPoll(uint8_t *modbusbuf)
{
    MBusControlPollingManage();
    if(ReceiveDataFromMBus2Queue(modbusbuf) != 1) return 0U;

    if(MBusCtrl_SendFrame(modbusbuf, 8U) == HAL_OK)
    {
        g_mbus_poll_active_addr = modbusbuf[0];
        g_mbus_poll_active_function = modbusbuf[1];
        g_mbus_poll_active_start_addr = ((uint16_t)modbusbuf[2] << 8) | modbusbuf[3];
        g_mbus_poll_wait_response = 1U;
        g_mbus_poll_wait_ticks = 0U;
        g_mbus_poll_last_send_tick[modbusbuf[0]] = osKernelGetTickCount();
        if(g_mbus_normal_since_probe < 8U) g_mbus_normal_since_probe++;
        if(modbusbuf[1] == 0x01U &&
           g_mbus_poll_active_start_addr == MBUS_SGBJQ_SOUND_COIL_ADDR)
        {
            g_mbus_sgbjq_pair_pending_addr = modbusbuf[0];
            g_mbus_sgbjq_cycle_response_mask = 0U;
            g_mbus_sgbjq_cycle_value_mask = 0U;
        }
        return 1U;
    }

    if(modbusbuf[0] > 0U && modbusbuf[0] < MBUS_CONTROL_MAX_DEVICES)
        g_mbus_ctrl_devices[modbusbuf[0]].identify_request_pending = 0U;
    return 0U;
}

/* ============================================================
 * RTOS轮询任务: 主循环→接收处理→控制服务(声光/显示盘)→轮询调度, 间隔20ms
 * 轮询间隔: 响应驱动，收到回复后下一任务周期立即轮询下一台
 * 控制服务: 声光报警器优先于火灾显示盘, 有控制事务时暂停轮询
 * ============================================================ */

static void MBusCtrl_ClearPendingForLoopDisable(void)
{
    uint8_t addr;
    taskENTER_CRITICAL();
    g_control_queue_head = 0U;
    g_control_queue_tail = 0U;
    g_control_queue_count = 0U;
    for(addr = 1U; addr < MBUS_CONTROL_MAX_DEVICES; addr++)
    {
        g_control_pending_count[addr] = 0U;
        if(g_mbus_ctrl_devices[addr].disconnect_count < MBUS_CONTROL_DISCONNECT_THRESHOLD)
            g_mbus_ctrl_devices[addr].disconnect_count = 0U;
        g_mbus_poll_recovery_count[addr] = 0U;
        if(g_control_status[addr] == MBUS_CTRL_STATUS_PENDING ||
           g_control_status[addr] == MBUS_CTRL_STATUS_SENDING)
            g_control_status[addr] = MBUS_CTRL_STATUS_IDLE;
    }
    taskEXIT_CRITICAL();
    /* 禁用时归还登记请求，重新启用后不会遗留在途占用。 */
    if(g_mbus_poll_registration != 0U)
        DeviceReg_CancelProbe(DEVICE_REG_LOOP2, g_mbus_poll_active_addr);
    MBusCtrl_ResetActiveControl();
    g_mbus_poll_wait_response = 0U;
    g_mbus_poll_registration = 0U;
    g_mbus_poll_wait_ticks = 0U;
    g_mbus_poll_active_addr = 0U;
    g_fire_display_wait_response = 0U;
    g_fire_display_wait_ticks = 0U;
    g_fire_display_retry_count = 0U;
    g_fire_display_active_addr = 0U;
    g_mbus2_rx_frame_len = 0U;
    g_mbus2_tx_request_len = 0U;
    MBus2UartClearRx();
}

void MBusControlPollSlaveAndReceiveTask(void* parameter)
{
    uint8_t modbusbuf[8] = {0};
    uint8_t loop_was_enabled = 1U;


    for (;;)
    {
        uint8_t mbus2_control_busy = 0U;

        if(GetLoopEnableState(2U) == 0U)
        {
            if(loop_was_enabled != 0U)
            {
                MBusCtrl_ClearPendingForLoopDisable();
                loop_was_enabled = 0U;
            }
            osDelay(20U);
            continue;
        }
        if(loop_was_enabled == 0U)
        {
            g_mbus2_rx_frame_len = 0U;
            g_mbus2_rx_guard_active = 0U;
            g_mbus_poll_wait_ticks = 0U;
            MBus2UartClearRx();
            loop_was_enabled = 1U;
        }

        (void)MBus2UartEnsureRx();
        MBus2ReceiveSlaveDataDeal();
        SprayOutputPolicy_Process();
        /* 普通01/04问询保持单事务；收到回复立即释放，约120ms无回复自动超时。 */
        if(MBusCtrl_ServiceNormalPollWait() != 0U)
        {
            osDelay(20);
            continue;
        }
        if(g_mbus2_rx_guard_active != 0U &&
           (uint32_t)(osKernelGetTickCount() - g_mbus2_last_rx_tick) < MBUS2_INTER_FRAME_GUARD_MS)
        {
            osDelay(20);
            continue;
        }
        MBusCtrl_ServiceBroadcastReset();
        if((int32_t)(osKernelGetTickCount() - g_mbus2_reset_grace_until) < 0)
        {
            osDelay(20);
            continue;
        }
        /* 首次控制保持即时；高优先级事务完成后，给普通状态/识别轮询一次发送机会。 */
        if(g_mbus_priority_yield_pending != 0U &&
           g_fire_display_wait_response == 0U && g_control_wait_response == 0U)
        {
            if(MBusCtrl_TryStartNormalPoll(modbusbuf) != 0U)
            {
                g_mbus_priority_yield_pending = 0U;
                osDelay(20);
                continue;
            }
        }
        /* 首轮声光双发完成后显示盘优先，未确认通道在后台让行后重试。 */
        if(g_fire_display_wait_response != 0U)
            mbus2_control_busy = MBusCtrl_ServiceFireDisplayEvents();
        else if(g_active_control_valid != 0U && g_active_control_retry_phase != 0U &&
                g_control_wait_response == 0U && g_fire_display_event_count != 0U)
        {
            if(MBusCtrl_ServiceFireDisplayEvents() != 0U)
                mbus2_control_busy = 1U;
            else
                mbus2_control_busy = MBusCtrl_ServiceControlRequest();
        }
        else if(g_active_control_valid != 0U)
            mbus2_control_busy = MBusCtrl_ServiceControlRequest();
        else if(g_fire_display_event_count != 0U && g_fire_display_wait_for_first_control == 0U)
            mbus2_control_busy = MBusCtrl_ServiceFireDisplayEvents();
        else if(MBusCtrl_ServiceControlRequest() != 0U)
        {
            g_fire_display_wait_for_first_control = 0U;
            mbus2_control_busy = 1U;
        }
        else if(MBusCtrl_ServiceFireDisplayEvents() != 0U)
        {
            g_fire_display_wait_for_first_control = 0U;
            mbus2_control_busy = 1U;
        }

        if (mbus2_control_busy != 0U)
        {
            osDelay(20);
            continue;
        }

        if(g_mbus_normal_since_probe >= 8U &&
           MBusCtrl_TryStartRegistrationProbe() != 0U)
        {
            osDelay(20);
            continue;
        }
        if(MBusCtrl_TryStartNormalPoll(modbusbuf) != 0U)
            g_mbus_priority_yield_pending = 0U;
        else
            (void)MBusCtrl_TryStartRegistrationProbe();

        osDelay(20);
    }
}

/* ============================================================
 * FreeRTOS消息队列接口: MBus2轮询数据队列操作
 * ============================================================ */

/* 将Modbus帧发送到MBus2队列(非阻塞, 队列满返回0) */
int8_t SendDataToMBus2Queue(uint8_t *buf, uint8_t buf_len)
{
    if (xMBus2QueueHandle == NULL)
        return 0;
    if (xQueueSend(xMBus2QueueHandle, buf, 0) == pdFALSE)
        return 0;
    return 1;
}

/* 从MBus2队列接收数据(非阻塞, 队列空返回0) */
int8_t ReceiveDataFromMBus2Queue(uint8_t *buf)
{
    if (xMBus2QueueHandle == NULL)
        return 0;
    if (xQueueReceive(xMBus2QueueHandle, buf, 0) == pdFALSE)
        return 0;
    return 1;
}

/* ============================================================
 * 火灾显示盘事件发布: 入队事件到环形队列
 * ============================================================ */

/* 向火灾显示盘事件队列推送一条事件(回路/地址/探测器类型/报警类型) */
uint8_t MBusCtrl_PostFireDisplayEvent(uint8_t loop, uint8_t addr, uint8_t detector_type, uint8_t alarm_type)
{
    uint8_t display_addr;
    uint8_t queue_tail;
    uint64_t targets = 0U;
    if(loop == 0U || loop > 3U || addr == 0U ||
       addr >= MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR || detector_type == 0U ||
       alarm_type > MBUS_FIRE_DISPLAY_ALARM_FAULT) return 0U;
#if !MBUS_HAND_AUTO_DISPLAY_ENABLE
    /* 只屏蔽回路2手报的全体显示盘广播，其他回路和事件类型保持原行为。 */
    if(loop == 2U && detector_type == MBUS_FIRE_DISPLAY_DETECT_MANUAL)
        return 1U;
#endif
#if !MBUS_DETECTOR_AUTO_DISPLAY_ENABLE
    /* 回路1/3探测器事件不做全体广播，由外部策略定向发送。 */
    if((loop == 1U || loop == 3U) &&
       detector_type >= MBUS_FIRE_DISPLAY_DETECT_TEMP &&
       detector_type <= MBUS_FIRE_DISPLAY_DETECT_H2)
        return 1U;
#endif
    taskENTER_CRITICAL();
    if(g_fire_display_last_event_valid[loop][addr] != 0U &&
       g_fire_display_last_detector_type[loop][addr] == detector_type &&
       g_fire_display_last_alarm_type[loop][addr] == alarm_type)
    {
        taskEXIT_CRITICAL();
        return 1U;
    }
    taskEXIT_CRITICAL();
    for(display_addr = 1U; display_addr < MBUS_CONTROL_MAX_DEVICES; display_addr++)
    {
        if(g_mbus_ctrl_devices[display_addr].online != 0U &&
           g_mbus_ctrl_devices[display_addr].type_confirmed != 0U &&
           g_mbus_ctrl_devices[display_addr].disconnect_count < MBUS_CONTROL_DISCONNECT_THRESHOLD &&
           g_mbus_ctrl_devices[display_addr].dev_type == MBUS_CONTROL_DEV_FIRE_DISPLAY)
            targets |= (1ULL << display_addr);
    }
    if(targets == 0U) return 0U;
    taskENTER_CRITICAL();
    if(g_fire_display_last_event_valid[loop][addr] != 0U &&
       g_fire_display_last_detector_type[loop][addr] == detector_type &&
       g_fire_display_last_alarm_type[loop][addr] == alarm_type)
    {
        taskEXIT_CRITICAL();
        return 1U;
    }
    if(g_fire_display_event_count >= MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN)
    {
        taskEXIT_CRITICAL();
        return 0U;
    }
    queue_tail = (uint8_t)((g_fire_display_event_head + g_fire_display_event_count) %
                           MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN);
    g_fire_display_event_queue[queue_tail].loop = loop;
    g_fire_display_event_queue[queue_tail].addr = addr;
    g_fire_display_event_queue[queue_tail].detector_type = detector_type;
    g_fire_display_event_queue[queue_tail].alarm_type = alarm_type;
    g_fire_display_event_queue[queue_tail].target_displays = targets;
    g_fire_display_event_queue[queue_tail].pending_displays = targets;
    g_fire_display_event_count++;
    g_fire_display_last_event_valid[loop][addr] = 1U;
    g_fire_display_last_detector_type[loop][addr] = detector_type;
    g_fire_display_last_alarm_type[loop][addr] = alarm_type;
    if(loop == 2U && detector_type == MBUS_FIRE_DISPLAY_DETECT_MANUAL &&
       alarm_type == MBUS_FIRE_DISPLAY_ALARM_FIRE)
        g_fire_display_wait_for_first_control = 1U;
    taskEXIT_CRITICAL();
    return 1U;
}

/* 向指定层显发送事件；复用原队列、回复校验、有限重试和普通轮询让行机制。
 * 从远端(origin/master 91925b1)合入。 */
uint8_t MBusCtrl_PostFireDisplayEventTo(uint8_t display_addr, uint8_t source_loop,
                                       uint8_t source_addr, uint8_t detector_type,
                                       uint8_t alarm_type)
{
    uint8_t offset;
    uint8_t queue_index;
    uint8_t queue_tail;
    uint64_t target;
    MBusFireDisplayEvent *event;

    if(display_addr == 0U || display_addr >= MBUS_CONTROL_MAX_DEVICES ||
       source_loop == 0U || source_loop > 3U || source_addr == 0U ||
       source_addr >= MBUS_FIRE_DISPLAY_EVENT_SOURCE_MAX_ADDR ||
       detector_type == 0U || alarm_type > MBUS_FIRE_DISPLAY_ALARM_FAULT)
        return 0U;
    if(g_mbus_ctrl_devices[display_addr].online == 0U ||
       g_mbus_ctrl_devices[display_addr].type_confirmed == 0U ||
       g_mbus_ctrl_devices[display_addr].disconnect_count >= MBUS_CONTROL_DISCONNECT_THRESHOLD ||
       g_mbus_ctrl_devices[display_addr].dev_type != MBUS_CONTROL_DEV_FIRE_DISPLAY)
        return 0U;

    target = (1ULL << display_addr);
    taskENTER_CRITICAL();
    /* 同一事件可追加不同目标；同一目标重复调用不会重复占用队列或重复发送。 */
    for(offset = 0U; offset < g_fire_display_event_count; offset++)
    {
        queue_index = (uint8_t)((g_fire_display_event_head + offset) %
                                MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN);
        event = &g_fire_display_event_queue[queue_index];
        if(event->loop == source_loop && event->addr == source_addr &&
           event->detector_type == detector_type && event->alarm_type == alarm_type)
        {
            if((event->target_displays & target) == 0U)
            {
                event->target_displays |= target;
                event->pending_displays |= target;
            }
            taskEXIT_CRITICAL();
            return 1U;
        }
    }
    if(g_fire_display_event_count >= MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN)
    {
        taskEXIT_CRITICAL();
        return 0U;
    }
    queue_tail = (uint8_t)((g_fire_display_event_head + g_fire_display_event_count) %
                           MBUS_FIRE_DISPLAY_EVENT_QUEUE_LEN);
    event = &g_fire_display_event_queue[queue_tail];
    event->loop = source_loop;
    event->addr = source_addr;
    event->detector_type = detector_type;
    event->alarm_type = alarm_type;
    event->target_displays = target;
    event->pending_displays = target;
    g_fire_display_event_count++;
    taskEXIT_CRITICAL();
    return 1U;
}


/*--------------------------------------------------------------
 * XR5000_FIRE_LATCH_20261112: 复位时清除"显示盘事件去重"状态。
 * 火警锁存后不再下发清除帧, 若不复位去重状态, 复位后重新报警
 * 会被判为重复事件而不再推送到显示盘。
 * 只允许由系统复位/分区复位调用。
 *--------------------------------------------------------------*/
void MBusCtrl_ClearFireDisplayDedup(void)
{
    taskENTER_CRITICAL();
    memset(g_fire_display_last_event_valid, 0, sizeof(g_fire_display_last_event_valid));
    memset(g_fire_display_last_detector_type, 0, sizeof(g_fire_display_last_detector_type));
    memset(g_fire_display_last_alarm_type, 0, sizeof(g_fire_display_last_alarm_type));
    taskEXIT_CRITICAL();
}

/*--------------------------------------------------------------
 * XR5000_FIRE_LATCH_20261112: 系统复位解除"主机侧火警锁存"。
 * 清探测器/手报火警总闸 + 显示盘事件去重, 并重算声光目标。
 * 只允许由系统复位/重新上电调用。
 *--------------------------------------------------------------*/
void MBusCtrl_ResetFireAlarmLatch(void)
{
    taskENTER_CRITICAL();
    g_fixed_detector_fire_active = 0U;
    g_fixed_manual_fire_active   = 0U;
    taskEXIT_CRITICAL();
    MBusCtrl_ClearFireDisplayDedup();
    MBusCtrl_RefreshFixedSoundLightTargets();
}


void MBusCtrl_InjectSensorState(uint8_t addr, uint8_t state)
{
    if (addr == 0 || addr >= MBUS_CONTROL_MAX_DEVICES)
        return;
    g_mbus_ctrl_devices[addr].online = 1;
    g_mbus_ctrl_devices[addr].disconnect_count = 0;
    g_mbus_ctrl_devices[addr].sensor_state = state;
}
