/*==============================================================
 * 文件名称   : bsp_logic_dev.c
 * 模块功能   : 联动逻辑硬件抽象层(设备状态查询/控制实现文件)
 * 运行平台   : STM32H723ZGT6 @ 320MHz, Keil MDK-ARM
 * 功能说明   : 对硬件设备状态查询和控制操作封装为统一接口，
 *              - 查询各回路设备状态（各回路相关 getter 封装）；
 *              - 执行设备（各回路+设备路由到继电器/风机）；
 *              - 手动/自动模式
 *
 * 架构层次   : HARDWARE ABSTRACTION
 *
 * 5位数字说明: 条件/条件动作使用5位数字
 *              前2位=回路号, 后3位=设备号
 *              条件: loop_no=探测回路, dev_no=探测设备号
 *              动作: loop_no=控制回路, dev_no=执行设备号
 *
 * 各回路说明:
 *   探测回路1(loop_no=1) : MBus回路探测器(bsp_mbus.c)
 *              温度/烟雾等探测器 getter 封装支持多种传感器类型
 *   探测回路2(loop_no=2) : MBus回路设备(bsp_mbus_control.c)
 *              通过设备状态寄存器判断报警，配合 sensor_type
 *   探测回路3(loop_no=3) : RS485探测器(bsp_rs485_detect.c)
 *              支持全7种传感器类型（温度/烟雾/CO/H2/VOC/CH4/压力）
 *   控制回路2(loop_no=2) : MBus回路设备（联动输出设备），
 *               通过MBusCtrl_Request异步控制输出设备, 不直接占用UART2
 *               channel=1-4为通道位掩码控制, 99=全部通道
 *   控制回路1/3(loop_no=1/3) : 不支持控制(回路1原控制继电器逻辑已删除)
 *
 * 依赖模块   :
 *   - bsp_logic_expr.h    : Cond_t, ExecMode
 *   - bsp_logic_engine.h  : SetControlFunc, SetAutoModeFunc
 *   - cmd_process.h       : zhu_state, bei_state
 *   - bsp_mbus.h          : 回路1探测器状态 getter
 *   - bsp_mbus_control.h  : 回路2设备状态/控制 getter
 *   - bsp_rs485_detect.h  : 回路3探测器状态/控制 getter
 *   - bsp_relay.h         : SoundLightRelayCtrl, OutFire1/2RelayCtrl等
 *   - bsp_ctrl_bus.h      : Fan1CtrlOpen/Close
 *   - bsp_internal_board.h: getSysHandAutoState, KEY_AUTO
 *   - bsp_key.h           : getHandPaperState
 *==============================================================*/

#include "bsp_logic_dev.h"          /* 自身头文件 */
#include "bsp_logic_engine.h"       /* 需要LogicEngine_SetControlFunc等 */
#include "cmd_process.h"            /* zhu_state, bei_state */
#include "bsp_mbus.h"               /* 回路1探测器状态 getter等 */
#include "bsp_mbus_control.h"       /* 回路2设备状态/控制 getter等 */
#include "bsp_rs485_detect.h"       /* 回路3探测器状态/控制 getter等 */
#include "bsp_relay.h"              /* 声光/继电器控制等 */
#include "bsp_ctrl_bus.h"           /* 风机控制等 */
#include "bsp_internal_board.h"     /* 手/自动模式查询 */
#include "bsp_fire_zone.h"         /* V7: 条件锁存按探测器所属分区清除 */
#include "bsp_key.h"                /* getHandPaperState() */
#include "bsp_debug.h"              /* DebugPrintf: test trace on UART4 */
#include "bsp_storage_event.h"  /* A8-1: 黑匣子联动事件存储接口(异步队列, 不阻塞调用) */

/*==============================================================
 * D级自动化测试钩子(当前测试用, 量产必须关闭!)
 * 说明: COM8调试口打印trace, 实测传感器不可用时, 自动化测试用
 *       周期触发联动流程(可选择任意回路), COM17记录黑匣子打点
 * 钩子1: 接管回路1设备1/2的条件查询, 60s周期相位轮转
 *        (0~25s=条件MET / 25~60s=条件LOST), 周期自动触发联动.
 * 钩子2: 绕过MBus控制链路, 直接模拟控制成功ret=0(Level1无硬件测试).
 * 说明: 联动逻辑自测流程详见 联动逻辑自测方案.md Part D
 *==============================================================*/
#define LOGIC_SELF_TEST_EN           0U   /* 1=条件自测钩子开, 0=关闭 */
#define LOGIC_SELF_TEST_PERIOD       60U  /* 模拟周期(秒) */
#define LOGIC_SELF_TEST_ON_S         25U  /* 每周期报警持续(秒) */
#define LOGIC_SELF_TEST_CTRL_BYPASS  0U   /* 1=控制旁路(Level1), 0=真实MBus(Level2) */

/*--------------------------------------------------------------
 * 第一部分: 设备状态查询
 *--------------------------------------------------------------*/

/*--------------------------------------------------------------
 * 函数名称：MatchAlarmLevel
 * 功能说明：将设备报警状态值与规则要求的报警级别进行匹配。
 *
 * 状态getter返回值的含义：
 *   0 = 正常（无报警）
 *   1 = 一级报警 / 预报警 / 一般报警
 *   2 = 二级报警 / 火警
 *   8 = 故障
 *
 * 参数说明：state - 设备当前状态值（0/1/2/8等）。
 *           level - 规则要求的报警级别（AlarmLevel枚举）。
 * 返回值：   1=匹配, 0=不匹配
 *--------------------------------------------------------------*/
static uint8_t MatchAlarmLevel(uint8_t state, uint8_t level)
{
    switch (level)
    {
    case LV_ANY:
        /* 任意报警: 状态1/2/3 均为报警; 故障(8)不算报警, 需用 LV_FAULT 条件 */
        return (state == 1 || state == 2 || state == 3) ? 1 : 0;

    case LV_HIGH:
        /* 现口径: 只要报警就触发。温度/烟雾报警(1)、CO/H2 低报(2)、高报(3) 一视同仁 */
        return (state == 1 || state == 2 || state == 3) ? 1 : 0;

    case LV_LOW:
        /* 同上, 与 LV_HIGH 保持一致 */
        return (state == 1 || state == 2 || state == 3) ? 1 : 0;

    case LV_FAULT:
        /* 故障: 状态8 = 设备故障 */
        return (state == 8) ? 1 : 0;

    default:
        /* 未识别级别: 按报警(不含故障)处理 */
        return (state == 1 || state == 2 || state == 3) ? 1 : 0;
    }
}

/*--------------------------------------------------------------
 * 函数名称：IsDeviceOnline
 * 功能说明：判断某回路某设备当前是否在线。
 * 参数说明：loop_no - 探测回路号（1-3）。
 *           dev_no  - 设备号
 * 返回值：   1=在线, 0=离线（未配置）
 *--------------------------------------------------------------*/
static uint8_t IsDeviceOnline(uint8_t loop_no, uint8_t dev_no)
{
    switch (loop_no)
    {
    case 1:
        /* 回路1: MBus回路探测器在线状态 */
        return (getPointTypeMixtureDetectOnlineState(dev_no) != 0) ? 1 : 0;

    case 2:
        /* 回路2: MBus回路设备在线标志 */
        return (MBusCtrl_GetOnline(dev_no) != 0) ? 1 : 0;

    case 3:
        /* 回路3: RS485探测器在线判断（无设备在线时返回0） */
        /* XR5000_LOOP3_ONLINE_RELAX_20261112: 与主机火警处理同口径。
         * 收到过有效传感器数据帧即视为在线, 不要求屏幕在线登记。 */
        if (RS485Detect_HasSensorData(dev_no) != 0U)
            return 1;
        return (RS485Detect_IsOnline(dev_no) != 0) ? 1 : 0;

    default:
        /* 未知回路: 未配置在线，默认为离线 */
        return 0;
    }
}

/*--------------------------------------------------------------
 * 函数名称：GetLoopScanMax
 * 功能说明：获取指定回路的通道扫描最大设备数量。
 * 参数说明：loop_no - 探测回路号（1-3）。
 * 返回值：   该回路的设备最大数量
 *--------------------------------------------------------------*/
static uint8_t GetLoopScanMax(uint8_t loop_no)
{
    switch (loop_no)
    {
    case 1:
        /* 回路1: MBus回路探测器最大地址 */
        return MIXTURE_DEVICE_MAX_ADDR;

    case 2:
        /* 回路2: MBus回路设备最大地址（1-63） */
        return MBUS_CONTROL_MAX_DEVICES;

    case 3:
        /* 回路3: RS485探测器最大设备数（1-32） */
        return RS485_DETECT_MAX_DEVICES;

    default:
        /* 未知回路: 返回0，不执行扫描 */
        return 0;
    }
}

/*--------------------------------------------------------------
 * 函数名称：ReadSensorState
 * 功能说明：对指定回路设备调用相应getter，获取当前报警状态。
 *           不直接处理通配扫描全流程状态查询，全部通过getter实现
 *
 * 各回路说明:
 *   回路1: MBus回路探测器（只支持温度/烟雾 getter，返回0/1值）
 *   回路2: MBus回路设备（按 sensor_type 查询设备状态）
 *   回路3: RS485探测器（支持全7种传感器）
 *
 * 参数说明：loop_no - 探测回路号（1-3）。
 *           dev_no  - 设备号
 *           sensor_type - 传感器类型（SensorType枚举）。
 * 返回值：   报警状态值（0=正常, 1=报警, 2=火警, 8=故障）
 *--------------------------------------------------------------*/
static uint8_t ReadSensorState(uint8_t loop_no, uint8_t dev_no, uint8_t sensor_type)
{
    uint8_t i;           /* 循环计数变量 */
    uint8_t type;        /* V7: 回路3设备类型, 逐通道报警判定用 */
    uint8_t sensor_idx;  /* RS485传感器索引 */

    /* 按回路分发处理 */
    switch (loop_no)
    {
    case 1:
        /* 回路1: MBus回路探测器
         * 只支持温度/烟雾两种传感器类型
         * getter返回0/1值（非报警值） */
        if (dev_no > MIXTURE_DEVICE_MAX_ADDR)
        {
            return 0;  /* 设备号超出范围 */
        }

        if (sensor_type == SENSOR_TEMPERATURE)
        {
            /* 温度报警状态查询 */
            return getPointTypeMixtureDetectTempertureMemory(dev_no);
        }
        else if (sensor_type == SENSOR_SMOKE)
        {
            /* 烟雾报警状态查询 */
            return getPointTypeMixtureDetectSmokeMemory(dev_no);
        }
        else if (sensor_type == SENSOR_ANY)
        {
            /* 通配查询: 温度 OR 烟雾 */
            if (getPointTypeMixtureDetectTempertureMemory(dev_no) != 0 ||
                getPointTypeMixtureDetectSmokeMemory(dev_no) != 0)
            {
                return 1;
            }
            return 0;
        }
        else
        {
            /* CH4/CO/H2/VOC/压力 等 回路1不支持，返回0 */
            return 0;
        }

    case 2:
        /* 回路2: MBus回路设备
         * 通过设备状态寄存器查询，配合 sensor_type
         * 返回设备状态值(0/1/2/8等) */
        if (dev_no > MBUS_CONTROL_MAX_DEVICES)
        {
            return 0;  /* 设备号超出范围 */
        }
        return MBusCtrl_GetDeviceState(dev_no);

    case 3:
        /* 回路3: RS485探测器
         * 支持全7种传感器类型 */
        if (dev_no > RS485_DETECT_MAX_DEVICES)
        {
            return 0;  /* 设备号超出范围 */
        }

        if (sensor_type == SENSOR_ANY)
        {
            /* V7: 与显示盘/分区报警同口径 —— 逐通道用 RS485Detect_IsAlarmState 判定。
             * 原来取"所有通道最大原始状态值", 会被 VOC/CH4 等辅助通道的 4/5/6 编码污染,
             * 导致温度/烟雾通道明明报警, 联动条件却判不成立。 */
            type = RS485Detect_GetType(dev_no);
            for (i = 0; i < (uint8_t)RS485_SENSOR_COUNT; i++)
            {
                if (RS485Detect_IsAlarmState(type, i, RS485Detect_GetSensorState(dev_no, i)) != 0U)
                {
                    return 1U;  /* 任一通道报警即成立 */
                }
            }
            /* 无报警时保留故障上报(8), 供 LV_FAULT 条件使用 */
            for (i = 0; i < (uint8_t)RS485_SENSOR_COUNT; i++)
            {
                if (RS485Detect_GetSensorState(dev_no, i) == 8U)
                {
                    return 8U;
                }
            }
            return 0U;
        }

        /* SensorType -> RS485SensorIndex 映射 */
        switch (sensor_type)
        {
        case SENSOR_TEMPERATURE:
            sensor_idx = RS485_SENSOR_TEMPERATURE;  /* 0 */
            break;
        case SENSOR_SMOKE:
            sensor_idx = RS485_SENSOR_SMOKE;        /* 1 */
            break;
        case SENSOR_CARBON:
            sensor_idx = RS485_SENSOR_CO;           /* 2 */
            break;
        case SENSOR_HYDROGEN:
            sensor_idx = RS485_SENSOR_H2;           /* 3 */
            break;
        case SENSOR_VOC:
            sensor_idx = RS485_SENSOR_VOC;          /* 4 */
            break;
        case SENSOR_METHANE:
            sensor_idx = RS485_SENSOR_CH4;          /* 5 */
            break;
        case SENSOR_PRESSURE:
            sensor_idx = RS485_SENSOR_PRESSURE;     /* 6 */
            break;
        default:
            /* 未识别的传感器类型: 返回0（不报警） */
            return 0;
        }
        return RS485Detect_GetSensorState(dev_no, sensor_idx);

    default:
        /* 未知探测回路: 超出范围，返回0（不报警） */
        return 0;
    }
}

/*--------------------------------------------------------------
 * 函数名称：LogicDev_QueryCond
 * 功能说明：查询某条件是否满足。（条件使用5位数字: loop_no(探测回路) + dev_no(设备号)）
 *
 * 实现要点：
 * 1. 手动报警SENSOR_HAND_REPORT: 调用getHandPaperState()
 * 2. 电源SENSOR_POWER: 查询zhu_state/bei_state
 * 3. 通用传感器查询
 *    - 若dev_no == 0xFF通配扫描: 只对在线设备查询各设备报警状态
 *    - 若dev_no为具体值: 对回路设备查询报警状态，若匹配报警级别
 *    - 若报警LV_OFFLINE: 设备离线返回1
 *    - 回路1温度/烟雾/ANY的getter返回0/1值（非报警值）alarm_level统一用LV_ANY匹配
 *
 * 参数说明：cond - 条件指针（loop_no, dev_no, sensor_type, alarm_level）。
 * 返回值：   1=条件满足, 0=条件不满足
 *--------------------------------------------------------------*/

/*--------------------------------------------------------------
 * XR5000_COND_LEAF_LATCH_20261112
 * 条件级锁存: 每个"回路+设备+传感器类型"独立记忆。
 * 只要某条件成立过一次(哪怕只持续 1 秒), 之后即使设备恢复也继续视为成立,
 * 直到分区停止/分区复位/系统复位。
 * 作用: A & B 两个条件不要求同一时刻同时报警, 先后各报一次即可成立。
 *--------------------------------------------------------------*/
#define LOGIC_LEAF_LATCH_MAX  16U

typedef struct
{
    uint8_t  used;
    uint8_t  loop_no;
    uint16_t dev_no;
    uint16_t dev_no_end;   /* 区间条件按整段锁存(单点==dev_no) */
    uint8_t  sensor_type;
} LogicLeafLatch_t;

static LogicLeafLatch_t s_leaf_latch[LOGIC_LEAF_LATCH_MAX];

static void leaf_latch_set(const Cond_t *c)
{
    uint8_t i;

    for (i = 0U; i < LOGIC_LEAF_LATCH_MAX; i++)
    {
        if ((s_leaf_latch[i].used != 0U) &&
            (s_leaf_latch[i].loop_no == c->loop_no) &&
            (s_leaf_latch[i].dev_no == c->dev_no) &&
            (s_leaf_latch[i].dev_no_end == c->dev_no_end) &&
            (s_leaf_latch[i].sensor_type == c->sensor_type))
        {
            return;
        }
    }

    for (i = 0U; i < LOGIC_LEAF_LATCH_MAX; i++)
    {
        if (s_leaf_latch[i].used == 0U)
        {
            s_leaf_latch[i].used        = 1U;
            s_leaf_latch[i].loop_no     = c->loop_no;
            s_leaf_latch[i].dev_no      = c->dev_no;
            s_leaf_latch[i].dev_no_end  = c->dev_no_end;
            s_leaf_latch[i].sensor_type = c->sensor_type;
            return;
        }
    }
}

static uint8_t leaf_latch_get(const Cond_t *c)
{
    uint8_t i;

    for (i = 0U; i < LOGIC_LEAF_LATCH_MAX; i++)
    {
        if ((s_leaf_latch[i].used != 0U) &&
            (s_leaf_latch[i].loop_no == c->loop_no) &&
            (s_leaf_latch[i].dev_no == c->dev_no) &&
            (s_leaf_latch[i].dev_no_end == c->dev_no_end) &&
            (s_leaf_latch[i].sensor_type == c->sensor_type))
        {
            return 1U;
        }
    }
    return 0U;
}

void LogicDev_ClearLeafLatch(void)
{
    uint8_t i;
    for (i = 0U; i < LOGIC_LEAF_LATCH_MAX; i++)
    {
        s_leaf_latch[i].used = 0U;
    }
}

/*--------------------------------------------------------------
 * 函数名称：LogicDev_ClearLeafLatchByZone
 * 功能说明：V7 只清"探测器归属该分区"的条件锁存。
 *           分区复位时各管各的, 不影响另一分区已成立的条件。
 * 参数说明：zone - 分区号1..FIRE_ZONE_MAX
 *--------------------------------------------------------------*/
void LogicDev_ClearLeafLatchByZone(uint8_t zone)
{
    uint8_t i;

    if (zone < 1U)
    {
        return;
    }
    for (i = 0U; i < LOGIC_LEAF_LATCH_MAX; i++)
    {
        if (s_leaf_latch[i].used == 0U)
        {
            continue;
        }
        if (FireZone_GetDeviceZone(s_leaf_latch[i].loop_no, s_leaf_latch[i].dev_no) != zone)
        {
            continue;   /* 不属于本分区, 保留锁存 */
        }
        s_leaf_latch[i].used = 0U;
    }
}

uint8_t LogicDev_QueryCond(const Cond_t *cond)
{
    uint8_t  i;             /* 通配扫描循环变量 */
    uint8_t  state;         /* 设备当前状态值 */
    uint8_t  scan_max;      /* 通配扫描最大设备数 */
    uint16_t d;             /* 区间循环变量 */
    uint16_t d_start;       /* 区间起始设备号 */
    uint16_t d_end;         /* 区间结束设备号 */

    /* 校验输入指针 */
    if (cond == NULL)
    {
        return 0;  /* 空指针：条件不满足 */
    }

#if (LOGIC_SELF_TEST_EN != 0U)
    /* D级测试钩子1: 回路1设备1/2按时间周期相位模拟(0~25s报警/25~60s正常),
     * 绕过真实传感器getter, 用于测试规则 01001&01002=0200101 */
    if ((cond->loop_no == 1U) && ((cond->dev_no == 1U) || (cond->dev_no == 2U)))
    {
        uint32_t phase_sec = (HAL_GetTick() / 1000U) % LOGIC_SELF_TEST_PERIOD;
        return (phase_sec < LOGIC_SELF_TEST_ON_S) ? 1U : 0U;
    }
#endif
    /*--- 按传感器类型的处理 ---*/

    /* 手动报警按钮:
     *   回路2 挂的是总线手报 XR2200, 按 (loop,dev) 查该设备状态;
     *   其它情况(板载直线手报)仍读 getHandPaperState()。 */
    if (cond->sensor_type == SENSOR_HAND_REPORT)
    {
        if (cond->loop_no == 2U)
        {
            if (cond->dev_no == LOGIC_WILDCARD)
            {
                scan_max = GetLoopScanMax(2U);
                for (i = 1; i < scan_max; i++)
                {
                    if (IsDeviceOnline(2U, i) != 0U && MBusCtrl_GetDeviceState(i) != 0U)
                    {
                        return 1;
                    }
                }
                return 0;
            }
            /* V7: 与屏幕同源 —— 屏幕预警表里有该手报记录即成立 */
            if (StorageForeWarnExists(2U, cond->dev_no, (uint8_t)SENSOR_HAND_REPORT) != 0U)
            {
                leaf_latch_set(cond);
                return 1;
            }
            /* 查表未命中: 回退到实时状态 */
            return (MBusCtrl_GetDeviceState(cond->dev_no) != 0U) ? 1 : 0;
        }

        /* 板载直线手报: 返回0=未按下, 0xF0=已按下 */
        state = getHandPaperState();
        return (state != 0) ? 1 : 0;
    }

    /* 电源报警: 查询zhu_state/bei_state */
    if (cond->sensor_type == SENSOR_POWER)
    {
        /* dev_no 表示哪个电源（1或2:
         * 1 = 主电（zhu_state）
         * 2 = 备电（bei_state）
         * 0xFF 或 0 = 任何电源异常 */
        if (cond->dev_no == 1)
        {
            /* 主电: zhu_state 0=正常, 1=异常 */
            return (zhu_state != 0) ? 1 : 0;
        }
        else if (cond->dev_no == 2)
        {
            /* 备电: bei_state 0=正常, 非0=异常 */
            return (bei_state != 0) ? 1 : 0;
        }
        else
        {
            /* 任何电源异常: 取或 */
            return (zhu_state != 0 || bei_state != 0) ? 1 : 0;
        }
    }

    /*--- 通用探测器（非手动/电源）---*/

    /* 获取该回路扫描上限，同时校验回路有效性 */
    scan_max = GetLoopScanMax(cond->loop_no);
    if (scan_max == 0)
    {
        return 0;  /* 未知回路: 不执行扫描 */
    }

    /* 通过通配扫描该回路的所有探测器 */
    if (cond->dev_no == LOGIC_WILDCARD)
    {
        /* 若查LV_OFFLINE: 检查是否存在任何离线探测器 */
        if (cond->alarm_level == LV_OFFLINE)
        {
            for (i = 0; i < scan_max; i++)
            {
                if (IsDeviceOnline(cond->loop_no, i) == 0)
                {
                    return 1;  /* 找到了离线探测器 */
                }
            }
            return 0;  /* 所有探测器都在线 */
        }

        /* 报警扫描: 遍历扫描所有在线探测器 */
        for (i = 0; i < scan_max; i++)
        {
            /* V7: 离线不影响判定 */
            /* 获取探测器当前状态 */
            state = ReadSensorState(cond->loop_no, i, cond->sensor_type);

            /* 统一按报警级别匹配: 1/2/3 为报警, 8 为故障 */
            if (MatchAlarmLevel(state, cond->alarm_level))
            {
                return 1;  /* 找到匹配的报警探测器 */
            }
        }
        return 0;  /* 没有任何探测器匹配 */
    }

    /*--- 特定设备号的处理（单点与区间统一）---*/

    /* 解出区间起止: 单点 start==end, 区间 dev_no_end>dev_no */
    d_start = cond->dev_no;
    d_end   = COND_END(cond);

    /* 裁剪到回路上限, 防止区间尾部访问不存在的设备 */
    if (d_end > (uint16_t)(scan_max - 1U))
    {
        d_end = (uint16_t)(scan_max - 1U);
    }

    for (d = d_start; d <= d_end; d++)
    {
        /* 若查LV_OFFLINE: 判断该探测器是否离线 */
        if (cond->alarm_level == LV_OFFLINE)
        {
            if (IsDeviceOnline(cond->loop_no, (uint8_t)d) == 0)
            {
                return 1;
            }
            continue;
        }

        /* V7: 与屏幕报警列表同源 —— 屏幕有这条报警即成立(故障类不查报警表) */
        if (cond->alarm_level != LV_FAULT)
        {
            if (StorageFireAlarmExists(cond->loop_no, (uint16_t)d, cond->sensor_type) != 0U)
            {
                leaf_latch_set(cond);
                return 1U;
            }
            if (StorageForeWarnExists(cond->loop_no, (uint16_t)d, cond->sensor_type) != 0U)
            {
                leaf_latch_set(cond);
                return 1U;
            }
        }

        /* 查表未命中: 回退到实时状态判断 */
        state = ReadSensorState(cond->loop_no, (uint8_t)d, cond->sensor_type);

        /* 统一按报警级别匹配: 1/2/3 为报警, 8 为故障 */
        /* XR5000_COND_LEAF_LATCH_20261112: 条件成立即锁存, 之后条件消失也算成立;
         * 故障/离线类保持实时语义, 不锁存。 */
        if (MatchAlarmLevel(state, cond->alarm_level) != 0U)
        {
            leaf_latch_set(cond);
            return 1U;
        }
    }

    /* 区间内当前都未报警: 若本条件曾锁存过, 仍视为成立 */
    if ((cond->alarm_level != LV_FAULT) && (cond->alarm_level != LV_OFFLINE) &&
        (leaf_latch_get(cond) != 0U))
    {
        return 1U;
    }

    /* 诊断: 条件未命中, 每5秒最多打印一次, 便于现场核对回路/地址/类型 */
    {
        static uint32_t s_cond_miss_tick = 0U;
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - s_cond_miss_tick) >= 5000U)
        {
            s_cond_miss_tick = now;
            DebugPrintf("[COND] MISS L%u D%03u-%03u type=0x%02X lvl=0x%02X\r\n",
                        (unsigned)cond->loop_no, (unsigned)cond->dev_no,
                        (unsigned)cond->dev_no_end, (unsigned)cond->sensor_type,
                        (unsigned)cond->alarm_level);
        }
    }
    return 0U;
}

/*--------------------------------------------------------------
 * 第二部分: 设备控制
 *--------------------------------------------------------------*/

/*--------------------------------------------------------------
 * 函数名称：LogicDev_Control
 * 功能说明：对控制回路+设备号+通道号执行设备启动/停止控制动作。
 *           7位数字: loop_no(控制回路) + dev_no(设备号) + channel(通道号)
 *
 * 控制回路(只支持控制回路2, 回路1原控制继电器逻辑已删除):
 *   loop_no=2, dev_no=设备地址, channel=1-4/99:
 *     通过MBusCtrl_Request异步控制输出设备, 不直接占用UART2。
 *     channel=1-4: 为通道位掩码(DEVICE_OUTPUT_1~4)控制;
 *     channel=99:  全部通道(映射为声+光双位掩码)。
 *   loop_no=1/3: 不支持控制, 直接失败返回
 *
 * 参数说明：loop_no - 控制回路号（只支持2）。
 *           dev_no  - 设备号（回路2设备地址1-63）。
 *           channel - 控制通道号(1-4=指定通道, 99=全部通道)
 *           action  - 1=启动/报警, 0=停止/关闭
 * 返回值：   0=控制受理成功, 1=控制失败（设备未知/不支持/参数非法）
 *--------------------------------------------------------------*/
uint8_t LogicDev_Control(uint8_t loop_no, uint8_t dev_no, uint8_t channel, uint8_t action)
{
    MBusCtrlRequest request;
    uint32_t mask;

    /* 控制动作只支持控制回路2(回路1原控制继电器逻辑已删除, 回路3无控制能力) */
    if (loop_no != 2U)
    {
        DebugPrintf("[LOGIC-CTRL] loop %d not controllable\r\n", loop_no);
        return 1U;
    }

    /* 通道号转换为位掩码: 1-4=指定通道, 99=全部通道
     * 说明: 当前全部回路唯一支持输出控制的设备为声光报警器(XR-SGBJQ),
     * 声音=DEVICE_OUTPUT_1(线圈0x0018), 灯光=DEVICE_OUTPUT_2(线圈0x0021)。
     * 99=全部通道, 映射为声+光双位掩码; 通道3/4无对应输出, 建帧时被过滤 */
    if (channel == 99U)
    {
        mask = DEVICE_OUTPUT_1 | DEVICE_OUTPUT_2;
    }
    else if ((channel >= 1U) && (channel <= 4U))
    {
        mask = (1UL << (channel - 1U));
    }
    else
    {
        DebugPrintf("[LOGIC-CTRL] invalid ch %d\r\n", channel);
        return 1U;
    }

    request.addr          = (uint8_t)dev_no;
    request.operation     = MBUS_OPERATION_SET_OUTPUT;
    request.target_mask   = mask;
    request.target_value  = (action != 0U) ? mask : 0U;

    {
#if (LOGIC_SELF_TEST_CTRL_BYPASS != 0U)
        /* D级测试钩子2: 绕过MBus真实控制, 直接模拟控制成功(ret=0),
         * 用于Level1无硬件自动化测试(配合条件模拟+C1联动打点) */
        DebugPrintf("[LOGIC-CTRL] SELF-TEST-BYPASS loop2 dev=%d ch=%d mask=0x%X %s -> OK\r\n",
                    dev_no, channel, (unsigned)mask, action ? "START" : "STOP");
        return 0U;
#else
        MBusCtrlResult result = MBusCtrl_Request(&request);
        DebugPrintf("[LOGIC-CTRL] loop2 dev=%d ch=%d mask=0x%X %s ret=%d\r\n",
                    dev_no, channel, (unsigned)mask, action ? "START" : "STOP", (int)result);
        /* LogicDev_Control原约定: 0=控制受理成功, 1=控制失败 */
        return (result == MBUS_CTRL_ACCEPTED) ? 0U : 1U;
#endif /* LOGIC_SELF_TEST_CTRL_BYPASS */
    }
}

/*--------------------------------------------------------------
 * 第三部分: 自动模式判断
 *--------------------------------------------------------------*/

/*--------------------------------------------------------------
 * 函数名称：LogicDev_CheckAutoMode
 * 功能说明：根据系统总闸 + 规则所属分区的手/自动状态判断是否允许执行。
 *
 * 参数说明：rule - 规则结构体指针（zone: 1=分区1, 2=分区2）。
 * 返回值：   1=允许执行动作, 0=禁止（当前为手动模式或禁止状态）
 *--------------------------------------------------------------*/
uint8_t LogicDev_CheckAutoMode(const LogicRule_t *rule)
{
    uint8_t sys_auto;   /* 系统级手/自动(全局总闸) */
    uint8_t zone_auto;  /* 规则所属分区有效手/自动(已并入系统级总闸) */

    if (rule == NULL)
    {
        return 0;
    }

    /* 需求7: 检修状态不执行联动输出; 只闭锁自动联动, 手动按键等其他功能正常 */
    if (g_maintenance_state != 0U)
    {
        return 0;
    }

    /* 系统级手/自动(全局总闸) */
    sys_auto = (getSysHandAutoState() == KEY_AUTO) ? 1U : 0U;

    /* 分区1/分区2 各自的手自动状态 */
    if (rule->zone == 1U)
    {
        zone_auto = (getPart1EffectiveHandAuto() == KEY_AUTO) ? 1U : 0U;
    }
    else if (rule->zone == 2U)
    {
        zone_auto = (getPart2EffectiveHandAuto() == KEY_AUTO) ? 1U : 0U;
    }
    else
    {
        /* V6: zone=0 为全局规则(标准编程), 只受系统总闸约束 */
        return sys_auto;
    }

    /* 需求5: 与判定 —— 系统自动 且 本分区自动 才允许自动执行;
     * 系统级拨手动时有效分区手自动已判为手动, 此处自然返回0。 */
    return ((sys_auto != 0U) && (zone_auto != 0U)) ? 1U : 0U;
}

/*--------------------------------------------------------------
 * 第四部分: 初始化注册
 *--------------------------------------------------------------*/

/*--------------------------------------------------------------
 * 函数名称：LogicDev_Register
 * 功能说明：将本模块的回调接口注入到引擎中，完成功能注册。
 *           该函数需在系统初始化阶段调用一次，完成回调注册。
 *
 * 调用顺序（main函数中调用）：
 *   1. LogicExpr_Init();      装载规则（Flash默认配置）
 *   2. LogicDev_Register();   注入回调函数 - 立即生效）
 *   3. LogicEngine_Init();    引擎初始化（加载时间状态）
 *   4. [RTOS环境启动]          引擎启动（开始执行循环）
 *--------------------------------------------------------------*/
/* A8-1: 联动动作打点实现 - 转存到黑匣子存储(异步调用, 不阻塞引擎100ms轮询) */
static void LinkageEventNotify(uint8_t loop_no, uint16_t dev_no,
                               uint8_t channel, uint8_t action)
{
    (void)loop_no;  /* 联动控制固定为回路2, 黑匣子记录仅回路号固定, 故不传递 */
    StorageEvent_LogLinkageAction((uint8_t)dev_no, channel, action);  /* [GB4717 B.1.1.1c] 联动设备启动/停止(EVT 19/29) */
}

/* A9: 手动联动启动查询回调 - 查询"外联设备启动"按键状态(由cmd_process.c的LINKAGE_START_KEY
 * 按键处理/StartupLinkageDevice()设置). 手动模式下手动联动需要此回调返回非零才执行动作.
 * 注意: 该回调只读查询标志, 标志由风机链路(BspFanStartCrtlApp)消费并清
 * 复位, 因此只能轮询, 不能在此处清除标志 */
static uint8_t LinkageManualStartQuery(void)
{
    extern uint8_t linkage_start_key_press_flag;  /* cmd_process.c 中定义的按键标志 */

    /* 需求7: 检修状态不执行联动输出, "联动启动"键也不放行引擎执行。
     * 标志本身仍留给风机链路消费, 此处只做读侧闭锁。 */
    if (g_maintenance_state != 0U)
    {
        return 0U;
    }
    return (linkage_start_key_press_flag == 1U) ? 1U : 0U;
}

void LogicDev_Register(void)
{
    /* 注册设备状态查询回调（条件表达式使用） */
    LogicExpr_SetQueryFunc(LogicDev_QueryCond);

    /* 注册设备控制回调（动作执行使用） */
    LogicEngine_SetControlFunc(LogicDev_Control);

    /* 注册自动模式查询回调（执行前判断） */
    LogicEngine_SetAutoModeFunc(LogicDev_CheckAutoMode);

    /* 注册联动动作打点回调（黑匣子记录） */
    LogicEngine_SetEventFunc(LinkageEventNotify);

    /* 注册手动启动查询回调（手动模式执行判断） */
    LogicEngine_SetManualStartFunc(LinkageManualStartQuery);
}
