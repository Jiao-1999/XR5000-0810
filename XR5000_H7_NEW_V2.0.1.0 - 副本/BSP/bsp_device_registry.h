#ifndef __BSP_DEVICE_REGISTRY_H
#define __BSP_DEVICE_REGISTRY_H

#include <stdint.h>

/* 三条设备回路编号。产品表通过位掩码声明某种产品允许接入哪些回路。 */
#define DEVICE_REGISTRY_LOOP1  1U
#define DEVICE_REGISTRY_LOOP2  2U
#define DEVICE_REGISTRY_LOOP3  3U

#define DEVICE_REGISTRY_LOOP_MASK(loop) ((uint8_t)(1U << ((loop) - 1U)))

typedef enum
{
    /* 0x000E输入寄存器返回的内部产品码。地址不再参与设备类型判断。 */
    DEVICE_PRODUCT_UNKNOWN       = 0,
    DEVICE_PRODUCT_XR805_V20     = 1,
    DEVICE_PRODUCT_XR805_EXD     = 2,
    DEVICE_PRODUCT_XR805_EXI     = 3,
    DEVICE_PRODUCT_DLYGWG        = 4,
    DEVICE_PRODUCT_XR8001_SMOKE  = 5,
    DEVICE_PRODUCT_XR8002_TEMP   = 6,
    DEVICE_PRODUCT_XR8303        = 7,
    DEVICE_PRODUCT_XR8305        = 8,
    DEVICE_PRODUCT_XR2200        = 9,
    DEVICE_PRODUCT_SGBJQ         = 10,
    DEVICE_PRODUCT_XR1503        = 11,
    DEVICE_PRODUCT_GCM1002       = 12,
    DEVICE_PRODUCT_FIM1017       = 13,
    DEVICE_PRODUCT_FCM1011       = 14,
    DEVICE_PRODUCT_FCM1012       = 15,
    DEVICE_PRODUCT_FAN_BUTTON    = 18,
    DEVICE_PRODUCT_SPRAY_BUTTON  = 19,
    DEVICE_PRODUCT_LD7100        = 21  /* 热解粒子探测器 */
} DeviceProductCode;

typedef enum
{
    /* 各回路识别产品后使用的业务解析器类型。 */
    DEVICE_PARSER_NONE = 0,
    DEVICE_PARSER_XR805,
    DEVICE_PARSER_XR8001,
    DEVICE_PARSER_XR8002,
    DEVICE_PARSER_XR8303,
    DEVICE_PARSER_XR8305,
    DEVICE_PARSER_XR2200,
    DEVICE_PARSER_SGBJQ,
    DEVICE_PARSER_XR1503,
    DEVICE_PARSER_GCM1002,
    DEVICE_PARSER_FIM1017,
    DEVICE_PARSER_FCM1011,
    DEVICE_PARSER_FCM1012,
    DEVICE_PARSER_DLYGWG,
    DEVICE_PARSER_FAN_BUTTON,
    DEVICE_PARSER_SPRAY_BUTTON,
    DEVICE_PARSER_LD7100
} DeviceParserType;

typedef enum
{
    /* 设备识别阶段产生的运行时故障，只用于实时显示和计数，不写入Flash。 */
    DEVICE_IDENTIFY_OK = 0,
    DEVICE_IDENTIFY_NATIONAL_NO_RESPONSE,
    DEVICE_IDENTIFY_NATIONAL_UNKNOWN,
    DEVICE_IDENTIFY_PRODUCT_NO_RESPONSE,
    DEVICE_IDENTIFY_PRODUCT_UNKNOWN,
    DEVICE_IDENTIFY_CODE_MISMATCH,
    DEVICE_IDENTIFY_SENSOR_READ_FAILED,
    DEVICE_IDENTIFY_SENSOR_TYPE_UNKNOWN
} DeviceIdentifyError;

/* 设备通用能力。这里只描述“设备能做什么”，具体Modbus报文仍由所属回路驱动实现。 */
#define DEVICE_CAP_STATUS_READ       (1UL << 0) /* 支持状态读取 */
#define DEVICE_CAP_OUTPUT_CONTROL    (1UL << 1) /* 支持输出控制 */
#define DEVICE_CAP_EVENT_RECEIVE     (1UL << 2) /* 支持接收火警/故障事件 */

/* 通用输出通道位。产品驱动负责解释每一位对应的实际输出。 */
#define DEVICE_OUTPUT_1              (1UL << 0)
#define DEVICE_OUTPUT_2              (1UL << 1)
#define DEVICE_OUTPUT_3              (1UL << 2)
#define DEVICE_OUTPUT_4              (1UL << 3)

typedef enum
{
    DEVICE_CONTROL_DRIVER_NONE = 0,          /* 输入设备或尚未实现控制协议 */
    DEVICE_CONTROL_DRIVER_SGBJQ,             /* XR-SGBJQ声光报警器05功能码驱动 */
    DEVICE_CONTROL_DRIVER_FIRE_DISPLAY,      /* 火灾显示盘10功能码事件驱动 */
    DEVICE_CONTROL_DRIVER_FCM1011,            /* FCM-1011有源输出1，FC05线圈0x0000 */
    DEVICE_CONTROL_DRIVER_FCM1012             /* FCM-1012两路有源输出，FC05线圈0x0000/0x0001 */
} DeviceControlDriver;

typedef struct
{
    uint16_t product_code;         /* 0x000E内部产品码，也是本表的查找键 */
    const char *name;              /* 产品名称，主要用于调试和详情显示 */
    uint8_t loop_mask;             /* 允许接入的回路位掩码 */
    uint8_t parser_type;           /* 识别成功后采用的状态数据解析器 */
    uint8_t register_count;        /* 状态轮询读取数量；起始地址由所属回路驱动确定 */
    uint16_t national_type_code;   /* 0x000D期望值；0表示该产品暂不校验国标码 */
    uint16_t sensor_mask_allowed;  /* 0x000F允许出现的位；0表示无需读取0x000F */
    uint32_t capabilities;         /* 通用能力位，旧产品省略初始化时自动为0 */
    uint32_t supported_outputs;    /* 支持的输出通道位；非输出设备为0 */
    uint8_t control_driver;        /* DeviceControlDriver；不在产品表保存具体协议细节 */
} DeviceProductDescriptor;

/* 产品表查询及产品属性读取接口。找不到产品时返回空指针或安全默认值。 */
const DeviceProductDescriptor *DeviceRegistry_Find(uint16_t product_code); /* 按0x000E内部产品码查表，失败返回NULL */
uint8_t DeviceRegistry_IsSupportedOnLoop(uint16_t product_code, uint8_t loop); /* 判断产品是否允许接入指定回路 */
uint8_t DeviceRegistry_GetParserType(uint16_t product_code); /* 获取产品对应的业务解析器类型 */
uint8_t DeviceRegistry_GetRegisterCount(uint16_t product_code); /* 获取正常轮询读取的寄存器数量 */
const char *DeviceRegistry_GetName(uint16_t product_code); /* 获取产品名称，未知时返回"Unknown" */
uint16_t DeviceRegistry_GetNationalTypeCode(uint16_t product_code); /* 获取0x000D期望值，0表示暂不校验 */
uint8_t DeviceRegistry_RequiresSensorMask(uint16_t product_code); /* 判断是否需要读取0x000F */
uint8_t DeviceRegistry_IsSensorMaskValid(uint16_t product_code, uint16_t sensor_mask); /* 校验0x000F传感器位是否合法 */
uint8_t DeviceRegistry_IsNationalTypeKnown(uint16_t national_type_code); /* 判断国标设备类型码是否已登记 */
uint8_t DeviceRegistry_IsNationalProductMatch(uint16_t national_type_code, uint16_t product_code); /* 检查国标码与内部产品码是否匹配 */
uint32_t DeviceRegistry_GetCapabilities(uint16_t product_code); /* 获取设备通用能力位 */
uint32_t DeviceRegistry_GetSupportedOutputs(uint16_t product_code); /* 获取设备支持的输出通道位 */
uint8_t DeviceRegistry_GetControlDriver(uint16_t product_code); /* 获取设备控制驱动编号 */
const char *DeviceRegistry_GetNameByNationalCode(uint16_t national_type_code); /* 按0x000D国标设备类型码返回中文显示名，未知返回"未知设备" */

/* 按“回路+设备地址”保存、查询和枚举当前识别故障。 */
void DeviceRegistry_SetIdentifyError(uint8_t loop, uint8_t address, DeviceIdentifyError error); /* 设置识别故障，传入OK清除 */
DeviceIdentifyError DeviceRegistry_GetIdentifyError(uint8_t loop, uint8_t address); /* 获取指定设备的识别故障 */
uint8_t DeviceRegistry_GetIdentifyErrorAt(uint16_t index, uint8_t *loop, uint8_t *address,
                                          DeviceIdentifyError *error); /* 按显示顺序取得故障位置和原因 */
const char *DeviceRegistry_GetIdentifyErrorText(DeviceIdentifyError error); /* 获取供HMI显示的GBK故障文字 */

/* 兼容旧调用名称：这里的ProductUnknown现表示任意一种设备识别故障。 */
void DeviceRegistry_SetProductUnknown(uint8_t loop, uint8_t address, uint8_t state); /* 兼容设置接口，state为0时清除 */
uint8_t DeviceRegistry_IsProductUnknown(uint8_t loop, uint8_t address); /* 兼容查询接口：是否存在识别故障 */
uint16_t DeviceRegistry_GetProductUnknownCount(void); /* 统计三个回路的识别故障总数 */
uint8_t DeviceRegistry_GetProductUnknownCountByLoop(uint8_t loop); /* 统计指定回路的识别故障数 */
uint8_t DeviceRegistry_GetProductUnknownAt(uint16_t index, uint8_t *loop, uint8_t *address); /* 按顺序取得故障回路和地址 */

#endif
