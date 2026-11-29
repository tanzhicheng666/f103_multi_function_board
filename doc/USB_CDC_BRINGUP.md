# STM32F103 USB CDC 从零移植与联调指南

> 目标：把 ST 官方 USB Device Library 接到 STM32F103 的 USB FS 上，做成
> Windows 能识别的虚拟串口（CDC ACM），并完成回环验证。
>
> 适用：STM32F103C8T6 + Keil MDK（ARMCC 5）+ STM32F1 HAL +
> ST USB Device Library v2.x（2015 版，基于 HAL PCD）。
>
> 本文按本项目实际完成过程整理，照着做可以从空工程走到
> “设备管理器出现 COMx、串口助手能收发”。
>
> 代码结构更新（2026-11-29）：原 `usbd_conf.c` 的低层适配已合并进
> `bsp/bsp_usb.c`，CDC/HID 的初始化也在那里；`app_bridge.c` 改名为
> `app_usbtouart.c`。本文中写 `usbd_conf.c` 的步骤，对应现在的
> `bsp/bsp_usb.c`，其余概念不变。

## 快速路径（先看这里）

如果不想通读全文，按这 10 步做：

1. 打开 `HAL_PCD_MODULE_ENABLED`，加入
   `stm32f1xx_hal_pcd.c`、`stm32f1xx_hal_pcd_ex.c`、
   `stm32f1xx_ll_usb.c`
2. 加入 USB Core 5 个 `.c` + `usbd_cdc.c` + `usbd_cdc_if.c`，
   加好两个 Include 路径
3. 把堆改到 `0x600`（CDC 类结构体约 540 字节）
4. 实现 `usbd_conf.c`：15 个 `USBD_LL_*`、11 个 HAL 回调、
   PMA 地址 0x40/0x80/0xC0/0x100/0x110
5. 写 `usbd_desc.c/h`：F103 UID、VID/PID、非空字符串
6. **给 CDC 配置描述符加 8 字节 IAD，尺寸改 75**
7. 实现 `usbd_cdc_if.c`：`USBD_CDC_SetRxBuffer`、
   `USBD_CDC_ReceivePacket`、RX/TX 环形缓冲、`CDC_Flush`
8. 加 MSP（PA11/PA12、USB 时钟、NVIC）和
   `USB_LP_CAN1_RX0_IRQHandler`
9. 确认 USB 时钟 48MHz，`main` 里按
   `USBD_Init -> RegisterClass -> RegisterInterface -> Start`
   初始化
10. 编译、烧录、插拔；设备管理器出现
    `USB 串行设备 (COMx)`，无感叹号

每一步的细节和坑见下文对应章节。

---

## 目录

1. [最终效果](#1-最终效果)
2. [先搞清楚这套库是什么](#2-先搞清楚这套库是什么)
3. [文件取舍与目录整理](#3-文件取舍与目录整理)
4. [MDK 工程配置](#4-mdk-工程配置)
5. [usbd_conf.h：协议栈配置](#5-usbd_confh协议栈配置)
6. [usbd_conf.c：底层适配层](#6-usbd_confc底层适配层)
7. [MSP：GPIO、时钟、NVIC](#7-mspgpio-时钟nvvic)
8. [中断入口](#8-中断入口)
9. [USB 48 MHz 时钟](#9-usb-48-mhz-时钟)
10. [usbd_desc.h/c：设备描述符](#10-usbd_deschc设备描述符)
11. [CDC 描述符的 IAD（Windows 关键）](#11-cdc-描述符的-iadwindows-关键)
12. [usbd_cdc_if.h/c：CDC 接口层](#12-usbd_cdc_ifhc-cdc-接口层)
13. [main.c 集成](#13-mainc-集成)
14. [编译、烧录、验证](#14-编译烧录验证)
15. [Windows 端排查手册](#15-windows-端排查手册)
16. [完整检查清单](#16-完整检查清单)
17. [FAQ](#17-faq)
18. [附录 A：关键代码片段](#附录-a关键代码片段)
19. [附录 B：以后做 CDC + HID 的规划](#附录-b以后做-cdc--hid-的规划)

---

## 1. 最终效果

移植完成后，Windows 设备管理器应当是这样：

```text
端口 (COM 和 LPT)
    USB 串行设备 (COMx)                  <- 无感叹号

通用串行总线设备
    USB Composite Device                <- 父设备，正常
```

不应出现：

```text
其他设备
    F103 Multi Function Board           <- 数据接口 MI_01，Code 28
```

正常状态下：

- 硬件 ID：`USB\VID_0483&PID_5740`
- 打开任意 COM 口工具，波特率随便填（CDC 的波特率是名义值）
- 发什么回什么（本项目的回环固件）
- 插拔、复位后能重新枚举

---

## 2. 先搞清楚这套库是什么

### 2.1 它不是“USB 协议文档”，是 ST 的 USB Device Library

本项目使用的是 ST 官方 **STM32 USB Device Library v2.x**（2015 年版，
SLA0044 许可），来自 STM32CubeF1 的：

```text
Middlewares/ST/STM32_USB_Device_Library/
    Class/
        CDC/
        HID/
    Core/
```

它的特点是：

- 只包含 **Class + Core**，不包含底层 USB 驱动
- 底层依赖 HAL 的 PCD 驱动：
  - `sdk/Src/stm32f1xx_hal_pcd.c`
  - `sdk/Src/stm32f1xx_hal_pcd_ex.c`
  - `sdk/Src/stm32f1xx_ll_usb.c`
- 不带 Composite 类；CDC + HID 同时用需要自己写组合类

### 2.2 软件层次

```text
main.c
  └─ usbd_cdc_if.c          你的 CDC 接口层（收发缓冲、控制请求）
       └─ usbd_cdc.c        ST 的 CDC 类（描述符、端点、类请求）
            └─ usbd_core.c  ST 的 USB 协议栈（标准请求、状态机）
                 └─ usbd_conf.c        你写的 LL 适配层
                      └─ HAL PCD 驱动（stm32f1xx_hal_pcd.c / hal_pcd_ex.c）
                           └─ LL USB（stm32f1xx_ll_usb.c）
                                └─ USB FS 外设 -> PA11/PA12 -> PC
```

### 2.3 CDC 的数据流

```text
PC 发数据:
  USB OUT 64B -> CDC 类 DataOut -> CDC_Receive(中断)
  -> 你的 RX 环形缓冲 -> 主循环 CDC_Read -> 业务处理

MCU 发数据:
  业务 CDC_Write -> TX 环形缓冲 -> 主循环 CDC_Flush
  -> 64B 暂存 -> USBD_CDC_TransmitPacket -> USB IN -> PC
```

### 2.4 CDC 是“虚拟串口”，不是物理 UART

- PC 端看到 COM 口，是因为 Windows 的 `usbser.sys` 驱动
- 数据实际走 USB 批量端点，没有波特率概念
- 串口助手设置的波特率只是通过 `SET_LINE_CODING` 发给设备
- 设备可以保存、忽略或使用它；本项目只是保存，不参与传输
- 只有把 CDC 桥接到真实 USART 时，波特率才需要严格匹配

---

## 3. 文件取舍与目录整理

把库整理成下面这种扁平结构（本项目最终结构）：

```text
usb/
├── Core/
│   ├── Inc/
│   │   ├── usbd_conf.h              <- 由模板复制并修改
│   │   ├── usbd_core.h              <- 保留，不改
│   │   ├── usbd_ctlreq.h            <- 保留，不改
│   │   ├── usbd_def.h               <- 保留，一般不改
│   │   ├── usbd_desc.h              <- 由模板复制并修改
│   │   └── usbd_ioreq.h             <- 保留，不改
│   └── Src/
│       ├── usbd_conf.c              <- 由模板复制并实现
│       ├── usbd_core.c              <- 保留，不改
│       ├── usbd_ctlreq.c            <- 保留，不改
│       ├── usbd_desc.c              <- 由模板复制并修改
│       └── usbd_ioreq.c             <- 保留，不改
└── Class/
    └── CDC/
        ├── Inc/
        │   ├── usbd_cdc.h           <- 保留，需改 IAD 尺寸
        │   └── usbd_cdc_if.h        <- 由模板复制并修改
        └── Src/
            ├── usbd_cdc.c           <- 保留，需加 IAD
            └── usbd_cdc_if.c        <- 由模板复制并实现
```

### 3.1 必须保留的文件

| 文件 | 作用 |
| --- | --- |
| `usbd_core.c/h` | USB 状态机、标准请求分发 |
| `usbd_ctlreq.c/h` | 标准请求处理、字符串转换 |
| `usbd_ioreq.c/h` | 控制传输 IO |
| `usbd_def.h` | 协议常量、句柄结构 |
| `usbd_cdc.c/h` | CDC 类 |
| `usbd_hid.c/h` | 以后做 HID 用，先保留 |

### 3.2 复制后可以删除的模板

| 模板 | 复制成 |
| --- | --- |
| `usbd_conf_template.c/h` | `usbd_conf.c/h` |
| `usbd_desc_template.c/h` | `usbd_desc.c/h` |
| `usbd_cdc_if_template.c/h` | `usbd_cdc_if.c/h` |

复制完成、内容改好后，模板文件本身不参与编译，可以删除。**不要**把
`*_template.*` 加进 MDK 工程，否则会出现重复符号。

### 3.3 CDC-only 时 HID 怎么办

如果当前只做 CDC：

- `usb/Class/HID/` 保留在磁盘上
- **不要把 HID 的 `.c` 加进工程**
- 不需要删除，以后做 HID 或复合设备时直接拿来用

---

## 4. MDK 工程配置

### 4.1 打开 HAL PCD 模块

编辑 `cmsis/device/stm32f1xx_hal_conf.h`，在模块开关区域加入：

```c
#define HAL_PCD_MODULE_ENABLED
```

注意不是注释掉的那一行，要真正打开。

### 4.2 加入底层驱动源文件

在 MDK 的 `sdk` 组里加入：

```text
sdk/Src/stm32f1xx_hal_pcd.c         HAL PCD 主驱动
sdk/Src/stm32f1xx_hal_pcd_ex.c      PMA 配置、连接状态
sdk/Src/stm32f1xx_ll_usb.c          USB_DevInit 等 LL 函数
```

缺任何一个都会在链接时报未定义：

| 缺失文件 | 典型报错 |
| --- | --- |
| `stm32f1xx_ll_usb.c` | `USB_DevInit`、`USB_EPStartXfer` 未定义 |
| `stm32f1xx_hal_pcd_ex.c` | `HAL_PCDEx_PMAConfig` 未定义 |
| `stm32f1xx_hal_pcd.c` | `HAL_PCD_Init` 等未定义 |

### 4.3 加入 USB 协议栈源文件

新增 `usb_core` 组：

```text
usb/Core/Src/usbd_conf.c
usb/Core/Src/usbd_core.c
usb/Core/Src/usbd_ctlreq.c
usb/Core/Src/usbd_desc.c
usb/Core/Src/usbd_ioreq.c
```

新增 `usb_cdc` 组：

```text
usb/Class/CDC/Src/usbd_cdc.c
usb/Class/CDC/Src/usbd_cdc_if.c
```

### 4.4 头文件路径

在工程的 Include Paths 中加入：

```text
..\usb\Core\Inc
..\usb\Class\CDC\Inc
```

### 4.5 宏定义

保持：

```text
USE_HAL_DRIVER,STM32F103xB
```

---

## 5. usbd_conf.h：协议栈配置

文件：`usb/Core/Inc/usbd_conf.h`

关键配置：

```c
#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USBD_MAX_NUM_INTERFACES               2U
#define USBD_MAX_NUM_CONFIGURATION            1U
#define USBD_MAX_STR_DESC_SIZ                 0x100U
#define USBD_SUPPORT_USER_STRING_DESC         0U
#define USBD_SELF_POWERED                     0U
#define USBD_DEBUG_LEVEL                      0U

#define USBD_malloc               malloc
#define USBD_free                 free
#define USBD_memset               memset
#define USBD_memcpy               memcpy
```

说明：

- `USBD_MAX_NUM_INTERFACES = 2`：CDC 占用 interface 0（通信）和
  interface 1（数据）。库里的判断是 `<=`，填 1 也能跑，但填 2 才是正确值。
- `USBD_SELF_POWERED`：只靠 USB 供电填 0，有外部电源填 1。它不影响枚举。
- `USBD_DEBUG_LEVEL = 0`：否则会启用 `printf` 调试宏，ISR 里可能卡住。
- CDC 类在 `USBD_CDC_Init()` 中会 `USBD_malloc(sizeof(USBD_CDC_HandleTypeDef))`，
  这个结构体大约 **540 字节**。

### 5.1 堆大小（必须检查）

MDK 启动文件 `startup_stm32f103xb.s`：

```asm
Heap_Size   EQU     0x600
```

默认的 `0x200`（512 字节）不够 540 字节，`malloc` 会返回 NULL，
表现为 SET_CONFIGURATION 失败、COM 口无法启动或 Code 10。

如果不想用堆，也可以在 `usbd_conf.c` 里做一个静态池：

```c
static uint32_t usbd_pool[192];   /* 768 bytes, 4-byte aligned */

void *USBD_Malloc(uint32_t size) { return usbd_pool; }
void USBD_Free(void *p)          { (void)p; }
```

然后在 `usbd_conf.h` 里：

```c
#define USBD_malloc   USBD_Malloc
#define USBD_free     USBD_Free
```

注意：静态池只适合“同一时刻只有一个类实例”的场景；CDC 用足够了。

### 5.2 CDC / HID 宏切换

`usbd_conf.h` 里保留了两个类选择宏：

```c
#define USB_USE_CDC   0
#define USB_USE_HID   1

#if ((USB_USE_CDC + USB_USE_HID) != 1)
#error "Enable exactly one USB class: USB_USE_CDC or USB_USE_HID"
#endif
```

同一时刻只能有一个为 1。CDC 和 HID 的代码都保留，切换只改这两个宏：

- `USBD_MAX_NUM_INTERFACES`（CDC 2 / HID 1）
- `usbd_conf.c` 的 PMA 分配
- `usbd_desc.c` 的 PID、产品/配置/接口字符串
- `main.c` 的初始化分支和主循环任务

切回 CDC 时把 `USB_USE_CDC` 改 1、`USB_USE_HID` 改 0，重新编译即可。

---

## 6. usbd_conf.c：底层适配层

文件：`usb/Core/Src/usbd_conf.c`

这是整个移植的核心。它要做两件事：

1. 把 `USBD_LL_*` 映射到 HAL PCD
2. 把 HAL PCD 的弱回调转发给 USB 协议栈

### 6.1 全局变量

```c
PCD_HandleTypeDef hpcd_USB_FS;
```

### 6.2 USBD_LL_* 映射表

| USB 协议栈函数 | 映射到 HAL |
| --- | --- |
| `USBD_LL_Init` | 填 `hpcd` → `HAL_PCD_Init` → PMA 配置 |
| `USBD_LL_DeInit` | `HAL_PCD_DeInit` |
| `USBD_LL_Start` | `HAL_PCD_Start` |
| `USBD_LL_Stop` | `HAL_PCD_Stop` |
| `USBD_LL_OpenEP` | `HAL_PCD_EP_Open` |
| `USBD_LL_CloseEP` | `HAL_PCD_EP_Close` |
| `USBD_LL_FlushEP` | `HAL_PCD_EP_Flush` |
| `USBD_LL_StallEP` | `HAL_PCD_EP_SetStall` |
| `USBD_LL_ClearStallEP` | `HAL_PCD_EP_ClrStall` |
| `USBD_LL_IsStallEP` | 读 `IN_ep[x].is_stall` / `OUT_ep[x].is_stall` |
| `USBD_LL_SetUSBAddress` | `HAL_PCD_SetAddress` |
| `USBD_LL_Transmit` | `HAL_PCD_EP_Transmit` |
| `USBD_LL_PrepareReceive` | `HAL_PCD_EP_Receive` |
| `USBD_LL_GetRxDataSize` | `HAL_PCD_EP_GetRxCount` |
| `USBD_LL_Delay` | `HAL_Delay` |

**不要重复实现**这些函数，它们已经在 `usbd_core.c` 里：

```text
USBD_LL_SetSpeed
USBD_LL_Reset
USBD_LL_Suspend
USBD_LL_Resume
USBD_LL_SOF
USBD_LL_IsoINIncomplete
USBD_LL_IsoOUTIncomplete
USBD_LL_DevConnected
USBD_LL_DevDisconnected
```

### 6.3 PMA 分配（F1 特有，必须做）

STM32F1 的 USB 没有 FIFO 大小寄存器，每个端点的缓冲区必须手工放进
PMA（512 字节 packet memory）。CDC 使用 EP0、EP1、EP2，采用 ST 官方
CDC 例程的地址：

| PMA 地址 | 端点 | 大小 |
| --- | --- | --- |
| `0x00 - 0x3F` | BTABLE | 8 个端点 × 8 字节 |
| `0x40` | EP0 OUT | 64 字节 |
| `0x80` | EP0 IN | 64 字节 |
| `0xC0` | EP1 IN（CDC 数据 IN） | 64 字节 |
| `0x100` | EP2 IN（CDC 命令） | 8 字节 |
| `0x110` | EP1 OUT（CDC 数据 OUT） | 64 字节 |

对应 CDC 端点宏：

```text
CDC_IN_EP  = 0x81   -> 0xC0
CDC_OUT_EP = 0x01   -> 0x110
CDC_CMD_EP = 0x82   -> 0x100
```

初始化顺序：

1. 填 `hpcd_USB_FS.Instance = USB`
2. 填 `Init` 参数
3. 建立 `hpcd.pData = pdev` / `pdev->pData = &hpcd` 双向链接
4. `HAL_PCD_Init()`（内部会调用 `HAL_PCD_MspInit`）
5. 调用 `HAL_PCDEx_PMAConfig()` 配置上面 5 个地址

**顺序不能反**：PMA 配置必须在 `HAL_PCD_Init` 之后、`HAL_PCD_Start`
之前。

### 6.4 HAL PCD 回调

`USE_HAL_PCD_REGISTER_CALLBACKS` 为 0 时，直接实现这些弱函数：

```c
HAL_PCD_SetupStageCallback
HAL_PCD_DataOutStageCallback
HAL_PCD_DataInStageCallback
HAL_PCD_SOFCallback
HAL_PCD_ResetCallback
HAL_PCD_SuspendCallback
HAL_PCD_ResumeCallback
HAL_PCD_ISOOUTIncompleteCallback
HAL_PCD_ISOINIncompleteCallback
HAL_PCD_ConnectCallback
HAL_PCD_DisconnectCallback
```

其中最关键的是：

```c
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetupStage((USBD_HandleTypeDef *)hpcd->pData,
                       (uint8_t *)hpcd->Setup);
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_DataOutStage((USBD_HandleTypeDef *)hpcd->pData, epnum,
                         hpcd->OUT_ep[epnum].xfer_buff);
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_DataInStage((USBD_HandleTypeDef *)hpcd->pData, epnum,
                        hpcd->IN_ep[epnum].xfer_buff);
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetSpeed((USBD_HandleTypeDef *)hpcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset((USBD_HandleTypeDef *)hpcd->pData);
}
```

其余回调按同样方式转调 `USBD_LL_Suspend/Resume/SOF/...` 即可。

### 6.5 状态转换

HAL 的返回值需要转成 USB 协议栈状态：

```c
static USBD_StatusTypeDef usbd_ll_status(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)   return USBD_OK;
    if (status == HAL_BUSY) return USBD_BUSY;
    return USBD_FAIL;
}
```

---

## 7. MSP：GPIO、时钟、NVIC

文件：`cmsis/device/stm32f1xx_hal_msp.c`

`HAL_PCD_Init()` 会自动调用 `HAL_PCD_MspInit()`，所以不要手动调用它。

```c
void HAL_PCD_MspInit(PCD_HandleTypeDef *hpcd)
{
    GPIO_InitTypeDef gpio = {0};
    (void)hpcd;

    __HAL_RCC_USB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin   = GPIO_PIN_11 | GPIO_PIN_12;   /* PA11=DM, PA12=DP */
    gpio.Mode  = GPIO_MODE_AF_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
}
```

说明：

- F103 的 USB 引脚固定为 PA11/PA12，不能改
- `GPIO_MODE_AF_INPUT` 在 F1 HAL 里等同于输入模式
- USB 中断和 CAN1 RX0 共用同一个向量
- 优先级 7 是 ST 官方例程的值；本项目里 TIM4 是 2、USART1 是 15，
  USB 放在中间比较合适

`HAL_PCD_MspDeInit` 做反向操作：

```c
void HAL_PCD_MspDeInit(PCD_HandleTypeDef *hpcd)
{
    (void)hpcd;
    __HAL_RCC_USB_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
}
```

---

## 8. 中断入口

文件：`cmsis/device/stm32f1xx_it.c`

```c
extern PCD_HandleTypeDef hpcd_USB_FS;

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_FS);
}
```

缺这个函数时，USB 第一个中断就会跳到 `Default_Handler` 死循环。

---

## 9. USB 48 MHz 时钟

STM32F103 的 USB FS 必须有时钟 **48 MHz ±0.25%**。

本项目的时钟配置：

```text
HSE 8 MHz
  -> PLL x9 = 72 MHz (SYSCLK/HCLK)
  -> PCLK1 = 36 MHz
  -> PCLK2 = 72 MHz
  -> USB clock = PLL / 1.5 = 48 MHz
```

F1 的 `RCC_CFGR.USBPRE` 复位值为 0，即 `PLL / 1.5`。
`HAL_RCC_ClockConfig()` 使用 `MODIFY_REG` 只改分频位，不会动 USBPRE，
所以默认就是 48 MHz。

为了显式、避免以后改时钟踩坑，建议在 `bsp_sysclock_init()` 末尾加：

```c
RCC_PeriphCLKInitTypeDef pclk = {0};

pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
pclk.UsbClockSelection    = RCC_USBCLKSOURCE_PLL_DIV1_5;
if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK)
{
    while (1);
}
```

以后如果改 PLL 倍频，必须重新计算 USB 分频，保证仍然是 48 MHz。

---

## 10. usbd_desc.h/c：设备描述符

文件：`usb/Core/Inc/usbd_desc.h`、`usb/Core/Src/usbd_desc.c`

### 10.1 必须修改的地方

1. 头文件保护改成自己的，例如 `__USBD_DESC_H`
2. 导出符号改成自己的，例如：

```c
extern USBD_DescriptorsTypeDef USBD_Desc;
```

3. F103 的 96 位 UID 地址（模板里是 F4 的地址）：

```c
#define DEVICE_ID1   (0x1FFFF7E8)
#define DEVICE_ID2   (0x1FFFF7EC)
#define DEVICE_ID3   (0x1FFFF7F0)
```

4. VID/PID 和字符串：

```c
#define USBD_VID                      0x0483  /* STMicroelectronics */
#define USBD_PID                      0x5740  /* Virtual COM Port */
#define USBD_LANGID_STRING            0x0409  /* English (US) */
#define USBD_MANUFACTURER_STRING      "Tim"
#define USBD_PRODUCT_HS_STRING        "F103 Multi Function Board"
#define USBD_PRODUCT_FS_STRING        "F103 Multi Function Board"
#define USBD_CONFIGURATION_HS_STRING  "CDC Config"
#define USBD_INTERFACE_HS_STRING      "CDC Interface"
#define USBD_CONFIGURATION_FS_STRING  "CDC Config"
#define USBD_INTERFACE_FS_STRING      "CDC Interface"
```

注意：

- 字符串必须非空。Windows 对空字符串的 CDC 设备可能报 Code 10。
- F103 只会用到 FS 字符串，HS 字符串不会用到，但要保留合法值。
- 序列号字符串使用 UID 自动生成，不要手动写死。

### 10.2 描述符表

```c
USBD_DescriptorsTypeDef USBD_Desc =
{
    USBD_Class_DeviceDescriptor,
    USBD_Class_LangIDStrDescriptor,
    USBD_Class_ManufacturerStrDescriptor,
    USBD_Class_ProductStrDescriptor,
    USBD_Class_SerialStrDescriptor,
    USBD_Class_ConfigStrDescriptor,
    USBD_Class_InterfaceStrDescriptor,
};
```

函数名可以保留模板的 `USBD_Class_*`，也可以改成 `USBD_CDC_*`，
只要表里的指针和定义一致即可。

### 10.3 设备描述符要点

```c
0x12,                       /* bLength */
USB_DESC_TYPE_DEVICE,       /* bDescriptorType */
0x00, 0x02,                 /* bcdUSB = 2.00 */
0x00,                       /* bDeviceClass */
0x00,                       /* bDeviceSubClass */
0x00,                       /* bDeviceProtocol */
USB_MAX_EP0_SIZE,           /* bMaxPacketSize0 = 64 */
LOBYTE(USBD_VID), HIBYTE(USBD_VID),
LOBYTE(USBD_PID), HIBYTE(USBD_PID),
0x00, 0x02,                 /* bcdDevice */
1, 2, 3,                    /* iManufacturer/iProduct/iSerialNumber */
1                           /* bNumConfigurations */
```

单体 CDC 设备保持 `bDeviceClass = 0x00` 即可。

---

## 11. CDC 描述符的 IAD（Windows 关键）

这是本项目实际踩到的最大坑。

### 11.1 问题现象

- 设备管理器“端口”里出现 `USB 串行设备 (COMx)`，但带感叹号
- 属性里是 **Code 10**，NTSTATUS `0xC000000E`
- “其他设备”里还多出一个数据接口（`MI_01`，Code 28）

### 11.2 原因

ST 这套 CDC 描述符默认**没有 IAD（Interface Association Descriptor）**。
Windows 的 `usbccgp.sys` 把 CDC 的控制接口（interface 0）和数据接口
（interface 1）当成两个独立功能：

```text
MI_00  控制接口  Class 02/02/01  -> usbser.sys 启动失败
MI_01  数据接口  Class 0A/00/00  -> 无驱动
```

`usbser.sys` 启动时打不开数据接口，返回 `STATUS_NO_SUCH_DEVICE`。

### 11.3 解决：给 CDC 加 8 字节 IAD

在 `usb/Class/CDC/Src/usbd_cdc.c` 的配置描述符里，紧跟在
Configuration Descriptor（9 字节）之后、第一个 Interface
Descriptor 之前，加入：

```c
/* Interface Association Descriptor */
0x08,   /* bLength */
0x0B,   /* bDescriptorType: INTERFACE ASSOCIATION */
0x00,   /* bFirstInterface: control interface */
0x02,   /* bInterfaceCount: control + data */
0x02,   /* bFunctionClass: Communication Interface Class */
0x02,   /* bFunctionSubClass: Abstract Control Model */
0x01,   /* bFunctionProtocol: Common AT commands */
0x00,   /* iFunction */
```

同时：

- `usb/Class/CDC/Inc/usbd_cdc.h`：

```c
#define USB_CDC_CONFIG_DESC_SIZ   75U   /* 67 + 8 */
```

- `usbd_cdc.c` 里的三个配置描述符都要加：
  - `USBD_CDC_CfgHSDesc`
  - `USBD_CDC_CfgFSDesc`
  - `USBD_CDC_OtherSpeedCfgDesc`

因为数组大小由 `USB_CDC_CONFIG_DESC_SIZ` 决定，三个数组会一起变成
75 字节；如果只给 FS 加，另外两个的 `wTotalLength` 会和实际内容不一致。

加完后，Windows 会把两个接口合并成一个功能：

```text
USB Composite Device
    USB 串行设备 (COMx)        <- 只保留这一个子设备
```

### 11.4 什么时候需要 bDeviceClass = 0xEF

- 单体 CDC：保持 `bDeviceClass = 0x00`，只加 CDC 的 IAD
- 真正的复合设备（CDC + HID 同时存在）：通常设
  `bDeviceClass = 0xEF / 0x02 / 0x01`（Misc / Common / IAD），
  每个功能各用自己的 IAD

不要为了“看起来像复合设备”就把单体 CDC 的 bDeviceClass 改成 0xEF，
否则硬件 ID 会变，驱动匹配也会变。

---

## 12. usbd_cdc_if.h/c：CDC 接口层

文件：`usb/Class/CDC/Inc/usbd_cdc_if.h`、`usb/Class/CDC/Src/usbd_cdc_if.c`

### 12.1 回调表

```c
USBD_CDC_ItfTypeDef USBD_CDC_fops =
{
    CDC_Init,
    CDC_DeInit,
    CDC_Control,
    CDC_Receive
};
```

在 `main.c` 中注册：

```c
USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_CDC_fops);
```

### 12.2 CDC_Init：必须设置 RxBuffer（关键）

这版 CDC 类在 `USBD_CDC_Init()` 里直接使用 `hcdc->RxBuffer` 来
`USBD_LL_PrepareReceive()`，但它**没有帮你初始化这个指针**。
如果不在接口层设置，OUT 端点会把数据写到野指针，直接 HardFault
或破坏内存。

```c
static uint8_t g_rx_packet[64];

static int8_t CDC_Init(void)
{
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_tx_head = 0U;
    g_tx_tail = 0U;

    (void)USBD_CDC_SetRxBuffer(&hUsbDeviceFS, g_rx_packet);
    return USBD_OK;
}
```

调用时机：`USBD_CDC_Init()` 先 malloc 出 `pClassData`，再调用接口层
的 `Init()`，此时 `hcdc` 已经存在，可以安全写 `RxBuffer`。

### 12.3 CDC_Receive：必须重新武装 OUT 端点（关键）

这版 `USBD_CDC_DataOut()` 调完接口层 `Receive()` 后**不会**自动
重新 `PrepareReceive`。如果应用不主动重新武装，设备只能收到第一包。

```c
static int8_t CDC_Receive(uint8_t *buf, uint32_t *len)
{
    uint32_t i;

    for (i = 0U; i < *len; i++)
    {
        uint16_t next = (uint16_t)((g_rx_tail + 1U) & RX_MASK);

        if (next == g_rx_head)
        {
            break;                  /* ring full: drop the rest */
        }
        g_rx_buf[g_rx_tail] = buf[i];
        g_rx_tail = next;
    }

    (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return USBD_OK;
}
```

注意：

- `CDC_Receive` 运行在 **USB 中断上下文**
- 只做拷贝和重新武装，不要 `printf`、不要阻塞、不要做业务
- 环形缓冲大小要能扛住主循环处理延迟

### 12.4 CDC_Control：类请求

至少处理：

| 请求 | 处理 |
| --- | --- |
| `CDC_SET_LINE_CODING` | 保存波特率/数据位/校验/停止位 |
| `CDC_GET_LINE_CODING` | 原样返回保存的值 |
| `CDC_SET_CONTROL_LINE_STATE` | DTR/RTS，本项目可忽略 |
| `CDC_SEND_BREAK` | 可忽略 |

本项目的线码结构：

```c
static USBD_CDC_LineCodingTypeDef g_line_coding =
{
    115200U, 0x00U, 0x00U, 0x08U
};
```

再次强调：USB CDC 的线码是名义值，不影响 USB 传输速率。只有桥接
真实 UART 时才需要用它重新配置 `huart`。

### 12.5 RX / TX 缓冲设计

推荐的非阻塞设计：

```text
RX:
  USB ISR 写 tail -> 主循环读 head
  大小：256 字节（2 的幂，用掩码代替取模）

TX:
  主循环写 tail -> CDC_Flush 读 head
  大小：512 字节
  暂存：64 字节（USB FS 最大包）
```

### 12.6 TX：CDC_Write + CDC_Flush

```c
uint16_t CDC_Write(const uint8_t *buf, uint16_t len);  /* 入队 */
void     CDC_Flush(void);                              /* 发一包 */
```

`CDC_Flush` 的逻辑：

1. 如果 `pClassData == NULL`，返回
2. 如果 `hcdc->TxState != 0`，说明上一包还在飞，返回
3. 从 TX 环形缓冲取最多 64 字节到暂存区
4. `USBD_CDC_SetTxBuffer(&hUsbDeviceFS, stage, len)`
5. `USBD_CDC_TransmitPacket(&hUsbDeviceFS)`

关键约束：

- `USBD_CDC_SetTxBuffer` 只是保存指针，**不会拷贝数据**
- 暂存区必须保持有效，直到 DataIn 完成
- 同一时刻只能有一包在飞
- `USBD_CDC_TransmitPacket` 返回 `USBD_BUSY` 表示上一包还没发完
- 主循环要频繁调用 `CDC_Flush()`，否则吞吐会很低

### 12.7 公开接口

头文件里声明：

```c
uint16_t CDC_Write(const uint8_t *buf, uint16_t len);
uint16_t CDC_Read(uint8_t *buf, uint16_t len);
uint16_t CDC_RxAvailable(void);
void     CDC_Flush(void);
```

---

## 13. main.c 集成

### 13.1 全局句柄

```c
USBD_HandleTypeDef hUsbDeviceFS;
```

### 13.2 初始化顺序

```c
HAL_Init();
bsp_sysclock_init();       /* 先 72MHz，USB 才有 48MHz */
bsp_gpio_init();
bsp_uart_init();
usb_cdc_init();            /* USB 初始化和启动 */
app_button_init();
```

`usb_cdc_init()`：

```c
static void usb_cdc_init(void)
{
    if (USBD_Init(&hUsbDeviceFS, &USBD_Desc, 0U) != USBD_OK)
    {
        Error_Handler();
    }
    if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK)
    {
        Error_Handler();
    }
    if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_CDC_fops)
        != USBD_OK)
    {
        Error_Handler();
    }
    if (USBD_Start(&hUsbDeviceFS) != USBD_OK)
    {
        Error_Handler();
    }
}
```

只有 `USBD_Start()` 之后设备才真正连上主机。

### 13.3 软断开（硬上拉板子需要）

很多 F103 板子的 D+ 1.5k 上拉是**硬连接**的，MCU 复位不会让主机
看到断开，因此烧录/复位后 Windows 可能不会重新枚举。

解决办法：在 `USBD_Init()` 之前，把 PA12 拉低 50ms，再释放：

```c
static void usb_cdc_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_12;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_12);

    /* 再调用 USBD_Init / RegisterClass / Start */
}
```

PA12 拉低会把 D+ 拉低，主机会看到一次“断开”，释放后
`HAL_PCD_MspInit()` 把 PA12 配回 USB 模式，主机会看到“重新连接”。

如果你的板子有 GPIO 控制的外部上拉（例如 PB14），优先用那种方式，
不要在 PA12 上做软断开。

### 13.4 主循环回环

```c
while (1)
{
    uint8_t buf[64];
    uint16_t n = CDC_Read(buf, sizeof(buf));

    if (n > 0U)
    {
        (void)CDC_Write(buf, n);
    }
    CDC_Flush();

    /* 其他任务 ... */
}
```

这三个调用都是非阻塞的：读缓冲、写缓冲、发一包。

---

## 14. 编译、烧录、验证

### 14.1 编译

确认：

- 没有 `USB_DevInit`、`HAL_PCD_*`、`HAL_PCDEx_*` 未定义
- 没有重复定义
- 最好 0 Warning

### 14.2 烧录

烧录后观察设备管理器。如果板子是硬上拉且没有软断开，烧录后可能
不会重新枚举，需要拔插 USB 或重新上电。

### 14.3 验证步骤

1. 设备管理器出现 `USB 串行设备 (COMx)`，无感叹号
2. 没有 `其他设备 -> 数据接口`
3. 用串口助手打开 COMx
4. 发送任意字节，能原样收到
5. 拔插一次，仍然正常
6. 复位一次，仍然正常（如果有软断开）

### 14.4 吞吐测试

CDC 的实际吞吐与波特率无关。可以发一个大文件回环，计时：

```text
KB/s = 收到字节数 / 1024 / 耗时(秒)
```

F103 是 USB FS 12 Mbps，理论批量上限约 1.2 MB/s，实际常见几百 KB/s。

---

## 15. Windows 端排查手册

### 15.1 正常状态

```powershell
Get-PnpDevice -PresentOnly |
    Where-Object { $_.InstanceId -like 'USB\VID_0483*' } |
    Select-Object Status,Class,FriendlyName,InstanceId
```

应该看到：

```text
OK  Ports  USB 串行设备 (COMx)  USB\VID_0483&PID_5740&MI_00\...
OK  USB    USB Composite Device USB\VID_0483&PID_5740\...
```

### 15.2 看错误码

```powershell
$id = 'USB\VID_0483&PID_5740&MI_00\...'
Get-PnpDeviceProperty -InstanceId $id `
    -KeyName 'DEVPKEY_Device_ProblemCode','DEVPKEY_Device_ProblemStatus'
```

常见值：

| ProblemCode | 含义 | 常见原因 |
| --- | --- | --- |
| 0 | 正常 | - |
| 10 + `0xC000000E` | 设备无法启动 / 打不开 | **缺 IAD**（本项目）、数据接口不可用 |
| 10 + 其他 | 设备无法启动 | 堆不足、端点/PMA、类请求失败 |
| 28 | 没有驱动 | 数据接口 MI_01，缺 IAD 时会单独出现 |
| 43 | 描述符请求失败 | 时钟、PMA、IRQ、设备根本没响应 |

### 15.3 Code 10 / 0xC000000E 专项

优先检查：

1. CDC 配置描述符是否加了 **IAD**（见第 11 节）
2. `USBD_max` 堆是否 ≥ 0x600（`USBD_CDC_HandleTypeDef` 约 540 字节）
3. 端点 PMA 是否重叠或缺失
4. 是否在接口层 `CDC_Init` 里调用了 `USBD_CDC_SetRxBuffer`
5. 是否在 `CDC_Receive` 里调用了 `USBD_CDC_ReceivePacket`
6. 是否在 USB ISR 里有阻塞操作或 HardFault

### 15.4 设备完全不出现

按顺序检查：

1. USB 48MHz 时钟
2. PA11/PA12 配置
3. `HAL_PCD_MspInit` 是否被调用（USB 时钟、NVIC）
4. `USB_LP_CAN1_RX0_IRQHandler` 是否存在
5. PMA 是否配置
6. `USBD_Start()` 是否调用
7. 板子 D+ 是否有 1.5k 上拉（硬件）

### 15.5 能枚举但没数据

1. `CDC_Receive` 后没有 `USBD_CDC_ReceivePacket` -> 只能收第一包
2. RX 环形缓冲溢出 -> 主循环太慢或缓冲太小
3. TX 缓冲在发送完成前被改写 -> 数据错乱
4. 主循环没有调用 `CDC_Flush()` -> 数据只进队列不发
5. USB ISR 里做了 `printf` 或阻塞操作 -> 掉线、卡死

### 15.6 用 OpenOCD 读芯片里的描述符（高级）

描述符在 RAM 里（不是 const），CPU 跑起来后可以直接读：

```bash
# 1. 找到符号地址
fromelf --text -s Objects/xxx.axf | grep -iE "USBD_DeviceDesc|USBD_CDC_CfgFSDesc"

# 2. 读设备描述符（18 字节）和配置描述符（75 字节）
openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg \
  -c "init" -c "halt" \
  -c "mdb 0x20000050 18" \
  -c "mdb 0x2000010c 75" \
  -c "resume" -c "shutdown"
```

设备描述符里应能看到：

```text
12 01 00 02 00 00 00 40 83 04 40 57 00 02 01 02 03 01
                    ^^^^^ ^^^^^
                    VID   PID
```

配置描述符应以：

```text
09 02 4B 00 02 01 00 C0 32 08 0B 00 02 02 02 01 00 ...
      ^^^^^                         ^^^^^^^^^^^^^^^
      wTotalLength=75               IAD
```

开头。

### 15.7 USB 寄存器速查

地址基于 `USB_BASE = 0x40005C00`：

| 偏移 | 寄存器 | 说明 |
| --- | --- | --- |
| `0x00` | EP0R | 端点 0 状态 |
| `0x40` | CNTR | 控制寄存器 |
| `0x44` | ISTR | 中断状态 |
| `0x48` | FNR | 帧号；bit15 = D+ 电平 |
| `0x4C` | DADDR | bit0-6 地址，bit7 EF 使能 |
| `0x50` | BTABLE | 应为 0 |

正常被主机寻址后：

- `DADDR` 的 EF 位为 1
- `FNR` 的 bit15 为 1（D+ 高）
- `ISTR` 不应长期有未处理中断

### 15.8 清理 Windows 陈旧设备

如果确认固件没问题，但设备管理器一直显示旧错误：

1. 设备管理器 -> 查看 -> 显示隐藏的设备
2. 卸载所有灰色的 `USB 串行设备` / `USB Composite Device`
3. 拔掉 USB，重新插上
4. 必要时换一个 USB 口（不要经过 Hub）

---

## 16. 完整检查清单

### 工程配置

- [ ] `HAL_PCD_MODULE_ENABLED` 已打开
- [ ] 加入 `stm32f1xx_hal_pcd.c`
- [ ] 加入 `stm32f1xx_hal_pcd_ex.c`
- [ ] 加入 `stm32f1xx_ll_usb.c`
- [ ] 加入 USB Core 的 5 个 `.c`
- [ ] 加入 `usbd_cdc.c` 和 `usbd_cdc_if.c`
- [ ] Include 路径包含 `usb/Core/Inc` 和 `usb/Class/CDC/Inc`
- [ ] 没有把 `*_template.*` 加进工程

### 底层

- [ ] `usbd_conf.h` 中 `USBD_MAX_NUM_INTERFACES = 2`
- [ ] `USBD_DEBUG_LEVEL = 0`
- [ ] 堆 ≥ 0x600（或使用静态池）
- [ ] `hpcd_USB_FS` 与 `pdev` 双向链接
- [ ] PMA 地址：0x40/0x80/0xC0/0x100/0x110
- [ ] 11 个 HAL PCD 回调都已实现
- [ ] `HAL_PCD_MspInit` 配置 PA11/PA12、USB 时钟、NVIC
- [ ] `USB_LP_CAN1_RX0_IRQHandler` 存在
- [ ] 时钟 48MHz

### 描述符

- [ ] F103 UID 地址 0x1FFFF7E8/EC/F0
- [ ] VID/PID 正确
- [ ] 厂商/产品/配置/接口字符串非空
- [ ] 导出符号与 `USBD_Init` 参数一致
- [ ] CDC 配置描述符包含 8 字节 IAD
- [ ] `USB_CDC_CONFIG_DESC_SIZ = 75`
- [ ] FS 描述符 bulk 端点 64 字节

### CDC 接口层

- [ ] `USBD_CDC_fops` 四个函数都实现
- [ ] `CDC_Init` 调用 `USBD_CDC_SetRxBuffer`
- [ ] `CDC_Receive` 调用 `USBD_CDC_ReceivePacket`
- [ ] RX 环形缓冲是 2 的幂，ISR 只写 tail
- [ ] TX 使用暂存缓冲，一包在飞
- [ ] `CDC_Flush` 被主循环频繁调用
- [ ] ISR 里没有 `printf`/阻塞

### 应用

- [ ] `USBD_Start()` 在最后调用
- [ ] 硬上拉板子有软断开（PA12 拉低 50ms）
- [ ] 主循环非阻塞

### Windows

- [ ] 端口里出现无感叹号的 COMx
- [ ] 没有“其他设备”里的数据接口
- [ ] 串口助手能收发
- [ ] 拔插/复位后仍正常

---

## 17. FAQ

### Q1：CDC 到底是不是串口？

是“USB 虚拟串口”。PC 端通过 `usbser.sys` 把它映射成 COM 口，
但数据走 USB 批量端点，不是 UART。

### Q2：为什么波特率随便填都能收发？

因为当前固件只是把 `SET_LINE_CODING` 的参数保存下来，并没有用它
去配置任何 UART。USB 传输本身没有波特率。只有桥接真实 USART 时，
这个参数才有意义。

### Q3：实际速率是多少？

- F103 USB FS 总线：12 Mbps
- 理论批量上限：约 1.2 MB/s
- 实际常见：几百 KB/s
- 你的回环固件受“一次只发一包 + 主循环轮询”限制，具体值要实测

### Q4：能不能同时用 USART1？

可以。要么各用各的，要么把 CDC 当 USB-UART 桥：

```text
PC -> CDC -> F103 -> USART1 -> 外部设备
```

桥接时需要在 `CDC_SET_LINE_CODING` 里重新配置 `huart` 的波特率、
数据位、校验、停止位，并做双向转发。

### Q5：为什么烧录后设备不重新枚举？

板子的 D+ 上拉是硬连接的，MCU 复位不会产生断开。加第 13.3 节的
PA12 软断开，或者手动拔插 USB。

### Q6：Windows 需要装 ST 的 VCP 驱动吗？

Windows 10/11 一般直接用系统自带 `usbser.sys`。只有很老的 Windows
才可能需要 ST 的 VCP 驱动。优先让系统自动匹配。

### Q7：F103 能不能做高速 USB（480 Mbps）？

不能。F103 只有 USB 2.0 Full-Speed（12 Mbps）。高速需要 F4/F7/H7 等。

---

## 附录 A：关键代码片段

### A.1 USBD_LL_Init + PMA

```c
USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    hpcd_USB_FS.Instance = USB;
    hpcd_USB_FS.Init.dev_endpoints = 8U;
    hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
    hpcd_USB_FS.Init.ep0_mps = PCD_EP0MPS_64;
    hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_USB_FS.Init.Sof_enable = DISABLE;
    hpcd_USB_FS.Init.low_power_enable = DISABLE;
    hpcd_USB_FS.Init.lpm_enable = DISABLE;
    hpcd_USB_FS.Init.battery_charging_enable = DISABLE;

    hpcd_USB_FS.pData = pdev;
    pdev->pData = &hpcd_USB_FS;

    if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
    {
        return USBD_FAIL;
    }

    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x00U, PCD_SNG_BUF, 0x40U);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x80U, PCD_SNG_BUF, 0x80U);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x81U, PCD_SNG_BUF, 0xC0U);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x82U, PCD_SNG_BUF, 0x100U);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x01U, PCD_SNG_BUF, 0x110U);

    return USBD_OK;
}
```

### A.2 CDC IAD

```c
/* 加在 Configuration Descriptor 之后、第一个 Interface 之前 */
0x08,   /* bLength */
0x0B,   /* bDescriptorType: INTERFACE ASSOCIATION */
0x00,   /* bFirstInterface */
0x02,   /* bInterfaceCount */
0x02,   /* bFunctionClass: CDC */
0x02,   /* bFunctionSubClass: ACM */
0x01,   /* bFunctionProtocol: AT commands */
0x00,   /* iFunction */
```

### A.3 CDC_Init / CDC_Receive / CDC_Flush

```c
static uint8_t g_rx_packet[64];

static int8_t CDC_Init(void)
{
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_tx_head = 0U;
    g_tx_tail = 0U;

    (void)USBD_CDC_SetRxBuffer(&hUsbDeviceFS, g_rx_packet);
    return (int8_t)USBD_OK;
}

static int8_t CDC_Receive(uint8_t *buf, uint32_t *len)
{
    uint32_t i;

    for (i = 0U; i < *len; i++)
    {
        uint16_t next = (uint16_t)((g_rx_tail + 1U) & RX_MASK);

        if (next == g_rx_head)
        {
            break;
        }
        g_rx_buf[g_rx_tail] = buf[i];
        g_rx_tail = next;
    }

    (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (int8_t)USBD_OK;
}

void CDC_Flush(void)
{
    USBD_CDC_HandleTypeDef *hcdc;
    uint16_t len;
    uint16_t i;

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hcdc == NULL) || (hcdc->TxState != 0U))
    {
        return;
    }

    len = (uint16_t)((g_tx_tail - g_tx_head) & TX_MASK);
    if (len == 0U)
    {
        return;
    }
    if (len > 64U)
    {
        len = 64U;
    }

    for (i = 0U; i < len; i++)
    {
        g_tx_stage[i] = g_tx_buf[g_tx_head];
        g_tx_head = (uint16_t)((g_tx_head + 1U) & TX_MASK);
    }

    (void)USBD_CDC_SetTxBuffer(&hUsbDeviceFS, g_tx_stage, len);
    (void)USBD_CDC_TransmitPacket(&hUsbDeviceFS);
}
```

### A.4 main 初始化

```c
USBD_HandleTypeDef hUsbDeviceFS;

static void usb_cdc_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 硬上拉板子的软断开 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_12;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_12);

    USBD_Init(&hUsbDeviceFS, &USBD_Desc, 0U);
    USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC);
    USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_CDC_fops);
    USBD_Start(&hUsbDeviceFS);
}
```

---

## 附录 B：以后做 CDC + HID 的规划

如果以后要在同一个 USB 口上同时枚举 CDC 和 HID，需要改这些地方：

### B.1 接口和端点规划

```text
Interface 0: CDC Communication (Class 02/02/01)
Interface 1: CDC Data          (Class 0A/00/00)
Interface 2: HID               (Class 03/00/00)

端点:
  0x81  CDC Data IN   (Bulk, 64B)
  0x01  CDC Data OUT  (Bulk, 64B)
  0x82  CDC Cmd IN    (Interrupt, 8B)
  0x83  HID IN        (Interrupt, 64B 或更小)
```

### B.2 PMA 规划

```text
0x00 - 0x3F   BTABLE
0x40          EP0 OUT   64B
0x80          EP0 IN    64B
0xC0          EP1 IN    64B
0x100         EP2 IN     8B
0x110         EP1 OUT   64B
0x150         EP3 IN    64B
```

### B.3 描述符

- `bNumInterfaces = 3`
- `USBD_MAX_NUM_INTERFACES = 3`
- `bDeviceClass = 0xEF / 0x02 / 0x01`（真正的复合设备）
- CDC 用 IAD：`bFirstInterface=0, bInterfaceCount=2`
- HID 用 IAD：`bFirstInterface=2, bInterfaceCount=1`
- 合并配置描述符时，`wTotalLength` 要等于实际总长度
- 两个功能各自有自己的接口号和端点号，不能冲突

### B.4 代码

这套库没有 Composite 类，需要自己写一个组合层，或者复制
`usbd_cdc.c` / `usbd_hid.c` 的描述符和初始化逻辑，合并成一个
`USBD_Composite` 类。建议先分别把 CDC 和 HID 单独跑通，再做组合。

---

## 参考文件

本项目最终实现：

```text
usb/Core/Src/usbd_conf.c
usb/Core/Src/usbd_desc.c
usb/Core/Inc/usbd_conf.h
usb/Core/Inc/usbd_desc.h
usb/Class/CDC/Src/usbd_cdc.c
usb/Class/CDC/Src/usbd_cdc_if.c
usb/Class/CDC/Inc/usbd_cdc.h
usb/Class/CDC/Inc/usbd_cdc_if.h
cmsis/device/stm32f1xx_hal_msp.c
cmsis/device/stm32f1xx_it.c
cmsis/device/stm32f1xx_hal_conf.h
startup/startup_stm32f103xb.s
app/main.c
```
