> **📌 仓库同步说明（以当前正式源码为准）**：
> - 视觉端正式程序已更新至 [`firmware/k230_vision/26h.py`](../firmware/k230_vision/26h.py)（`PROGRAM_ITERATION = 2`），其中任务 6 目标点采样已优化为 **`TARGET_CAPTURE_SAMPLES = 9`（截尾 2 个，约 `1.9 s` 锁定）**，并在收到 `STOP` 时自动平滑回中。
> - 底盘端完整协议实现见 [`firmware/mspm0_chassis/k230_link.c`](../firmware/mspm0_chassis/k230_link.c)。

# K230 与 MSPM0G3507 胎教级通信协议

版本：V1.0（与当前 `D:\桌面\04\integrated_main.py` 一致）

用途：让MSPM0队友从零完成K230通信、任务启动、状态接收、计时、故障处理和任务结束。

> 重要：本文件描述的是当前已经实现并实测打通的协议。不要自行增加帧头、改波特率、改状态号或发送ASCII字符串。

---

## 0. 队友先看这一段

只记住下面十件事，就不会把方向写反：

1. MSPM0是主控，K230是钢球视觉与摆杆控制从机。
2. MSPM0通过UART给K230发送任务号和STOP。
3. K230通过UART周期上报钢球位置和任务状态。
4. 串口参数固定为`115200、8数据位、无校验、1停止位`。
5. 每一帧固定8字节，不是字符串。
6. 帧头固定为`A5 5A`。
7. 最后一个字节是前7字节逐字节异或。
8. MSPM0正式计时必须使用自己的定时器。
9. 任务3由K230自动完成；任务2/4/5/6由MSPM0在A/B点发送STOP结束。
10. 当前协议没有单独的FINISH命令，正常结束和急停暂时都用STOP。

---

## 1. 两块板分别负责什么

### 1.1 MSPM0负责

- 按键和菜单。
- 选择任务2、3、4、5、6。
- 控制小车巡线。
- 判断小车是否到达A点或B点。
- 从按键启动时刻开始正式计时。
- OLED显示任务号、时间、K230在线状态和故障。
- 向K230发送START和STOP。
- 接收并解析K230的STATUS。
- 发生K230离线、丢球或错误时停止底盘。

### 1.2 K230负责

- 摄像头识别钢球。
- 将钢球位置换算成厘米。
- 估算钢球速度。
- 控制Emm_V5和摆杆。
- 第3问执行`O → +5 cm → -5 cm`。
- 第4、5问保持中心点。
- 第6问采集任意指定点并保持。
- 周期向MSPM0发送状态。

### 1.3 不允许混在一起

- MSPM0不要直接给Emm_V5发球控命令。
- K230不负责底盘巡线。
- UART1只接Emm_V5。
- UART2只接MSPM0。
- 不再使用GPIO6启动任务。

---

## 2. 接线

### 2.1 K230与MSPM0

当前26H MSPM0工程若使用PB6/PB7，按下面连接：

```text
K230 IO11 / UART2_TX  -------->  MSPM0 PB7 / UART_RX
K230 IO12 / UART2_RX  <--------  MSPM0 PB6 / UART_TX
K230 GND              ----------  MSPM0 GND
```

如果MSPM0工程没有使用PB6/PB7，以实际SysConfig的UART引脚为准，但TX/RX仍必须交叉。

### 2.2 K230与Emm_V5

```text
K230 IO3 / UART1_TX   -------->  Emm_V5 RX
K230 IO4 / UART1_RX   <--------  Emm_V5 TX
K230 GND              ----------  Emm_V5信号GND
```

### 2.3 接线注意事项

- 所有模块必须共地。
- USB转TTL调试时，只接TX、RX、GND，不要用USB转TTL给电机供电。
- K230和MSPM0均按3.3V TTL通信。
- TX接对方RX，RX接对方TX。
- UART1和UART2绝对不能并线。

---

## 3. MSPM0 UART配置

在SysConfig中建立K230通信UART：

```text
波特率：115200
数据位：8
校验位：None
停止位：1
流控：None
发送：开启
接收：开启
接收中断：开启
```

接收中断只做一件事：把收到的单字节放进环形缓冲区。

不要在UART中断里做以下事情：

- 不要解析完整任务逻辑。
- 不要刷新OLED。
- 不要启动或停止电机。
- 不要延时。
- 不要打印大量字符串。

正确结构：

```text
UART接收中断
  → 读取一个字节
  → 放进rx_ring_buffer
  → 立即退出中断

主循环
  → 从rx_ring_buffer取字节
  → 喂给8字节帧解析器
  → 得到合法STATUS后更新任务状态
```

---

## 4. 8字节固定帧

所有帧固定8字节：

| 下标 | 名称 | 含义 |
|---:|---|---|
| 0 | HEAD1 | 固定`0xA5` |
| 1 | HEAD2 | 固定`0x5A` |
| 2 | TYPE | 帧类型 |
| 3 | DATA0 | 数据0 |
| 4 | DATA1 | 数据1 |
| 5 | DATA2 | 数据2 |
| 6 | DATA3 | 数据3 |
| 7 | CHECKSUM | 前7字节异或 |

校验计算：

```c
uint8_t k230_checksum(const uint8_t frame[8])
{
    uint8_t value = 0;

    for (uint8_t i = 0; i < 7; i++) {
        value ^= frame[i];
    }

    return value;
}
```

例如任务3启动帧：

```text
A5 5A 10 03 00 00 00 EC
```

校验过程：

```text
A5 XOR 5A XOR 10 XOR 03 XOR 00 XOR 00 XOR 00 = EC
```

---

## 5. 三种已实现帧

| TYPE | 名称 | 方向 | 作用 |
|---:|---|---|---|
| `0x10` | START_TASK | MSPM0 → K230 | 启动指定任务 |
| `0x11` | STOP | MSPM0 → K230 | 停止当前任务 |
| `0x20` | STATUS | K230 → MSPM0 | 上报状态、球位和时间 |

当前K230没有实现`0x12 FINISH`，队友现在不要发送`0x12`。

---

## 6. MSPM0发送START

START格式：

```text
A5 5A 10 任务号 00 00 00 校验
```

完整命令：

| 任务 | 完整8字节 |
|---:|---|
| 2 | `A5 5A 10 02 00 00 00 ED` |
| 3 | `A5 5A 10 03 00 00 00 EC` |
| 4 | `A5 5A 10 04 00 00 00 EB` |
| 5 | `A5 5A 10 05 00 00 00 EA` |
| 6 | `A5 5A 10 06 00 00 00 E9` |

MSPM0发送函数参考：

```c
void k230_send_frame(uint8_t type,
                     uint8_t data0,
                     uint8_t data1,
                     uint8_t data2,
                     uint8_t data3)
{
    uint8_t frame[8] = {
        0xA5,
        0x5A,
        type,
        data0,
        data1,
        data2,
        data3,
        0x00
    };

    frame[7] = k230_checksum(frame);

    /*
     * 这里替换成当前MSPM0工程真实的UART发送函数。
     * 必须一次发送8个二进制字节。
     */
    uart_write_bytes(frame, 8);
}

void k230_start_task(uint8_t task_id)
{
    k230_send_frame(0x10, task_id, 0, 0, 0);
}
```

`uart_write_bytes()`是占位名称，不是TI SDK真实API，队友必须替换。

---

## 7. MSPM0发送STOP

STOP固定为：

```text
A5 5A 11 00 00 00 00 EE
```

发送函数：

```c
void k230_stop(void)
{
    k230_send_frame(0x11, 0, 0, 0, 0);
}
```

K230收到STOP后会：

1. 记录当前经过时间。
2. 在CanMV日志中打印任务结果。
3. 状态变成`7`。
4. 停止并释放Emm_V5。
5. 立即发送一帧新STATUS。

当前版本中，STOP同时用于：

- 任务正常结束。
- 人工急停。
- 故障终止。

这是当前协议的限制，不是队友代码写错。

---

## 8. K230发回STATUS

STATUS格式：

```text
A5 5A 20 STATE VALID POSITION ELAPSED CHECKSUM
```

字段说明：

| 下标 | 字段 | 含义 |
|---:|---|---|
| 3 | STATE | K230任务状态 |
| 4 | VALID | 钢球位置是否可用，只有0或1 |
| 5 | POSITION | 钢球位置，0.1 cm/LSB，增加128偏置 |
| 6 | ELAPSED | K230计时，0.1 s/LSB，最大255 |

### 8.1 位置解码

```c
int16_t ball_x10_cm = (int16_t)frame[5] - 128;
```

解释：

```text
ball_x10_cm = 0    → 0.0 cm
ball_x10_cm = 50   → +5.0 cm
ball_x10_cm = -50  → -5.0 cm
```

常见字节：

| 位置 | POSITION字节 |
|---:|---:|
| -5.0 cm | 78 / `0x4E` |
| 0.0 cm | 128 / `0x80` |
| +5.0 cm | 178 / `0xB2` |

只有`VALID=1`时才允许使用POSITION。

当`VALID=0`时，POSITION可能是历史预测值或饱和值，必须忽略。

### 8.2 时间解码

```c
uint16_t k230_elapsed_ms = (uint16_t)frame[6] * 100U;
```

例如：

```text
ELAPSED = 0x0A = 10 → 1.0秒
ELAPSED = 0x32 = 50 → 5.0秒
ELAPSED = 0xFF      → 25.5秒或更长
```

注意：

- ELAPSED在25.5秒后固定为255。
- 任务5、6最长30秒，因此不能用这个字段做正式计时。
- MSPM0必须用自己的毫秒计时器判定成绩。

---

## 9. 状态号

| STATE | 名称 | 当前含义 |
|---:|---|---|
| 0 | IDLE | K230空闲 |
| 1 | HOLD_TARGET | 目标为中心或任务6锁定点 |
| 2 | TO_POSITIVE | 第3问前往+5 cm |
| 3 | TO_NEGATIVE | 第3问折返回-5 cm |
| 4 | DONE | 第3问已在-5 cm附近稳定 |
| 5 | BALL_LOST | 当前任务丢失钢球 |
| 6 | TIMEOUT | 当前任务超过时间限制 |
| 7 | ABORTED | 收到STOP，任务终止 |
| 8 | ERROR | 内部错误或任务6锁点失败 |
| 9 | CAPTURE_TARGET | 任务6正在采集任意指定位置 |
| 10 | CAR_ONLY | 第2问小车模式，K230不控制钢球 |

### 9.1 必须理解的特殊情况

#### STATE=1不是严格的“已经稳定”

当前任务4、5收到START后会立即进入STATE=1。

因此MSPM0不能只看到STATE=1就立刻开车，还必须检查：

```text
VALID == 1
并且 abs(ball_x10_cm) <= 10
并且连续满足3至5帧
```

建议比赛前将门限收紧为：

```text
abs(ball_x10_cm) <= 6
```

也就是中心误差不超过0.6 cm，给±1 cm指标留余量。

#### STATE=6必须锁存

第3问超时后K230仍会继续闭环。

如果后来终于稳定，状态可能从6变成4。

MSPM0一旦看到过STATE=6，应设置：

```c
task_timeout_latched = true;
```

本次任务内不能再自动清除。

---

## 10. MSPM0解析STATUS

推荐保存这些变量：

```c
uint8_t selected_task = 0;
uint8_t k230_state = 0;
bool k230_ball_valid = false;
int16_t k230_ball_x10_cm = 0;
uint32_t k230_last_status_ms = 0;
bool k230_online = false;
bool task_timeout_latched = false;
bool task_started = false;
uint32_t task_start_ms = 0;
```

解析函数参考：

```c
void k230_handle_status(const uint8_t frame[8], uint32_t now_ms)
{
    if (frame[0] != 0xA5 || frame[1] != 0x5A) {
        return;
    }

    if (frame[2] != 0x20) {
        return;
    }

    if (k230_checksum(frame) != frame[7]) {
        return;
    }

    k230_state = frame[3];
    k230_ball_valid = (frame[4] == 1);
    k230_ball_x10_cm = (int16_t)frame[5] - 128;
    k230_last_status_ms = now_ms;
    k230_online = true;

    if (k230_state == 6) {
        task_timeout_latched = true;
    }
}
```

---

## 11. 字节流解析器

UART一次不一定正好收到8字节，可能出现：

- 一次只来1字节。
- 一次来3字节。
- 一次来16字节，也就是两帧粘在一起。
- 上电时前面混入`00 00`杂波。

所以不能假设“一次UART回调就是一帧”。

简单状态机：

```c
static uint8_t rx_frame[8];
static uint8_t rx_index = 0;

void k230_parser_feed(uint8_t byte)
{
    if (rx_index == 0) {
        if (byte == 0xA5) {
            rx_frame[0] = byte;
            rx_index = 1;
        }
        return;
    }

    if (rx_index == 1) {
        if (byte == 0x5A) {
            rx_frame[1] = byte;
            rx_index = 2;
        } else if (byte == 0xA5) {
            rx_frame[0] = 0xA5;
            rx_index = 1;
        } else {
            rx_index = 0;
        }
        return;
    }

    rx_frame[rx_index++] = byte;

    if (rx_index >= 8) {
        if (k230_checksum(rx_frame) == rx_frame[7]) {
            k230_handle_status(rx_frame, millis());
        }

        rx_index = 0;
    }
}
```

`millis()`也是占位名称，应换成MSPM0工程的真实毫秒计时函数。

---

## 12. 上电握手

MSPM0上电后不要立即开车。

正确流程：

```text
MSPM0上电
  → 初始化UART
  → 启动UART接收中断
  → 等待K230 STATUS
  → 连续收到至少3帧合法STATUS
  → 标记K230在线
  → 才允许用户选择并启动任务
```

建议参数：

| 参数 | 建议值 |
|---|---:|
| 等待首帧STATUS | 最多3秒 |
| 正常STATUS间隔 | 约100至210 ms |
| 离线阈值 | 800 ms |
| 启动重发周期 | 300 ms |
| 最大启动重发次数 | 5次 |

在线判断：

```c
if ((now_ms - k230_last_status_ms) > 800U) {
    k230_online = false;
    stop_chassis();
}
```

---

## 13. START确认与重发

V1.0没有单独ACK帧。

MSPM0通过观察状态变化确认START是否成功。

| 任务 | START成功后的预期状态 |
|---:|---|
| 2 | 10 |
| 3 | 2 |
| 4 | 1 |
| 5 | 1 |
| 6 | 先9，锁点后1 |

重发流程：

```text
发送START
  → 等待300 ms
  → 若没有看到预期状态，重发同一START
  → 最多5次
  → 仍失败则停止底盘并提示K230启动失败
```

K230对同一活动任务的重复START不会重新计时，也不会重复清零电机。

不要永久定时发送START。

---

## 14. 第2问完整流程

题意：小车跑一圈并停回A点，20秒内完成。

```text
用户按下任务2启动键
  → MSPM0记录task_start_ms
  → 清除timeout_latched
  → 发送START(2)
  → 等待STATE=10
  → MSPM0启动底盘巡线
  → MSPM0独立判断回到A点
  → MSPM0停车
  → MSPM0停止本地计时
  → 发送STOP
  → 等待STATE=7
  → OLED显示总时间和是否≤20秒
```

注意：

- 任务2不要求钢球有效。
- `VALID=0`也可以成功启动任务2。
- K230在任务2中不控制摆杆。

---

## 15. 第3问完整流程

题意：`O → +5 cm → -5 cm`并稳定，5秒内完成。

启动前：

- 摆杆机械位置应水平。
- 钢球应放在中心O点。
- STATUS应为`VALID=1`。

流程：

```text
用户按下任务3启动键
  → MSPM0记录task_start_ms
  → 清除timeout_latched
  → 发送START(3)
  → 等待STATE=2
  → K230控制钢球前往+5 cm
  → K230到达切换条件后上报STATE=3
  → K230控制钢球前往-5 cm
  → K230稳定后上报STATE=4
  → MSPM0停止本地计时
  → OLED显示时间和timeout_latched
```

正常完成第3问时不要发送STOP。

原因：

- STATE=4后K230会继续保持-5 cm。
- 发送STOP会变成STATE=7并释放电机力矩。
- 裁判可能仍在观察-5 cm稳定效果。

只有人工急停或机构异常时才发送STOP。

---

## 16. 第4问完整流程

题意：钢球保持中心，小车从A通过B，AB时间不超过8秒。

```text
用户按下任务4启动键
  → MSPM0记录task_start_ms
  → 清除最大误差和故障锁存
  → 发送START(4)
  → 等待STATE=1且VALID=1
  → 继续检查中心位置连续稳定3至5帧
  → MSPM0启动底盘巡线
  → 每帧VALID=1时更新中心最大误差
  → 小车通过B点
  → MSPM0停止AB计时
  → MSPM0停止或切出本题底盘动作
  → 发送STOP
  → 等待STATE=7
```

中心最大误差：

```c
if (k230_ball_valid) {
    int16_t error_x10 = abs(k230_ball_x10_cm);

    if (error_x10 > max_error_x10) {
        max_error_x10 = error_x10;
    }
}
```

`max_error_x10 <= 10`表示最大误差不超过1.0 cm。

---

## 17. 第5问完整流程

题意：钢球保持中心，小车完整跑一圈并通过A点，30秒内完成。

流程与第4问相同，区别只有：

- 终点是A点。
- 时间限制是30秒。
- 底盘需要完成整圈。

```text
发送START(5)
  → 等待STATE=1、VALID=1、中心连续稳定
  → 启动底盘
  → 一圈过程中持续统计中心最大误差
  → 通过A点
  → 停车并停止本地计时
  → 发送STOP
  → 等待STATE=7
```

正式时间只能使用MSPM0本地计时器。

---

## 18. 第6问完整流程

题意：钢球放在任意指定位置，锁定该点后小车跑一圈。

启动前：

- 人工将钢球放到指定位置。
- 保持钢球静止。
- STATUS应为`VALID=1`。

流程：

```text
用户按下任务6启动键
  → MSPM0立即记录task_start_ms
  → 保存当前球位作为参考target_x10
  → 发送START(6)
  → 收到STATE=9
  → 底盘保持静止
  → K230采集15帧稳定位置
  → 正常约2.9至3.2秒
  → 收到STATE=1且VALID=1
  → MSPM0启动底盘
  → 一圈过程中统计相对指定点的最大误差
  → 小车通过A点
  → 停车并停止本地计时
  → 发送STOP
  → 等待STATE=7
```

任务6误差：

```c
int16_t error_x10 = abs(k230_ball_x10_cm - task6_target_x10);
```

注意：

- 30秒从按键启动时刻开始。
- 15帧采集时间也算进30秒。
- STATE=9时绝对不能启动底盘。
- 4秒内没有进入STATE=1，K230会进入STATE=8。

---

## 19. 故障处理

### 19.1 K230离线

条件：

```text
超过800 ms没有收到合法STATUS
```

动作：

```text
立即停止底盘
标记K230离线
不要继续自动重启任务
OLED显示K230 OFFLINE
```

### 19.2 BALL_LOST，STATE=5

动作：

```text
立即停止底盘
锁存本次故障
发送STOP
等待STATE=7
OLED显示BALL LOST
```

### 19.3 TIMEOUT，STATE=6

动作：

```text
锁存timeout_latched
停止或结束当前测试
不能因为后续变成STATE=4就清除超时
```

### 19.4 ERROR，STATE=8

常见于任务6锁点失败。

动作：

```text
底盘不得启动
发送STOP
等待人工重新放稳钢球
重新启动任务
```

### 19.5 ABORTED，STATE=7

说明K230已经收到STOP。

这既可能是正常任务结束，也可能是急停。

MSPM0必须根据自己的任务流程判断原因。

---

## 20. 推荐的MSPM0任务状态

MSPM0不要直接拿K230状态代替自己的底盘状态机。

建议MSPM0内部另设：

```c
typedef enum {
    MCU_TASK_IDLE = 0,
    MCU_WAIT_K230,
    MCU_WAIT_BALL_READY,
    MCU_CHASSIS_RUNNING,
    MCU_WAIT_ENDPOINT,
    MCU_STOPPING,
    MCU_FINISHED,
    MCU_FAULT
} McuTaskState;
```

两套状态含义不同：

```text
K230状态：钢球现在怎么样
MSPM0状态：整台小车任务进行到哪一步
```

不要把这两套状态合并成一个变量。

---

## 21. 串口助手联调

USB转TTL连接：

```text
USB-TTL TX  → K230 IO12
USB-TTL RX  ← K230 IO11
USB-TTL GND — K230 GND
```

串口助手：

```text
115200
8数据位
1停止位
无校验
HEX发送
HEX接收
关闭发送新行
```

测试顺序：

1. 不发送命令，确认持续收到`A5 5A 20`开头的STATUS。
2. 发送任务2，确认状态变10。
3. 发送STOP，确认状态变7。
4. 钢球有效后发送任务3，确认`2 → 3 → 4`。
5. 发送任务4，确认状态1且钢球回中心。
6. 发送STOP。
7. 发送任务5，确认状态1。
8. 发送STOP。
9. 钢球放任意点，发送任务6，确认`9 → 1`。

---

## 22. 常见错误

### 错误1：TX接TX、RX接RX

结果：双方都收不到。

正确：TX接对方RX。

### 错误2：没有共地

结果：收到`00`、随机字节或完全没有数据。

### 错误3：发送ASCII文本

错误发送：

```text
"A5 5A 10 03 00 00 00 EC"
```

这是23个左右的ASCII字符，不是8字节二进制。

必须使用HEX发送。

### 错误4：一次UART回调当成一帧

UART可能分包、粘包，必须使用字节流解析器。

### 错误5：用K230的ELAPSED做30秒计时

ELAPSED到25.5秒会饱和，正式计时必须在MSPM0。

### 错误6：任务4/5看到STATE=1立即开车

当前STATE=1也可能正在回中，必须再检查位置连续稳定。

### 错误7：第3问DONE后发送STOP

这样会释放电机，破坏-5 cm保持。

### 错误8：VALID=0仍使用POSITION

VALID=0时位置无效，必须忽略。

### 错误9：永久定时发送START

只允许在启动确认阶段重发，确认后立即停止重发。

### 错误10：在UART中断里刷新OLED

会阻塞接收，导致丢帧。

---

## 23. 当前协议的已知限制

以下功能还没有在K230实现：

- 没有单独的正常FINISH命令。
- 没有`CENTERING`和`CENTER_READY`两个独立状态。
- STATUS中没有任务号。
- STATUS中没有最大误差。
- STATUS中没有最终PASS字段。
- 正常结束和急停都进入STATE=7。

因此队友当前必须严格按本文V1.0实现。

未来升级必须同时修改K230和MSPM0，不能只改一端。

---

## 24. 尚未实现的V1.1设想

这一节只供以后讨论，现在禁止写入正式逻辑：

```text
TYPE_FINISH = 0x12
STATE_CENTERING = 11
STATE_FINISHED = 12
```

计划语义：

```text
任务4/5：CENTERING → CENTER_READY → FINISH → FINISHED
任务6：CAPTURE → CENTER_READY → FINISH → FINISHED
STOP只用于急停
```

在K230代码明确更新之前，发送`0x12`不会产生预期结果。

---

## 25. 队友交付前自检表

- [ ] UART配置为115200、8N1。
- [ ] TX/RX交叉并共地。
- [ ] UART接收使用环形缓冲。
- [ ] 主循环使用字节流解析器。
- [ ] 校验错误帧会被丢弃。
- [ ] 能连续接收K230 STATUS。
- [ ] 800 ms无STATUS会停止底盘。
- [ ] START有最多5次重发和超时退出。
- [ ] 收到预期状态后停止重发START。
- [ ] 正式计时使用MSPM0本地定时器。
- [ ] VALID=0时不使用POSITION。
- [ ] STATE=6会锁存超时。
- [ ] 任务4/5启动底盘前检查中心连续稳定。
- [ ] 任务6等待`9 → 1`后才启动底盘。
- [ ] 第3问STATE=4后不发送正常STOP。
- [ ] 任务2/4/5/6结束时发送STOP并等待STATE=7。
- [ ] UART中断里没有OLED刷新、延时和任务控制。
- [ ] 调试串口和K230二进制串口不会混发ASCII日志。

