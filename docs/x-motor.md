# Gantry｜X 軸步進馬達

[三軸 CN7、CN10 接線對照與 Y 軸說明](gantry-wiring.md)

這份接線使用 **NUCLEO-F446RE、第二片 A4988 和四線雙極步進馬達**。預設步距角為 1.8°、固定 1/16 微步，X 軸直接以 100 RPM 起步並持續運轉。Z 軸沿用原有接線與設定。若驅動器型號或模組腳位不同，請先核對該板的資料表。

![X 軸接線圖，含兩組限位開關](x-motor-wiring.svg)

## 接線

**先固定或支撐 Z 軸負載，再關閉馬達電源、拔除 USB，待電容放電後接線。** 帶電插拔馬達可能損壞驅動器。A4988 模組可能有不同的排針方向，請認腳位名稱。板上接頭可查 [ST UM1724 表 19，第 48–49 頁](https://www.st.com/resource/en/user_manual/um1724-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf#page=48)。

| X 軸 A4988 | 接到 | 用途 |
|---|---|---|
| STEP | D10 / PB6 | TIM4_CH1 步進脈衝 |
| DIR | D9 / PC7 | 預設高電位往右 |
| ENABLE / EN | D2 / PA10 | 低電位啟用，高電位停用 |
| VDD | Nucleo 3V3 | 邏輯電源 |
| MS1、MS2、MS3 | 三腳各接 3V3 | 固定 1/16 微步，請勿懸空 |
| RESET / RST、SLEEP / SLP | 兩腳接在一起，再接 3V3 | 解除重置並保持喚醒 |
| 邏輯 GND | Nucleo GND | 和外接電源負極共地 |
| VMOT | 外接馬達電源正極，例如合規的 12 V 直流電源 | 不可把馬達電源正極接到 3V3、VDD 或 GPIO |
| VMOT 旁的 GND | 外接馬達電源負極 | 馬達回流直接接電源負極 |
| 1A、1B | 同一組線圈的兩端 | 斷電並將馬達與驅動器分離後，用電阻檔找出導通的一對 |
| 2A、2B | 另一組線圈的兩端 | 不要依線色猜測配對 |

- **電源與限流**　依 [Pololu A4988 接線及限流說明](https://www.pololu.com/product/1182) 核對模組額定電壓和散熱能力。該板的 VMOT 規格為 8–35 V。靠近每片驅動板的 VMOT 與 GND 並聯至少 47 µF 的電解電容，正極接 VMOT，負極接 GND，耐壓須高於供電電壓。三軸共用電源時要能供應三軸同時運轉的電流。
- **首次通電前**　先查馬達額定每相電流、模組上的感測電阻及板卡可承受的連續電流，再依模組說明設定限流。A4988 的關係式為 `VREF = 8 × I_MAX × R_CS`。電流用 A，感測電阻用 Ω。板卡的感測電阻可能不同，請勿直接照抄 Z 軸的 VREF。
- **重置期間**　若模組沒有提供偏壓，建議 ENABLE 外接 10 kΩ 上拉至 3V3，STEP、DIR 各用 10 kΩ 下拉至 GND，避免 MCU 尚未初始化時訊號浮接。控制腳的行為見 [A4988 資料表](https://www.pololu.com/file/0J450/A4988.pdf)。

## 左右限位

| 開關 | 常開接點 NO | 共用端 COM | 壓下時禁止 |
|---|---|---|---|
| 左 | A2 / PA4 | GND | `LEFT`、負的 `XSTEP` |
| 右 | A3 / PB0 | GND | `RIGHT`、正的 `XSTEP` |

兩個輸入都開啟內部上拉。程式會在啟動前及每個 STEP 脈衝的下降緣讀取前進方向的開關。撞到該端限位會停止 X 軸脈衝，另一方向仍可退出。限位開關要在機械硬止點之前觸發，並預留慣性與偵測延遲的距離。

**未接開關或常開線路斷線時，程式會讀到放開，沒有該端保護。** 改用常閉 NC 接點時，將 [main.h](../Core/Inc/main.h) 對應的 `X_LIMIT_LEFT_PRESSED_STATE` 或 `X_LIMIT_RIGHT_PRESSED_STATE` 改成 `GPIO_PIN_SET`，重新編譯、燒錄並確認狀態。

## 第一次試車

1. 在 STM32CubeIDE 選 Gantry，按 **F5** 重新整理，確認 `Core/Src` 包含 `x_motor.c`、`y_motor.c` 和 `stepper_motion.c`，再執行 **Build Project**。將程式燒錄至 NUCLEO-F446RE。新檔案由 CubeIDE 自動納入，無須手改 Debug 目錄的 makefile。
2. 用 ST-LINK 虛擬串列埠連線。USART2 設定為 **115200、8N1、無流量控制**，結尾用 CR 或 LF。啟動後 X 軸保持停用，直到收到有效移動命令。
3. 先輸入 `STATUS`。分別按住左、右開關，再送一次 `STATUS`。確認對應的 `LEFT(PA4)` 或 `RIGHT(PB0)` 變成 `PRESSED`，放開應顯示 `RELEASED`。
4. 讓滑台位於行程中間，清空行進路徑，確認可立即切斷驅動電源。先送 `XSTEP 1`，等 `X MOVE COMPLETE` 後再送 `XSTEP -1`。每次應顯示 `PULSES=16`。若正數往左，把 [main.h](../Core/Inc/main.h) 的 `X_RIGHT_DIR_HIGH` 改成 `0U`，重新編譯燒錄後複測。
5. 用短行程確認限位能阻擋同向命令且可反向退出，再測試連續移動。沒有安裝並驗證限位前，請避免連續運轉。

| 指令 | 行為 |
|---|---|
| `XSTEP 10` / `XSTEP -10` | 向右 / 左移動 10 個整步，對應 160 個 STEP 脈衝 |
| `X` 或 `X軸啟動` | 以 100 RPM 連續右移，`X-` 可向左啟動。反向前先停止 |
| `LEFT` / `RIGHT` | X 軸連續左移 / 右移 |
| `XSTOP` / `YSTOP` / `ZSTOP` | 立即停止指定軸的脈衝，其他軸繼續運轉 |
| `UP` / `DOWN` / `START` | Z 軸上升 / 下降 / 依上次方向運轉 |
| `停止`、`STOP` 或 `!` | 三軸都停，`!` 不用按 Enter。中文指令使用 UTF-8 |
| `STATUS` / `HELP` | 查三軸狀態與限位 / 列出指令 |

運動開始後，停止指令會停止脈衝並保留保持力矩，驅動器仍可能發熱。**軟體停止無法取代硬體急停。** 三軸可各自同時運轉，未提供同步插補。脈衝數是本次命令的軟體計數，無法偵測失步或當作絕對位置。1.8° 馬達每圈 200 個整步，即 3,200 個脈衝。換算毫米還需要實際螺桿導程或皮帶輪每轉位移。

## 程式介面

[X 軸介面](../Core/Inc/x_motor.h) 與 [X 軸實作](../Core/Src/x_motor.c) 使用獨立的 TIM4 和運動狀態。Y 軸使用 TIM3，Z 軸繼續用 TIM1 與 `Stepper_*` 介面。三軸共用 [計步與加減速程式](../Core/Src/stepper_motion.c)。`Gantry.ioc` 將 PB6 設為開機低電位輸出，`XMotor_Init()` 會在計時器就緒後切換為 TIM4_CH1。請保留 TIM4 給 X 軸使用。

```c
#include "x_motor.h"

/* main.c 已在 MX_GPIO_Init() 後呼叫 XMotor_Init()，
   並在主迴圈呼叫 XMotor_Update()。以下只能在收到移動要求時呼叫一次。 */
HAL_StatusTypeDef result = XMotor_MoveSteps(10);
```

- `XMotor_SetSpeed(X_START_RPM)` 在初始化時設定目標 RPM。起始及連續運轉速度可在 [main.h](../Core/Inc/main.h) 的 `X_START_RPM` 修改。
- `XMotor_Run(X_MOTOR_LEFT)` 或 `XMotor_Run(X_MOTOR_RIGHT)` 啟動連續移動。移動函式皆為非阻塞式，回傳 `HAL_OK` 代表已啟動，`HAL_BUSY` 表示正在運轉，`HAL_ERROR` 表示參數無效或方向被限位擋住。
- `XMotor_IsBusy()`、`XMotor_GetStatus()` 查詢運動與限位，`XMotor_Stop()` 停止 X 軸。不要在每輪主迴圈自動重送移動命令。
