# Gantry 三軸接線與 Y 軸試車

## 開機與終端機操作

開機後三軸都不送 STEP 脈衝。用 **USART2，115200、8N1、無流量控制** 連線。每次輸入一行後按 Enter（CR 或 LF），中文指令請用 UTF-8。看到 `Gantry ready. STOPPED` 就可以下指令。若開啟終端機時已經開機，可輸入 `HELP` 或 `STATUS`。

| 啟動指令 | 預設方向 | 反向啟動 | 轉速 | 只停止該軸 |
|---|---|---|---|---|
| `X` 或 `X軸啟動` | 右 | `X-` 往左 | 直接以 100 RPM 運轉 | `XSTOP` 或 `X軸停止` |
| `Y` 或 `Y軸啟動` | 前 | `Y-` 往後 | 直接以 100 RPM 運轉 | `YSTOP` 或 `Y軸停止` |
| `Z` 或 `Z軸啟動` | 上 | `Z-` 往下 | 2 RPM 起步，加速至 150 RPM | `ZSTOP` 或 `Z軸停止` |

**全部停止**可輸入 `STOP` 或 `停止` 再按 Enter，也可按 `!`，不需 Enter。各軸可同時運轉，啟動新軸不會停止已在運轉的軸。反向前先停止該軸。同一軸運轉中重複下啟動指令會回報 `BUSY`。

觸發前進方向的限位時，只停該軸。放開開關不會自動重啟，必須重新下指令。若開機時已壓到右限位，`X` 會被擋下，可用 `X-` 往左退出。其他軸同理。停止後驅動器保持原本的使能狀態。

起始轉速在 [main.h](../Core/Inc/main.h) 的 `X_START_RPM`、`Y_START_RPM`、`Z_START_RPM` 設定。X、Y 連續運轉使用同一軸的起始轉速作為目標，Z 軸的目標為 `Z_TARGET_RPM`。以 1.8°、1/16 微步計算，100 RPM 對應每個 STEP 週期 187.5 µs。這是指令轉速，未使用編碼器回授。

## 排針對照

NUCLEO-F446RE 兩側的長排針是 **CN7、CN10**。例如 `CN10-4` 是 CN10 的第 4 腳，對應 PC6。請依板上第 1 腳標記定位。Arduino 與 Morpho 接頭上同名的 GPIO 相通，原本接好的 X、Z 不必移線。

![三軸 Morpho 排針位置圖](gantry-cn7-cn10.svg)

| 訊號 | X 軸 | Y 軸 | Z 軸 |
|---|---|---|---|
| STEP | CN10-17 · PB6 · D10 | **CN10-4 · PC6** | CN10-23 · PA8 · D7 |
| DIR | CN10-19 · PC7 · D9 | **CN10-2 · PC8** | CN10-21 · PA9 · D8 |
| ENABLE | CN10-33 · PA10 · D2 | **CN10-6 · PC5** | CN10-25 · PB10 · D6 |
| 限位開關 | 左 CN7-32 · PA4 · A2 | 前 CN7-1 · PC10 | 上 CN7-28 · PA0 · A0 |
| 限位開關 | 右 CN7-34 · PB0 · A3 | 後 CN7-2 · PC11 | 下 CN7-30 · PA1 · A1 |
| MS1、MS2、MS3 | 全接 3V3 | 全接 3V3 | 依序接 CN10-27 · PB4、CN10-29 · PB5、CN10-31 · PB3 |
| STEP 計時器 | TIM4_CH1 | TIM3_CH1 | TIM1_CH1 |

對照 [ST UM1724 圖 24、表 29](https://www.st.com/resource/en/user_manual/um1724-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf#page=59) 及 [STM32F446 資料表 AF 對照表](https://www.st.com/resource/en/datasheet/stm32f446re.pdf#page=60)。Z 軸的 PB3 已接 MS3，請保留給馬達控制。X、Y 驅動板各自固定 1/16 微步，Z 軸由韌體設定 1/16 微步。

## ENABLE 怎麼接

**建議照表將每片 A4988 的 ENABLE 分別接到自己的 GPIO。** [A4988 資料表第 10 頁](https://www.pololu.com/file/0J450/A4988.pdf#page=10) 說明此腳低電位啟用，高電位關閉線圈輸出。ENABLE 不會切斷 VMOT。

- 使用本版接線時，X、Y 在開機初始化後處於停用狀態，各自收到有效移動命令才會啟用。Z 軸沿用原程式，初始化完成後即啟用。馬達停止或碰到限位後，程式停止發送 STEP，已啟用的驅動器繼續通電保持，仍會發熱。
- 若需要 X 或 Y 上電就一直啟用，可在**斷電後**把該片驅動器的 ENABLE 固定接 GND，對應的 MCU 腳保持不接。這樣就沒有開機停用或軟體控制使能的功能。**絕對不要把同一個 ENABLE 同時短接 GND 和 GPIO，也不要將三個 GPIO 輸出短接。**
- 避免讓 ENABLE 懸空。若模組沒有適當偏壓，可在 X、Y 各自的 ENABLE 與 3V3 之間加 10 kΩ 上拉電阻，讓 MCU 重置時預設停用。STEP、DIR 可各用 10 kΩ 下拉至 GND。
- 關閉輸出或斷電會失去電氣保持力。垂直 Z 軸有下墜風險，應先妥善支撐或機械鎖定負載。軟體停止無法取代硬體急停。

## Y 軸接線

預設採第三片 A4988 和一顆四線雙極步進馬達，步距角 1.8°，起步和連續運轉均為 100 RPM。接線或插拔馬達前請先固定負載、切斷馬達電源與 USB，等電容放電。

![Y 軸 A4988 接線及限位開關](y-motor-wiring.svg)

1. CN10 同一欄的 **2、4、6** 腳依序接 DIR、STEP、ENABLE。邏輯電源 VDD 接 CN7-16 的 3.3 V。MS1、MS2、MS3、RESET、SLEEP 也都接 3.3 V。邏輯 GND 可接 CN10-9。
2. VMOT 接符合模組規格的外部直流電源正極，旁邊的 GND 直接回電源負極，並和 Nucleo 共地。馬達電流不可經過 Nucleo 排針。每片驅動器的 VMOT、GND 旁各並聯至少 47 µF 電解電容，正極接 VMOT，耐壓高於供電電壓。先按馬達額定相電流、板上感測電阻與散熱能力設定限流。若三軸共用電源，需能供應同時運轉的電流。參考 [Pololu A4988 供電及限流說明](https://www.pololu.com/product/1182)。
3. 斷電並將馬達與電路分離，用電阻檔找出兩對線圈。同一對接 1A、1B，另一對接 2A、2B。
4. 前限位 NO 接 CN7-1，後限位 NO 接 CN7-2，兩個 COM 各接 GND，例如 CN7-19、CN7-20。預設內部上拉，按下接地。改用常閉 NC 時，將 [main.h](../Core/Inc/main.h) 中對應的 `Y_LIMIT_FRONT_PRESSED_STATE` 或 `Y_LIMIT_BACK_PRESSED_STATE` 改為 `GPIO_PIN_SET` 後重新編譯燒錄。

## 試車與指令

1. 使用三軸韌體 `Gantry-XYZ.hex`，或在 STM32CubeIDE 按 F5 重新整理後編譯燒錄。舊的 `Gantry-XZ` 沒有 Y 軸功能。USART2 使用 **115200、8N1、無流量控制**，每行以 CR 或 LF 結尾。
2. 送 `STATUS`，分別按住前後限位再查詢。確認只有對應的 `FRONT(PC10)`、`BACK(PC11)` 顯示 `PRESSED`。常開接點未接或斷線時會顯示 `RELEASED`，該端沒有行程保護。
3. 清空路徑，讓滑台位於中間。先送 `YSTEP 1`，完成後再送 `YSTEP -1`。預設正數往前、負數往後，每次一個整步應回報 `PULSES=16`。若實際方向相反，修改 [main.h](../Core/Inc/main.h) 的 `Y_FRONT_DIR_HIGH` 為 `0U`，重新燒錄確認。計數代表已送出的脈衝，無法確認實際位置或偵測失步。
4. 以短行程確認限位能阻擋同向命令、允許反向退出，再使用連續運轉。程式在啟動前及每個脈衝下降緣檢查對應開關，安裝位置須預留停止距離。

| 指令 | 功能 |
|---|---|
| `FRONT` / `BACK` | Y 向前 / 向後連續運轉，反向前先送 `YSTOP` |
| `YSTEP 10` / `YSTEP -10` | Y 向前 / 向後 10 個整步，共 160 個脈衝 |
| `LEFT` / `RIGHT` / `XSTEP n` | X 向左 / 向右 / 移動指定整步 |
| `UP` / `DOWN` / `START` | Z 上升 / 下降 / 沿上一次方向繼續 |
| `XSTOP` / `YSTOP` / `ZSTOP` | 僅停止指定軸 |
| `停止`、`STOP` 或 `!` | 三軸都停止發送脈衝，`!` 不需 Enter |
| `STATUS` / `HELP` | 查三軸狀態、脈衝與限位 / 指令列表 |

[Y 軸介面](../Core/Inc/y_motor.h) 和 [Y 軸實作](../Core/Src/y_motor.c) 與 [X 軸模組](x-motor.md) 共用加減速與計步程式。三軸各有獨立的計時器及狀態，可同時運轉，未實作同步插補。`Gantry.ioc` 使 PC6 開機維持低電位，`YMotor_Init()` 會在 TIM3 就緒後將 PC6 切換至 AF2。
