# RES 串口 IAP 升级（APP 侧移植）设计

> 日期：2026-09-06
> 状态：已确认
> 参考：Test_2（同硬件步进电机版）已验证的 `docs/superpowers/specs/2026-08-25-iap-bootloader-design.md` 及其 APP 侧实现

## 1. 背景与目标

Test_1 与 Test_2 为同一自研 F407 控制板的两种应用（仅末端执行机构/控制算法不同），Flash 布局一致。Test_2 已实现完整串口 IAP：发 `RES` 命令 → 保存参数、写升级标志 → 软复位 → 0x08000000 处 bootloader 检测标志为 1 即进入 YModem 升级，之后自动跳转 APP。

Test_1 目前 `RES` 命令（[cmd_handler.c](Core/Src/cmd_handler.c) 的 `cmd_res`）只做「保存参数 + 复位」，**不写升级标志**；应用仍运行在 0x08000000（无 bootloader 预留）。

目标：把 Test_1 改造成与 Test_2 一致——`RES` 触发完整的 bootloader YModem 升级体验，不拆机、不动 BOOT0、参数保留。

**bootloader 已写好并验证**（`C:\Users\28935\Desktop\Test_2\bootloader\bootloader.bin`，两块板硬件相同，直接复用，本次**不修改、不重建**）。

## 2. 采用方案

方案 A：镜像 Test_2 的 **APP 侧**改动（Flash 标志机制 + `cmd_res` + 启动清标志 + 应用搬迁 0x08010000），复用现成 bootloader bin。

- 不改 bootloader、不搬 bootloader 源码进 Test_1（避免重复维护）。
- APP 必须整体从 0x08000000 搬到 0x08010000，否则与 bootloader 地址重叠。

## 3. Flash 布局（不变，与 Test_2 相同）

```
0x08000000  Bootloader (64KB)   Sector0-3   复用 Test_2\bootloader\bootloader.bin
0x08010000  APP (320KB)         Sector4-6   现有工程改链接地址
0x08060000  参数区 (Sector7)     —           升级时 bootloader 不擦
0x0807C000  升级标志 (4B)        —           RES写1 / APP启动清0（本次新增）
0x08080000  (未用)
```

参数区与升级标志同落 Sector7；`param_save_all()` 整扇区擦除会先清 0x0807C000，故 `cmd_res` 必须先 `param_save_all()` 再 `write_update_flag(1)`（写 1 依赖擦除后的 0xFF）。

## 4. 代码改动

### 4.1 flash_param.h（Core/Inc/flash_param.h）

- 新增宏 `#define UPDATE_FLAG_ADDR 0x0807C000U`
- 新增声明 `void write_update_flag(uint32_t val);`

### 4.2 flash_param.c（Core/Src/flash_param.c）

新增 `write_update_flag(uint32_t val)`，实现镜像 Test_2：

```c
void write_update_flag(uint32_t val) {
    if (*(__IO uint32_t *)UPDATE_FLAG_ADDR == val) return;
    HAL_FLASH_Unlock();
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, UPDATE_FLAG_ADDR, val);
    HAL_FLASH_Lock();
}
```

只编程不擦除；写 1 依赖 `cmd_res` 先整扇区擦除，写 0 由 1/0xFF 直接编程得到，值相同跳过以减少磨损。

### 4.3 cmd_handler.c — `cmd_res()`（Core/Src/cmd_handler.c ~L397）

```c
void cmd_res(void) /* RES: 串口更新程序 */
{
    writeFlashData = 1;
    param_save_all();          /* 整扇区擦除→写参数，0x0807C000 回到 0xFF */
    write_update_flag(1);      /* 新增：升级标志=1，复位后 bootloader 进入升级 */
    HAL_NVIC_SystemReset();
}
```

### 4.4 main.c（Core/Src/main.c）

- `SCB->VTOR = FLASH_BASE;` → `SCB->VTOR = 0x08010000U;`（源文件 L142 附近，已有注释掉的 `FLASH_BASE | 0x10000` 佐证意图）
- 在 `param_load_all();` 及其后的 `if (writeFlashData != 0) param_save_all();` 之后插入 `write_update_flag(0);` —— APP 正常启动清标志，防止后续普通复位误进升级模式（对齐 Test_2 L97）。

## 5. Keil 工程配置（MDK-ARM/test.uvprojx）

镜像 Test_2 精确值，两处区域都改：

| 区域 | StartAddress | Size |
|------|--------------|------|
| `<IROM>` | `0x8000000` → `0x8010000` | `0x100000` → `0x50000` |
| `<OCR_RVCT4>` | `0x8000000` → `0x8010000` | `0x100000` → `0x50000` |

作用：把 APP 限制在 Sector4-6（0x08010000–0x08060000），使链接/烧录地址与 bootloader 跳转目标一致，并杜绝代码侵入参数区 Sector7。

## 6. 构建与验证

- 使用本机 Keil（`C:/Keil_v5/UV4/UV4.exe`）命令行编译，确认链接通过、无超区错误。
- 校验 map：ROM 总大小 **≤ 0x50000（320KB）**——关键风险点，Test_1 比 Test_2 多了 LwIP/以太网（启用）/PID 模块。
- 用 `fromelf --bin -o test.bin test.axf` 产出 YModem 发送用的原始镜像（升级产物结构同 Test_2）。

## 7. 现场升级流程（文档层面，不改代码行为）

```
首烧(仅一次, ST-Link): 烧 bootloader.bin@0x08000000
                       → 发 RES 进升级模式 → YModem 发 test.bin
日常: PC(UART5 115200) 发 "RES"
     → APP 保存参数、写升级标志1、软复位
     → bootloader 打印 BOOT 提示并进升级模式
     → 串口工具 Send YModem 选 test.bin
     → 收完 → 擦 Sector4-6 → 写 → 验证 → 清标志 → 跳 APP
     → APP 启动，参数保留
```

## 8. 错误处理与防砖

沿用 Test_2 bootloader 既有行为（本规格不涉及 bootloader 改动）：

| 情况 | 行为 |
|------|------|
| 传输一半断电 | 升级标志保持 1 → 下次上电仍进升级模式 → 重发 |
| CRC 错 | YModem 拒绝该块重传 |
| APP 无效（栈指针/复位向量异常） | bootloader 不跳，留在升级模式 |

## 9. 范围边界（YAGNI）

- 不修改、不重建、不拷贝 bootloader（源码/工程均留在 Test_2）。
- 单区直写、无版本检查、无签名/加密、无写保护 —— 与 Test_2 相同。
- 不改动 Test_1 的电机/PID/以太网等既有逻辑。
- 不修改使用手册的 `RES` 描述（对操作者仍是「发 RES 进串口升级」）。

## 10. 风险与注意

| 项 | 说明 |
|----|------|
| 已部署的 Test_1 设备 | 现跑在 0x08000000；需 ST-Link 重烧一次（bootloader + 新 test.bin@0x08010000），之后日常才走串口升级 |
| APP 体积上限 320KB | 待编译实测；若超限需另行调整 Flash 布局（届时重新设计） |
| 其他 Flash 写入 | 已核查 `flash_save_param`/`STMFLASH_*` 均无调用点，无地址冲突 |
| 向量表 | 应用搬迁后由 main.c `SCB->VTOR = 0x08010000` 在 HAL_Init 前设置；scatterless 下向量表天然置于加载区起点 0x08010000 |

## 11. 测试计划

1. 编译通过；map 显示 ROM ≤ 320KB。
2. ST-Link 烧 bootloader.bin@0x08000000 + test.bin@0x08010000，上电 APP 正常跑（VTOR 生效）。
3. 发 `RES` → 串口出 bootloader BOOT 提示 → YModem 发新 test.bin → 成功 → 跳 APP。
4. 升级完成后 `PARA` 确认参数仍在（Sector7 未被 bootloader 触碰）。
5. 升级一半中止 → 断电重启 → 仍进升级模式可重试。
6. 升级后既有功能（运动/PID/以太网/急停等）不受影响。
