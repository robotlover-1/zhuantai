# RES 串口 IAP 升级（APP 侧移植）实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 把 Test_1 应用的 `RES` 命令改造成与 Test_2 一致——写升级标志 `0x0807C000=1` 后软复位，让 0x08000000 处现成 bootloader 进入 YModem 升级；应用整体搬迁到 0x08010000。

**架构：** 镜像 Test_2 已验证的 APP 侧实现：flash 参数模块新增 `UPDATE_FLAG_ADDR` + `write_update_flag()`；`cmd_res()` 在保存参数后写标志再复位；`main()` 把 `SCB->VTOR` 改到 0x08010000 并在启动时清标志；uvprojx 的 IROM/OCR_RVCT4 改为 0x08010000、0x50000。bootloader 复用 `Test_2\bootloader\bootloader.bin`，不修改、不拷贝。

**技术栈：** STM32F407 HAL，MDK-ARM/Keil（ARMCC V5，`C:/Keil_v5`），scatterless 链接，工程语言 C。无单元测试框架——验证靠 Keil 编译 + map 体积检查 + 产 bin。

**规格：** `docs/superpowers/specs/2026-09-06-res-iap-app-side-design.md`（commit `a260741`）

---

## 文件结构

| 文件 | 职责 | 动作 |
|------|------|------|
| `Core/Inc/flash_param.h` | 升级标志地址宏 + `write_update_flag` 声明 | 修改 |
| `Core/Src/flash_param.c` | `write_update_flag()` 实现（追加到文件尾） | 修改 |
| `Core/Src/cmd_handler.c` | `cmd_res()` 写标志后复位（~L397） | 修改 |
| `Core/Src/main.c` | `SCB->VTOR=0x08010000`；启动 `write_update_flag(0)`（L142/L185-186） | 修改 |
| `MDK-ARM/test.uvprojx` | IROM/OCR_RVCT4 基址与容量 | 修改 |
| `MDK-ARM/test.axf` / `test.map` / `test.bin` | 编译产出，验证体积、供 YModem | 生成 |

无新增/删除文件。所有改动相互独立、可在一次提交前逐个编译验证。

---

### 任务 1：flash_param.h 增加升级标志宏与声明

**文件：** 修改 `Core/Inc/flash_param.h`

- [ ] **步骤 1：在 `PARAM_READ` 宏之后插入升级标志宏**

`PARAM_READ` 宏当前在 L50：
```c
/* 从Flash指定偏移读取一个32位值 */
#define PARAM_READ(offset)          (*(__IO uint32_t *)(PARAM_SECTOR_BASE + (offset)))
```
在其后（L51，`External interface` 注释块之前）追加：
```c
/* 固件升级标志 (bootloader握手地址, 对齐F1/Test_2 0x0807C000)
 * 注: 落在参数区Sector7(0x08060000)内, 写1依赖cmd_res先param_save_all整扇区擦除 */
#define UPDATE_FLAG_ADDR            0x0807C000U
```

- [ ] **步骤 2：在 `param_save_all` 声明之后插入函数原型**

当前 L62：
```c
void param_save_all(void);          /* Save all parameters to Flash in one operation */
```
在其后追加：
```c
void write_update_flag(uint32_t val);   /* 固件升级标志: RES写1复位后bootloader进入升级, APP启动写0清除 */
```

---

### 任务 2：flash_param.c 追加 `write_update_flag()` 实现

**文件：** 修改 `Core/Src/flash_param.c`（文件尾，L416 `param_save_all` 结束 `}` 之后）

- [ ] **步骤 1：在文件末尾追加函数**

追加（镜像 Test_2 的 `flash_param.c`）：
```c

/* 固件升级标志写入 (对齐F1/Test_2 0x0807C000, bootloader握手)
 * val=1: RES命令设置后复位, bootloader检测到即进入固件升级模式
 * val=0: APP正常启动清除, 防止下次复位误进升级模式
 * 只编程不擦除: 写1依赖cmd_res先param_save_all整扇区擦除(该地址在Sector7内);
 * 写0由1或0xFF直接编程得到; 值相同则跳过, 减少Flash磨损 */
void write_update_flag(uint32_t val) {
    if (*(__IO uint32_t *)UPDATE_FLAG_ADDR == val) return;

    HAL_FLASH_Unlock();
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, UPDATE_FLAG_ADDR, val);
    HAL_FLASH_Lock();
}
```

- [ ] **步骤 2：Commit（任务 1+2 一起）**

```bash
git add Core/Inc/flash_param.h Core/Src/flash_param.c
git commit -m "feat(iap): add UPDATE_FLAG_ADDR + write_update_flag() (mirror Test_2)"
```

---

### 任务 3：cmd_handler.c 的 `cmd_res()` 写升级标志后复位

**文件：** 修改 `Core/Src/cmd_handler.c`（`cmd_res` 在 L397-402）

- [ ] **步骤 1：在 `HAL_NVIC_SystemReset()` 之前插入 `write_update_flag(1)`**

当前：
```c
void cmd_res(void) /* RES: 串口更新程序 */
{
    writeFlashData = 1;
    param_save_all();
    HAL_NVIC_SystemReset();
}
```
改为：
```c
void cmd_res(void) /* RES: 串口更新程序 */
{
    writeFlashData = 1;
    param_save_all();              /* 先保存参数(整扇区擦除, 升级标志变0xFF) */
    write_update_flag(1);          /* 固件升级标志=1, 复位后bootloader进入升级模式 (对齐F1/Test_2) */
    HAL_NVIC_SystemReset();
}
```

（`cmd_handler.c` 已 include `flash_param.h`，`param_save_all`/`writeFlashData` 均已在用，无需新增 include。）

---

### 任务 4：main.c 搬迁 VTOR 到 0x08010000 并在启动时清升级标志

**文件：** 修改 `Core/Src/main.c`

- [ ] **步骤 1：修改 `SCB->VTOR`（当前 L142）**

当前：
```c
  //SCB->VTOR = FLASH_BASE | 0x10000; 
  SCB->VTOR = FLASH_BASE; 
```
改为：
```c
  SCB->VTOR = 0x08010000U;         /* APP 已搬到 bootloader (0x08000000) 之后 */
```

- [ ] **步骤 2：在参数装载后插入启动清标志（当前 L185-186 之后）**

当前：
```c
	param_load_all();
  if (writeFlashData != 0) param_save_all();
  dcmotor_stop();
```
改为：
```c
	param_load_all();
  if (writeFlashData != 0) param_save_all();
  write_update_flag(0);          /* APP正常启动, 清除固件升级标志 (防普通复位误进升级, 对齐F1/Test_2) */
  dcmotor_stop();
```

- [ ] **步骤 3：Commit（任务 3+4 一起）**

```bash
git add Core/Src/cmd_handler.c Core/Src/main.c
git commit -m "feat(iap): RES writes update flag; APP relocated to 0x08010000 (VTOR) and clears flag at boot"
```

---

### 任务 5：Keil 工程内存区域改为 0x08010000 / 0x50000

**文件：** 修改 `MDK-ARM/test.uvprojx`

- [ ] **步骤 1：把 `<IROM>` 的 StartAddress/Size 从 `0x8000000/0x100000` 改为 `0x8010000/0x50000`**

当前（约 L253-256）：
```xml
              <IROM>
                <Type>1</Type>
                <StartAddress>0x8000000</StartAddress>
                <Size>0x100000</Size>
              </IROM>
```
改为：
```xml
              <IROM>
                <Type>1</Type>
                <StartAddress>0x8010000</StartAddress>
                <Size>0x50000</Size>
              </IROM>
```

- [ ] **步骤 2：把 `<OCR_RVCT4>` 的 StartAddress/Size 同样改为 `0x8010000/0x50000`**

当前（约 L277-281）：
```xml
              <OCR_RVCT4>
                <Type>1</Type>
                <StartAddress>0x8000000</StartAddress>
                <Size>0x100000</Size>
              </OCR_RVCT4>
```
改为：
```xml
              <OCR_RVCT4>
                <Type>1</Type>
                <StartAddress>0x8010000</StartAddress>
                <Size>0x50000</Size>
              </OCR_RVCT4>
```

⚠️ 若此时 Keil IDE 已打开该工程，需先关闭再编译/保存，避免 IDE 用旧内存配置覆盖 uvprojx。

---

### 任务 6：编译、校验体积 ≤320KB、产出 test.bin

**文件：** 生成 `MDK-ARM/test.axf`、`MDK-ARM/test.map`、`MDK-ARM/test.bin`

- [ ] **步骤 1：命令行编译**

先关闭 Keil IDE（防止工程文件冲突），然后从工程根目录运行：
```bash
"C:/Keil_v5/UV4/UV4.exe" -b "C:/Users/28935/Desktop/Test_1/new/MDK-ARM/test.uvprojx" -j0 -o "C:/Users/28935/Desktop/Test_1/new/MDK-ARM/build_iap.log"
```
UV4 返回码：0=无错误无警告，1=有警告，2=有错误。以 build_iap.log 实际内容为准（grep `Error|error:`）。

- [ ] **步骤 2：校验链接通过且代码落在 0x08010000**

```bash
grep -nE "ER_IROM1|Total RO  Size|Total ROM Size" "C:/Users/28935/Desktop/Test_1/new/MDK-ARM/test.map"
```
预期：`ER_IROM1` 基址 `0x08010000`，且代码/数据总和（Load Region 大小）**≤ 0x50000（320KB）**。若超限，停止实现并向用户反馈（需重议 Flash 布局），不要强行继续。

- [ ] **步骤 3：用 fromelf 产出 YModem 用的 test.bin**

先确认 fromelf 路径：
```bash
ls "C:/Keil_v5/ARM/ARMCC/bin/fromelf.exe"
```
然后：
```bash
"C:/Keil_v5/ARM/ARMCC/bin/fromelf.exe" --bin -o "C:/Users/28935/Desktop/Test_1/new/MDK-ARM/test.bin" "C:/Users/28935/Desktop/Test_1/new/MDK-ARM/test.axf"
```
预期：生成 `MDK-ARM/test.bin`（原始二进制，从 0x08010000 起的镜像，可直接作为 YModem 升级包烧到 APP_BASE）。用 `ls -l MDK-ARM/test.bin` 确认存在且大小 >0、与 map 代码量相符。

- [ ] **步骤 4：Commit（若 uvprojx 未被 IDE 覆盖，一并提交改动）**

```bash
git add MDK-ARM/test.uvprojx
git commit -m "build(iap): relocate APP IROM to 0x08010000, cap at 0x50000"
```

> 注：`test.axf/map/bin` 为编译产物，是否纳入版本控制遵循仓库既有 .gitignore 惯例（当前产物文件未纳入）。

---

### 任务 7：人工硬件验收（需真机，操作步骤文档化）

无法在本环境完成（无硬件/无串口）。以下步骤由用户执行，作为实现完成的最终判据：

- [ ] **步骤 1：首次烧录（仅一次，ST-Link/J-Link）**

1. 用 ST-Link 烧 `C:\Users\28935\Desktop\Test_2\bootloader\bootloader.bin` 到 0x08000000。
2. 烧 `MDK-ARM/test.bin` 到 0x08010000。
3. 上电，APP 应正常启动（banner/回显可见，VTOR=0x08010000 生效）。

- [ ] **步骤 2：功能回归**：运动/PID/以太网/急停等既有命令与 IO 不受搬迁影响。

- [ ] **步骤 3：升级验证**

1. PC 串口 UART5 115200 发 `RES`。
2. 预期串口出现 bootloader `BOOT` 提示并进升级模式。
3. YModem 发送新的 `test.bin`。
4. 收完 → bootloader 写 Flash → 跳 APP，`PARA` 确认参数仍在。

---

## 自检

**1. 规格覆盖度：**
- 规格 §4.1/§4.2（宏+声明+实现）→ 任务 1、2 ✔
- 规格 §4.3（cmd_res 写标志）→ 任务 3 ✔
- 规格 §4.4（VTOR + 启动清标志）→ 任务 4 ✔
- 规格 §5（uvprojx 两区域）→ 任务 5 ✔
- 规格 §6（编译 + ≤320KB + test.bin）→ 任务 6 ✔
- 规格 §7/§8/§11（现场流程、硬件测试）→ 任务 7（人工）✔
- 规格 §10 已核查项（无其他 Flash 写入者、无绝对地址依赖）在实现前已完成核查，无需代码任务。

**2. 占位符扫描：** 无 TODO/待定/占位步骤；每步含精确路径与代码。

**3. 类型/标识一致性：** `UPDATE_FLAG_ADDR`、`write_update_flag()` 在任务 1 声明、任务 2 定义、任务 3/4 使用，拼写全一致；uvprojx 两处新值同 Test_2（0x8010000/0x50000）。

**4. 独立可验证性：** 任务 1-4 是纯源码/XML 文本改动，任务 5 后可用一次 Keil 编译整体验证；每个逻辑组均带 commit 点。改动期间若需中途编译验证，可在任务 4 完成后提前执行一次任务 6 步骤 1-2 的编译（非必须）。
