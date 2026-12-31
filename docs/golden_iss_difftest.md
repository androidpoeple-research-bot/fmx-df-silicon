# Golden ISS 与 Verilog-2005 Difftest 使用指南

本文档说明如何使用 `tools/fmx_iss.py`（FMX-DF `v2026.12.31-isa1.1` / `ISA 1.1.0` 零依赖 Python 3 参考模型）以及 `tb/tb_fmx_difftest.v`（参数化 Verilog-2005 自检 Difftest 平台）。

## 1. 运行 Golden ISS 自检

```bash
python3 -m py_compile tools/fmx_iss.py
python3 tools/fmx_iss.py --self-test
```

自检覆盖：
- 全部 36 条 ISA v1.1 指令（基础 13 条 + `OP_ALU_EXT` 13 条 + `OP_LUI` 1 条 + `OP_BITI` 4 条 + 6 路分支 `BNE/BEQ/BLT/BGE/BLTU/BGEU`）。
- `r0` 双模式验证：默认 `r0_hardwired=False` 与 `rtl/fmx_df_family.v` 位精确一致（`r0..r31` 均为可读写的通用寄存器，复位为 0）；可选 `--r0-hardwired` 用于验证严格零寄存器语义。
- `OP_DIV` 除零行为：与 RTL 一致（除数为 0 时强制替换为 1，返回被除数且不触发异常）。
- `OP_LOAD` / `OP_STORE` 越界保护：`addr >= arena_limit` 时锁存 `trap_oob=1` 并停止后续提交。
- `FP32` `FADD`/`FMUL` 行为级位精确建模。
- 5 组固定种子随机指令流（总计 1100 条指令）确定性复现检查。

## 2. 生成随机 Fuzz 指令流与 Difftest 向量

安全访存模式（不会触发越界 trap，默认固定 `r31=0` 作为基址）：

```bash
python3 tools/fmx_iss.py --gen-rand --seed 42 --count 128 --arena-limit 256 \
    -o /tmp/fuzz_safe.hex --emit-difftest-hex /tmp/fuzz_safe_golden.hex
```

越界触发模式（用于测试 `trap_oob` 锁存）：

```bash
python3 tools/fmx_iss.py --gen-rand --seed 7 --count 64 --arena-limit 64 --oob \
    -o /tmp/fuzz_oob.hex --emit-difftest-hex /tmp/fuzz_oob_golden.hex
```

对已有 `.hex` 文件计算黄金结果（`--linear` 表示按顺序线性喂入分支指令，不跳转 PC）：

```bash
python3 tools/fmx_iss.py /tmp/fuzz_safe.hex --arena-limit 256 --linear
```

输出字段说明：
- `retired`：已提交非 `NOP` 指令总数（与 RTL `retired_cnt` 一致）。
- `trap_oob`：是否触发 `arena_limit` 越界 trap。
- `st_count`：有效提交的 `STORE` 次数。
- `st_checksum`：对每次提交的 `(addr[15:0], wdata[31:0])` 计算的 32 位 FNV-1a 校验和（初值 `0x811C9DC5`，素数 `0x01000193`）。

## 3. 运行 Verilog-2005 Difftest

`tb/tb_fmx_difftest.v` 不依赖 C++ DPI，支持 `TIER=0`（Nano）、`TIER=1`（Pro）、`TIER=2`（Ultra）。

### Icarus Verilog

```bash
iverilog -g2005 -Ptb_fmx_difftest.TIER=0 -o /tmp/sim_diff_nano rtl/fmx_df_family.v tb/tb_fmx_difftest.v
vvp /tmp/sim_diff_nano
```

### Verilator

```bash
verilator --binary -Wno-fatal -GTIER=2 rtl/fmx_df_family.v tb/tb_fmx_difftest.v --top-module tb_fmx_difftest
./obj_dir/Vtb_fmx_difftest
```

预期输出示例：

```text
DIFFTEST PASS [TIER=0]: retired=32 trap_oob=0 stores=5 checksum=0xB5CB9F19
```
