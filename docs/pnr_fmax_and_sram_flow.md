# OpenROAD-flow-scripts (ORFS) Fmax Sweep and FakeRAM45 SRAM Flow

This document describes the Nangate45 post-route timing sweep methodology, FakeRAM45 SRAM macro integration, automated signoff parsing, and KLayout layout snapshot rendering for `FMX-DF Silicon`.

## 1. True Post-Route Fmax Sweep

ADR-0002 established that flattened CMOS2 depth (`ltp -noff`) is:
- `fmx_ultra`: **84** levels (split Stage 1A/1B + 8+8 banked issue)
- `fmx_nano`: **90** levels
- `fmx_pro`: **91** levels

To measure true post-route `Fmax` in ORFS Nangate45 rather than relying on a single relaxed clock target, sweep three clock constraints across tiers:

| Target Label | `clk_period_ns` | Target Frequency | Purpose |
| :--- | ---: | ---: | :--- |
| `p2000` | `2.0` | `500.0 MHz` | Baseline routability & power anchor |
| `p1800` | `1.8` | `555.6 MHz` | Mid-range timing-closure stress point |
| `p1600` | `1.6` | `625.0 MHz` | Upper Fmax ceiling probe |

Effective post-route frequency is computed strictly from post-route setup worst negative slack (`WNS_setup` in `reports/6_finish.rpt`):

```text
T_eff (ns)  = T_clk (ns) - WNS_setup (ns)
Fmax  (MHz) = 1000.0 / T_eff (ns)
```

Both setup (`Path Type: max`) and hold (`Path Type: min`) endpoints are tracked by `scripts/parse_orfs_signoff.py`.

### Generate Config & SDC

```bash
python3 scripts/gen_orfs_config.py \
  --top fmx_ultra \
  --clk-period-ns 1.6 \
  --core-util 40 \
  --verilog-files rtl/fmx_df_family.v \
  --out-dir flow/designs/nangate45/fmx_ultra_p1600
```

Supported `--top` values:
`fmx_nano`, `fmx_pro`, `fmx_ultra`, `fmx_dual_bank_spad`, `fmx_ultra_soc_top`.

## 2. FakeRAM45 SRAM Macro Integration (16 KB / 32 KB)

When placing real 6T SRAM macros (`fmx_dual_bank_spad`, `fmx_ultra_soc_top`), pass `--sram-macros` to `scripts/gen_orfs_config.py`. Built-in aliases map to standard Nangate45 FakeRAM45 macro geometries:

| Alias | Macro Name | Organization | Capacity |
| :--- | :--- | :--- | ---: |
| `8kb` | `fakeram45_2048x32` | `2048 x 32b` | 8 KiB (1 bank) |
| `16kb` | `fakeram45_4096x32` | `4096 x 32b` | 16 KiB |
| `32kb` | `fakeram45_8192x32` | `8192 x 32b` | 32 KiB |

Example for a dual-bank scratchpad or SoC top with explicit instance regex and macro paths:

```bash
python3 scripts/gen_orfs_config.py \
  --top fmx_ultra_soc_top \
  --clk-period-ns 2.0 \
  --core-util 35 \
  --verilog-files rtl/fmx_df_family.v rtl/fmx_dual_bank_spad.v rtl/fmx_ultra_soc_top.v \
  --sram-macros fakeram45_4096x32:.*u_sram_bank0.*:macros/fakeram45_4096x32.lef:macros/fakeram45_4096x32.lib \
                fakeram45_4096x32:.*u_sram_bank1.*:macros/fakeram45_4096x32.lef:macros/fakeram45_4096x32.lib \
  --macro-halo 10 10 \
  --macro-channel 20 20 \
  --out-dir flow/designs/nangate45/fmx_ultra_soc_top
```

This emits:
- `ADDITIONAL_LEFS` and `ADDITIONAL_LIBS` (deduplicated when multiple instances share a macro)
- `MACRO_PLACE_HALO` and `MACRO_PLACE_CHANNEL`
- `PDN_MACRO_CONNECTIONS` connecting `VDD`/`VSS` rails to macro power pins

## 3. Automated Signoff Reporting

Parse one or more ORFS run directories into a consolidated JSON artifact and Markdown comparison table:

```bash
python3 scripts/parse_orfs_signoff.py \
  --run-dir eda-artifacts/fmx_ultra_p2000 \
  --run-dir eda-artifacts/fmx_ultra_p1800 \
  --run-dir eda-artifacts/fmx_ultra_p1600 \
  --json-out eda-artifacts/signoff_summary.json \
  --md-out eda-artifacts/signoff_summary.md
```

Extracted metrics: `clk_period_ns`, `setup_wns_ns`/`setup_tns_ns`, setup critical path startpoint/endpoint, `hold_wns_ns`/`hold_tns_ns`, effective `Fmax`, die/core/stdcell/macro area, utilization, wirelength, DRC count, and power breakdown (`mW`).

## 4. KLayout Layout Snapshot

Inside the ORFS container:

```bash
klayout -zz -r scripts/render_gds_png.py \
  -rd gds=flow/results/nangate45/fmx_ultra/base/6_final.gds \
  -rd out=flow/reports/nangate45/fmx_ultra/base/6_final.png \
  -rd lyp=flow/platforms/nangate45/NangateOpenCellLibrary.lyp \
  -rd width=1600 -rd height=1600
```

## 5. Workflow Integration Snippet

For the coordinator to integrate into the cloud EDA workflow (keep third-party actions pinned to 40-char SHAs with `permissions: { contents: read }`):

```yaml
jobs:
  orfs-fmax-sweep:
    runs-on: ubuntu-latest
    permissions:
      contents: read
    strategy:
      fail-fast: false
      matrix:
        top: [fmx_nano, fmx_pro, fmx_ultra]
        clk_period_ns: ["2.0", "1.8", "1.6"]
    container:
      image: openroad/orfs:latest
    steps:
      - uses: actions/checkout@<PINNED_40_CHAR_SHA>
      - name: Generate ORFS config and SDC
        run: |
          python3 scripts/gen_orfs_config.py \
            --top "${{ matrix.top }}" \
            --clk-period-ns "${{ matrix.clk_period_ns }}" \
            --verilog-files "${PWD}/rtl/fmx_df_family.v" \
            --out-dir "orfs_work/${{ matrix.top }}_p${{ matrix.clk_period_ns }}"
      - name: Run OpenROAD-flow-scripts
        run: |
          cd /OpenROAD-flow-scripts/flow
          make DESIGN_CONFIG="${GITHUB_WORKSPACE}/orfs_work/${{ matrix.top }}_p${{ matrix.clk_period_ns }}/config.mk"
      - name: Parse signoff report
        run: |
          python3 scripts/parse_orfs_signoff.py \
            --logs-dir "/OpenROAD-flow-scripts/flow/logs/nangate45/${{ matrix.top }}/base" \
            --report "/OpenROAD-flow-scripts/flow/reports/nangate45/${{ matrix.top }}/base/6_finish.rpt" \
            --clk-period-ns "${{ matrix.clk_period_ns }}" \
            --label "${{ matrix.top }}_${{ matrix.clk_period_ns }}ns" \
            --json-out "orfs_out/${{ matrix.top }}_${{ matrix.clk_period_ns }}ns.json" \
            --md-out "orfs_out/${{ matrix.top }}_${{ matrix.clk_period_ns }}ns.md"
      - name: Render layout PNG snapshot
        run: |
          klayout -zz -r scripts/render_gds_png.py \
            -rd gds="/OpenROAD-flow-scripts/flow/results/nangate45/${{ matrix.top }}/base/6_final.gds" \
            -rd out="orfs_out/${{ matrix.top }}_${{ matrix.clk_period_ns }}ns_6_final.png" \
            -rd lyp="/OpenROAD-flow-scripts/flow/platforms/nangate45/NangateOpenCellLibrary.lyp"
      - uses: actions/upload-artifact@<PINNED_40_CHAR_SHA>
        with:
          name: "orfs-${{ matrix.top }}-p${{ matrix.clk_period_ns }}"
          path: orfs_out/
```
