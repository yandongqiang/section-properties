<p align="center">
  <img src="apps/viewport-poc/assets/logo-horizontal.png" alt="APUS 雨燕" width="520">
</p>

# 雨燕 Apus

面向桥梁与建筑的**结构分析与设计**桌面软件。工作流与命令组织参考
MIDAS Civil NX 的使用习惯（独立复刻，非 MIDAS 官方产品，与 MIDAS 无关）。
中文界面为默认，可实时切换 English；单文件便携运行，无需安装运行时。

> **状态**：0.6.0。命令注册表 558 项中 136 已实现、
> 260 部分实现、162 占位，命令 332 条。标注 **partial** 的规范系数为二手来源核对、
> 均可在 GUI 中修改，**未经复核请勿用于正式工程设计**。详见
> [CHANGELOG](CHANGELOG.md) 的已知限制与
> [用户手册](docs/README.md) / [partial 清单](docs/partial-清单.md)。

## 功能概览

- **建模**：视口直接建模（建模/选择模式、绘制节点/梁/板、工作平面与捕捉），梁/桁架/板壳/实体单元，截面库、PSC 与变截面截面，材料库，
  楼层/轴网/刚性楼板，PSC 箱梁与钢-混组合梁向导，预拱度，边界与刚性
  连接，荷载工况与组合，移动荷载，施工阶段，预应力钢束、徐变收缩。
- **分析**：静力、模态、反应谱、屈曲、P-Δ、时程、Pushover、谐响应、
  索单元几何非线性，自动荷载组合，风/地震侧向荷载生成，
  车辆荷载（HL-93 / EN LM1 / AS 5100 等）。
- **设计**：GB 50017 钢结构、AISC 360、EC3、GB 50010 混凝土、
  GB 50005 / EN 1995 木结构、钢连接、GB 50011 抗震、JTG 3362 PSC
  验算、钢-混组合桥、SRC 型钢混凝土、板/墙配筋与冲切、钢疲劳、
  加劲肋与局部稳定、裂缝宽度、支座/伸缩缝选型。
- **结果**：内力/应力/位移图、变形动画、表格筛选排序、CSV/TSV 导出、
  Markdown 设计报告、截图图框、工程量统计。
- **导入导出**：MGT/MCT（partial，未校准）、DXF、IFC4、结果 CSV。
- **界面**：Ribbon + 命令面板，中英切换，wgpu 渲染（DX12/Vulkan/Metal）
  与 OpenGL 回退，深/浅主题。

## 文档

用户手册（中文）：[docs/README.md](docs/README.md)，含快速入门、建模、
分析、桥梁、建筑设计、网格、导入导出与 [partial 清单](docs/partial-清单.md)。

## 使用

从 [Releases](https://github.com/yandongqiang/section-properties/releases)
下载（Windows 10/11 64 位；已静态链接 VC++ 运行时，干净机器可直接运行）：

- **安装包** `Apus-vX.Y.Z-setup.exe`（推荐）：当前用户安装、无需管理员权限，
  装到 `%LOCALAPPDATA%\Programs\Apus`，带开始菜单快捷方式、可选桌面快捷方式，
  并可把 `.saproject` 文件关联到雨燕 Apus（双击打开）；可在「设置 → 应用」
  中卸载。
- **便携 zip** `Apus-vX.Y.Z-windows-x64.zip`：解压后运行 `apus.exe`，
  不写注册表，适合 U 盘/临时使用。

两者附 `.sha256` 校验文件。

```
apus.exe                  打开空白工程
apus.exe 模型.saproject    启动即打开该项目（把文件拖到 exe 上同理）
apus.exe --version        打印版本
apus.exe --help           打印用法
```

更新提示：启动时每天至多一次向 GitHub 查询最新版本号，发现新版显示
横幅并链接到下载页（不自动下载/安装）；可在 About 对话框关闭自动检查
或手动检查。仅此一次 API 请求，无遥测。

项目文件扩展名 `.saproject`。设置与日志保存在
`%APPDATA%\section-properties\`（沿用开发期目录名，与旧版本兼容）；
Windows 上设环境变量 `NX_CONSOLE=1` 可恢复控制台窗口看实时输出。

## 从源码构建

需要 Rust stable（edition 2024，rust-version 1.85+）。

```sh
cargo build --release -p viewport-poc   # 产物 target/release/apus(.exe)
cargo run   -p viewport-poc            # 直接运行（包名 viewport-poc，产物名 apus）
cargo test  --release --workspace      # 全套测试（较慢，建议按 crate 分开跑）
```

仓库为多 crate workspace：

| crate | 职责 |
|---|---|
| `crates/section-properties` | 截面特性（几何/主轴/翘曲扭转 FEM/塑性/冷弯/抗火） |
| `crates/structural-analysis` | 梁/框架 FEM 求解 |
| `crates/design-codes` | 规范数据与验算（JTG/GB/EN/ASTM 材料与设计） |
| `crates/structural-model` | 模型层、向导、单位/UCS、项目文件格式、分析组装 |
| `crates/nx-i18n` | 中英切换与中文字符串表 |
| `apps/viewport-poc` | 雨燕 Apus GUI（egui/wgpu），产物 `apus` |

发布：推送 tag `vX.Y.Z` 触发 `.github/workflows/release.yml`，在 Windows
上构建 `apus.exe`、打包便携 zip 并创建 GitHub Release。版本号单一来源
为根 `Cargo.toml` 的 `workspace.package.version`。

## 许可

[MIT](LICENSE) © 2026 yandongqiang。第三方字体许可见 [NOTICE](NOTICE)
（Noto Sans SC 子集，SIL OFL 1.1；DejaVu 符号子集）。

---

## English summary

**Apus （雨燕）** is a desktop structural analysis and design application for
bridges and buildings, with a MIDAS Civil NX-style workflow (an independent
re-implementation, not affiliated with MIDAS). Chinese UI by default with a
live English switch; single portable executable, no runtime install needed.

Version 0.6.0: of 558 registered commands, 136
are implemented, 260 partial and 162 placeholders (332 commands). Coefficients labelled
**partial** come from secondary sources, are GUI-editable, and must be
independently checked before use in real design work — see
[CHANGELOG.md](CHANGELOG.md) for known limitations.

Download the portable zip from
[Releases](https://github.com/yandongqiang/section-properties/releases)
and run `apus.exe` (Windows 10/11 x64), or build from source with
`cargo build --release -p viewport-poc` (Rust 1.85+, edition 2024).
Project files use the `.saproject` extension; `apus <file.saproject>`
opens a project at startup. The app checks GitHub once a day for a newer
release and shows a banner linking to the download page (prompt only,
never auto-downloads; toggle in the About dialog; no telemetry).
MIT licensed; bundled font licences in
[NOTICE](NOTICE).
