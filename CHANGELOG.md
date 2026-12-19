# 更新日志 Changelog

本项目遵循 [语义化版本](https://semver.org/lang/zh-CN/)。0.x 阶段功能面仍在
快速补齐，标注为 **partial（部分实现）** 的系数与功能请勿在未经复核的情况下
用于正式工程设计——界面与报告中均有标注，且系数均可在 GUI 中修改。

This project follows [Semantic Versioning](https://semver.org/). During 0.x
the feature surface is still growing; anything labelled **partial** must be
independently checked before use in real design work. Partial coefficients
are labelled in the UI/reports and are all GUI-editable.

## [Unreleased]

- AI 助手第 2 轮（partial）：分析配置命令 `set_analysis`
  （linear/P-Δ/屈曲/模态/非线性控制/施工阶段时变开关，与类型
  无关字段拒绝）、荷载组合创建/修改/删除、`run_analysis`
  kind（static/nonlinear）；结构化结果摘要（最大位移/层间位移/
  反力合计/内力包络/NG 清单带位置）预览后发送解读，提议修改
  仍预览确认；多步计划（批准后逐步确认，暂停/停止/跳步/撤销
  上一步，最大步数可调，步间不再次询问模型为 partial）；SSE
  流式回复（不支持时回退整段，流式取消中止连接）。安全规则
  不变：密钥仅本地设置、修改必确认、查询自动、上下文可预览。
  注册表与命令计数不变（129/234/164，302 条命令）。

- GUI 优化 G4（真机适配，代码侧准备）：窗口位置/最大化状态持久化
  （还原几何单独保存，明显屏外位置自动移回）；修复界面字号
  125% 下窗口逐次重启变小（几何按原生点存取）；View Options
  显示缩放读数（系统缩放 × 界面字号）；中文输入法组字时
  Enter/Esc 不触发命令面板/对话框/开始页动作；文件对话框起始
  目录回退到现存上级目录；设置文件损坏时保留 `.bak` 备份并可
  恢复，窗口/面板几何手改极端值钳制。注册表与命令计数不变
  （129/234/164，302 条命令）。Windows 真机项见合并验收脚本。

- GUI 优化 G3（视口交互）：建模态悬停预选高亮（淡色描边）+ 一行
  实体提示（类型/ID/坐标/截面/材料/板厚，结果悬停值优先）；
  拾取半径可调（默认 12 px，4–24，持久化，节点绝对优先不变）；
  选择类型过滤（节点/构件/板/实体，作用于点击与框选/多边形，
  视口指示、重启恢复全开）；视口光标反馈（手型/十字/抓取）；
  框选实时模式标签与将选计数（节流，大模型降级）；缩放至选择集
  （Shift+F + Ribbon/命令面板/右键菜单，无选择禁用，命令
  301 → 302）；快捷键单一绑定表生成视口帮助行与手册第 9 章
  核对（冲突/元数据单测），对话框 Enter 确认主按钮（无文本
  编辑焦点时）。注册表计数不变（129/234/164）。

- GUI 优化 G2（统一设计语言）：核实状态徽标（部分/未核实/已核实/
  已核实（次级），语义色 + 悬停来源，Ribbon 圆点同色）；对话框
  footer 统一（左对齐、应用→关闭 / 确定→应用→取消、主按钮强调色、
  Esc 关闭，修正移动荷载对话框按钮顺序）；界面字号四档
  （90%/100%/110%/125%，显示选项中切换、持久化）与字号阶梯装入
  样式；对话框宽度三档定版（460/620/680，640 并入 620）、NG 红
  随主题、重置/数值行/系数表等共享组件收编。命令与注册表计数
  不变（301 条命令、129/234/164）。

- GUI 优化 G1（导航与首页）：启动开始页（新建/打开/最近文件/示例模型/
  向导/AI/手册，可关闭、Ribbon 首页重开，最近文件上限可调）；命令面板
  拼音首字母搜索、收藏（★）与最近使用、Ribbon 位置与实现状态徽标；
  Ribbon 页签按建模→荷载→分析→设计→结果→工具工作流分组（命令不增减）；
  状态栏补未保存标记与求解器后端。301 条命令全部可达。

- 非线性深化：集中塑性铰（骨架可编辑）、荷载/位移/弧长三控制、
  间隙/接触迭代、非线性施工阶段状态传递。
- 网格深化：自由三角形网格（多边形+孔洞、尺寸场、加密区）、
  光顺/质量优化、ZZ 指标自适应加密。
- 用户手册：docs/ 中文手册与 partial 用户版清单。
- AI 助手（第 1 轮，partial）：OpenAI 兼容 API（OpenAI / DeepSeek /
  通义千问 / Kimi / Ollama 预设），模型摘要上下文可预览，类型化命令
  批次预览确认后原子应用（一步撤销），查询自动执行；密钥仅存本地
  设置（明文，见手册第 11 章）。无流式输出、无多步规划。

- 更新提示（仅提示、不自动下载）：启动时每天至多一次向 GitHub 查询最新
  版本号，发现新版在 Ribbon 下方显示横幅（打开下载页 / 稍后提醒 / 跳过
  此版本）；About 对话框与命令面板可手动检查、可关闭自动检查。仅发送
  一次 GitHub API 请求，无遥测。

- Windows 安装包（Inno Setup，当前用户安装、无需管理员权限）：开始菜单/
  可选桌面快捷方式、`.saproject` 文件关联、标准卸载；Release 同时提供
  安装包与便携 zip，均附 SHA256。

## [0.5.0] - 2026-12-15

首个公开发布版。产品定名**雨燕 Apus**（可执行文件 `apus.exe`），此前开发
代号为 section-properties / viewport-poc，仓库名暂不更改。

First public release, named **雨燕 Apus** (`apus.exe`); previously developed
as section-properties / viewport-poc. The repository keeps its old name
for now.

### 发布工程 Release engineering

- 版本号全 workspace 统一为 0.5.0（单一来源 `workspace.package.version`），
  About 对话框显示产品名、版本、git 提交与构建日期。
- 可执行文件改名 `apus.exe`，窗口标题「雨燕 Apus」，嵌入程序化绘制的
  雨燕图标（多尺寸 .ico + 窗口图标）。
- 命令行：`apus [项目.saproject]` 启动即打开项目（拖到 exe 上同理），
  `--version` / `--help` 打印后退出，未知参数忽略。
- Windows 构建静态链接 VC++ 运行时（crt-static），便携包在干净机器上
  无需安装运行时。
- 新增 README、MIT LICENSE、本更新日志；tag `vX.Y.Z` 触发发布流水线，
  产出便携 zip + SHA256 并创建 GitHub Release。
- 项目文件扩展名保持 `.saproject`（与旧文件兼容）；文件关联注册随
  安装包（D2）提供。

### 功能概览 Feature overview（截至 0.5.0 累计）

一款面向桥梁与建筑的结构分析与设计桌面软件，工作流与命令组织参考
MIDAS Civil NX（复刻方向，非官方产品）。命令注册表共 521 项：
128 已实现 / 225 部分实现 / 168 占位。

- **建模**：节点/单元（梁、桁架、板壳、实体）、截面库与 PSC/变截面、
  材料库、楼层/轴网与刚性楼板、桥梁向导（PSC 箱梁、钢-混组合梁）、
  预拱度、边界与刚性连接、荷载工况与组合、移动荷载、施工阶段、
  预应力钢束与损失、徐变收缩。
- **分析**：静力、模态、反应谱、屈曲、P-Δ、时程、Pushover、谐响应、
  几何非线性索单元、自动荷载组合、侧向荷载生成（风/地震）、
  车辆荷载（HL-93 / EN LM1 / AS 5100 等）。
- **设计**：钢结构 GB 50017 / AISC 360 / EC3、混凝土 GB 50010、
  木结构 GB 50005 / EN 1995、钢连接、抗震 GB 50011、PSC 验算
  JTG 3362、钢-混组合桥、SRC 型钢混凝土、板/墙配筋（Wood-Armer、
  冲切）、框架柱计算长度、钢疲劳、加劲肋与局部稳定、裂缝宽度、
  支座/伸缩缝选型。
- **结果与出图**：内力/应力/位移图、变形动画、表格筛选排序与
  CSV/TSV 导出、设计报告（Markdown）、截图与图框、工程量统计。
- **导入导出**：MGT/MCT（方言兼容为 partial，校准暂停中）、DXF、
  IFC4、结果 CSV。
- **界面**：中文默认、中英实时切换；Ribbon + 命令面板；wgpu 渲染
  （DX12/Vulkan/Metal）与 OpenGL 回退；深/浅主题。

### 已知限制 Known limitations

- 大量规范系数为二手来源核对、标注 partial 并可 GUI 修改，待规范
  原文逐项核实；请勿直接用于正式设计出图。
- 挠度验算为逐单元口径（报告中显著标注），非整体挠度。
- MGT/MCT 导入导出未用真实 Civil 样本校准（partial）。
- Windows 真机（真实 GPU、HiDPI、中文输入法）验收进行中。
- Rating（荷载等级评定）明确不做，注册表中标记为延期。

[0.5.0]: https://github.com/yandongqiang/section-properties/releases/tag/v0.5.0
