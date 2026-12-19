# 术语表（MIDAS Civil 中文版 / JTG 规范用语）

目标：把 Midas Civil NX 复刻软件（桥梁结构分析，Rust/egui）的界面英文翻译成简体中文。用户是中国桥梁工程师，按 MIDAS Civil 中文版和 JTG 规范习惯用语。

## 通用规则
- 简洁，像软件界面而不是句子翻译。按钮用动词（应用、确定、取消、关闭、删除、添加、修改、重置为默认值）。
- 保留：单位（kN, m, MPa, kN·m, mm², °C）、符号和公式（σcon, fpk, ξb, μ, φ, Ec, A's, Iy, Δ, ≤）、规范编号和条文号（JTG 3362-2018 §7.1.5、表 6.2.2、附录 C、GB/T 706-2016 Annex A → 附录 A 可译）、数值、文件扩展名、型号/牌号（Q345、C50、HRB400、I20a）、方法名缩写（SRSS, CQC, ULF 可写“未知荷载系数(ULF)”, P-Delta, NNLS, LDP, FEM, GCS, UCS, PSC, DB）。
- 格式占位符 `{}`、`{:.3}`、`{name}`、`{e}`、`{0}`、`{{`、`}}` **必须原样保留，并且全部占位符的出现顺序与英文相同**（中文语序可以调整周围文字，但占位符的先后顺序不能变）。
- 换行 `\n` 原样保留；开头/结尾的空格、冒号、省略号“…”、项目符号、箭头保持对应位置（英文冒号“:”可改为中文“：”，但若后接占位符/数值，保持紧凑）。
- 若是内部标识符、键名、文件名、调试信息、纯代码、或不应翻译的名称（如 “Lanczos”、“Bažant”、人名、规范名单独出现“JTG D60-2015”），输出 "="（表示保持英文）。
- 不确定的专业术语：给出最可能的译法，并在 `note` 字段写 "unsure"。

## Civil NX 菜单（选项卡）
File 文件 · Project 项目 · View 视图 · Structure 结构 · Node / Element 节点/单元 · Properties 特性 · Boundary 边界 · Load 荷载 · Analysis 分析 · Results 结果 · Pushover Pushover分析 · Design 设计 · Rating 承载能力评定 · Apps 应用 · Query 查询 · Tables 表格 · Tree Menu 树形菜单 · Works 工作 · Group 组 · Message Window 信息窗口 · Table 表格 · Problems 问题 · Solver Log 求解日志 · History 历史 · Output 输出 · Inspector 属性 · Command palette 命令面板

## 常用术语
node 节点；element 单元；member 构件（梁单元可称“单元”）；beam 梁；truss 桁架；cable 索；tension-only 只受拉；compression-only 只受压；support 支承/约束；fixed 固结；pinned 铰接；roller 滑动；spring 弹性支承；point spring 节点弹性支承；general spring 一般弹性支承；elastic link 弹性连接；rigid link 刚性连接；master/slave 主节点/从属节点；beam end offset 梁端刚域；beam end release 梁端约束释放；node local axis 节点局部坐标轴；support settlement / specified displacement 支座强制位移；
material 材料；section 截面；section properties 截面特性；PSC 预应力混凝土（PSC截面）；tapered section 变截面；tapered section group 变截面组；Value 数值；User 用户；DB 数据库；torsion constant J 抗扭惯性矩 J；area 面积；moment of inertia 惯性矩；centroid 形心；elastic modulus 弹性模量；Poisson's ratio 泊松比；density 容重/密度（kg/m³ 用密度）；thermal coefficient 线膨胀系数；time dependent material 时间依存性材料；creep 徐变；shrinkage 收缩；compressive strength development 抗压强度发展；notional thickness 理论厚度；relative humidity 相对湿度；
load case 荷载工况；static load case 静力荷载工况；load combination 荷载组合；envelope 包络；self weight 自重；nodal load 节点荷载；beam load 梁单元荷载；trapezoidal 梯形；temperature load 温度荷载；system temperature 系统温度；element temperature 单元温度；temperature gradient 温度梯度；beam section temperature 梁截面温度；nodal mass 节点质量；loads to masses 荷载转换为质量；
eigenvalue analysis 特征值分析；mode shape 振型；frequency 频率；period 周期；participation 振型参与质量；response spectrum 反应谱；spectrum function 反应谱函数；buckling 屈曲分析；buckling factor 临界荷载系数；P-Delta P-Delta分析；Lanczos 兰索斯法；subspace iteration 子空间迭代法；Sturm check Sturm序列检查；
moving load 移动荷载；moving load code 移动荷载规范；lane 车道；traffic lane 车道；vehicle 车辆；moving load case 移动荷载工况；impact factor 冲击系数；influence line 影响线；influence surface 影响面；moving load tracer 移动荷载追踪器；lane load 车道荷载；concentrated load 集中荷载；multi-lane reduction 多车道横向折减；longitudinal reduction 纵向折减；
construction stage 施工阶段；structure group 结构组；boundary group 边界组；load group 荷载组；activation/deactivation 激活/钝化；stage duration 持续时间；additional step 追加步骤；age 龄期；backward analysis 倒拆分析；forward 正装；closure 合龙；camber 预拱度；
tendon 钢束；tendon property 钢束特性值；tendon profile 钢束布置形状；tendon prestress 钢束预应力荷载；prestress loss 预应力损失；jacking 张拉；anchorage slip 锚具变形；friction 摩阻；duct 管道；relaxation 松弛；elastic shortening 弹性压缩；pretension 初拉力（索）；unstressed length 无应力长度；
cable-stayed bridge 斜拉桥；suspension bridge 悬索桥；wizard 建模助手；form-finding 找形分析；unknown load factor 未知荷载系数；cable force tuning 索力调整；constraint 约束条件；objective 目标函数；pylon/tower 塔；deck/girder 主梁；
design 设计；PSC design 预应力混凝土设计（PSC设计）；design parameters 设计参数；design material 设计材料；rebar 钢筋；stirrup 箍筋；bent-up bar 弯起钢筋；flexural capacity 正截面抗弯承载力；shear capacity 斜截面抗剪承载力；crack resistance 抗裂验算；principal tensile stress 主拉应力；principal compressive stress 主压应力；service 使用阶段；construction stage stress 施工阶段应力；crack width 裂缝宽度；deflection 挠度；check position 验算位置；ratio 比值；OK 满足/OK；NG 不满足/NG（表格里可保留 OK/NG）；frequent combination 频遇组合；quasi-permanent combination 准永久组合；characteristic combination 标准组合；fundamental combination 基本组合；
analysis 分析；perform analysis 运行分析；result 结果；reaction 反力；displacement 位移；deformed shape 变形形状；beam force 梁单元内力；moment 弯矩；shear 剪力；axial force 轴力；torsion 扭矩；stress 应力；
status 状态：Implemented 已实现；Partially implemented 部分实现；Not implemented 未实现；Not implemented (planned P7) 未实现（计划 P7）；verified 已核实；verified (secondary) 已核实（次级）；partial 部分；unverified 未核实；
unit system 单位体系；force 力；length 长度；UCS 用户坐标系；GCS 整体坐标系；
Apply 应用；OK 确定；Cancel 取消；Close 关闭；Add 添加；Delete 删除；Modify 修改；Reset 重置；Reset to default 恢复默认值；Undo 撤销；Redo 重做；Select 选择；Show 显示；Hide 隐藏；Copy 复制；Move 移动；Translate 平移；Rotate 旋转；Mirror 镜像；Divide 分割；Merge 合并；Renumber 重新编号；Compact 紧凑编号；
