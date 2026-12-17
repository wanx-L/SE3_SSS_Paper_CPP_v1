百万规模适配最新状态（2026-11-27）：55/55 Release测试通过。
实测SE3叶盒1,048,576、总节点1,198,665；真实显卡绘制1,000,000盒，缓存帧约57.1毫秒（17.5帧/秒）。
同时持有完整空环境分类缓存、树与显示数据时，进程私有内存约465.2 MiB；不是所有复杂场景的固定内存预算。
修改包括分块节点/分页分类、固定上限邻居缓存、1024项旋转LRU、局部SO3查询、增量显示统计、合并快照、28字节显卡实例化绘制。
要研究百万叶，可将上方“盒预算”设2000000或更大；下方“显示上限”独立控制展示，不删除数据。已有JSON预算仍读文件，未擅自覆盖。
详细方法和原始测试范围：docs/百万级规模适配与实测.txt、logs/million_benchmark.json、工作日志.txt。
本次压力测试覆盖百万结构/缓存/实际绘制；复杂MIXED碰撞寻路耗时另计。以下为此前交付记录。

当前交付（2026-11-27）：模块1..8已经连接，C++ SSS寻路与原生可视化可运行。
启动：双击“启动可视化.cmd”，或build/local-msvc/Release/paper_sss_viewer.exe。
快速演示：打开data/demo_detour.json，点开始SSS，PATH后点播放。可导入JSON/OFF/CUBE。
左侧R3与右侧四SO3_hat图册可选盒、细分、控制旋转、精确姿态检查；实际规划旋转切片与手动研究模式区分。
可编辑epsilon/起终点/腿长/预算；显示上限默认200000，可改；显示深度0..64；像素/视锥剔除、批量绘制与播放缓存已实现。
最终Release构建54/54 CTest通过，实际OpenGL测试包含epsilon应用、T/R深度9、机器人绘制和路径位置变化。
限制：原26场景2秒均超时；E4r0.2在60秒/4341节点仍超时，E1e0.2在90秒/10077节点仍超时。这些不是NO-PATH或论文性能复现。
详细操作：docs/可视化使用说明.txt；具体方法与逐文件修改：docs/模块6至8实现与验收.txt、工作日志.txt。
复现实验：tests/run_reproducibility.py；实际日志logs/与runtime_logs/。两个人工演示输入均得到认证PATH。
构建：cmake --preset local-msvc；cmake --build --preset local-msvc-release；ctest --preset local-msvc-release。
本次用户“一次性做完剩下工作”已替代历史逐模块确认要求。以下仅保留历史阶段说明，不是当前能力限制。

============================================================
模块5当前状态（2026-11-27）：PREDICATE_READY，采用论文5.3.3四项查询与D.3边界归约。新增精确单姿态API和FREE/STUCK/MIXED/UNRESOLVED盒分类。
命令：.\build\local-msvc\Debug\paper_sss.exe --classify-cell "..\6DOF_Robot-main\Input\E4r0.2.json" --cell T0,R0,R5,T3
该命令是研究选盒分类；没有运行寻路。模块6..8仍未实现。方法、实际修改、退化分支及性能限制见docs/模块5原拆分实现与验证.txt。
以下保留各阶段历史记录；IN_PROGRESS及“尚缺完整查询”的描述已由本次交付更新。

模块5阶段更新（2026-11-27）：IN_PROGRESS。已实现精确线性特征距离、球/胶囊体分离、按几何定义修正的切锥参数和障碍内外检查；完整footprint碰撞与软分类尚未完成。
新命令：.\build\local-msvc\Debug\paper_sss.exe --inspect-obstacles "..\6DOF_Robot-main\Input\E4r0.2.json"
输出只含障碍几何与起终点平移锚点位置，不是机器人姿态碰撞结果。46/46回归测试通过。方法见docs/模块5基础实现与阶段验证.txt；实现路线提案仍待确认。

当前状态更新（2026-11-27）：模块4=FOOTPRINT_READY，模块5..8未实现。
可检查精确三球凸包：.\build\local-msvc\Debug\paper_sss.exe --inspect-footprint "..\6DOF_Robot-main\Input\E4r0.2.json" --cell T0,R0,R5,T3
--cell是手动研究选盒，不是SSS搜索轨迹。当前仍不检测碰撞、不寻找路径、不打开窗口。
模块4详细公式、祖先求交语义、测试与限制：docs/模块4方法与验证.txt；42/42测试及原26输入的52次footprint检查通过。下文为历史交付说明。

当前状态（2026-11-27）：模块1/2及模块3图册、细分、邻居拓扑已实现；模块4..8未实现。
新增命令：.\build\local-msvc\Debug\paper_sss.exe --inspect-rotation "..\6DOF_Robot-main\Input\E4r0.2.json"
该命令只给出起终点旋转的可靠区间与图册信息；不能寻找路径、检测碰撞或打开窗口。
模块3具体方法、未决情况、限制与验证见docs/模块3方法与验证.txt。下文保留历次交付记录。

SE3 SSS Paper C++ v1 — 模块1交付
位置：D:\刘严烁\keyanxunlian\SE3_SSS_Paper_CPP_v1
这是独立的C++17工程；没有调用旧Python工程、roadmap、A*或手工通路。
当前只实现构建与模块状态查询，不读取场景、不规划路径、不检测碰撞、不打开可视化窗口。

本机构建（在此目录的PowerShell中）：
cmake --preset local-msvc
cmake --build --preset local-msvc-debug
ctest --preset local-msvc-debug
.\build\local-msvc\Debug\paper_sss.exe --status
.\build\local-msvc\Debug\paper_sss.exe --check-dependencies

本机配置：Visual Studio 18 2026/x64；MSVC 19.51.36260.0；Windows SDK 10.0.26100.0；Eigen 3.4.0源码头文件位于D:/eigen-3.4.0。
CMakeUserPresets.json保存本机路径，已列入.gitignore。迁移电脑时修改本机预设；ninja-debug预设需在已有C++编译环境中使用，本次未验证Ninja构建。

可视化依赖尚未验证。参考工程libigl/libigl.cmake仅声明下载v2.5.0，没有完整源码。
PAPER_SSS_ENABLE_VIEWER_DEPS=ON将要求PAPER_SSS_LIBIGL_SOURCE_DIR指向完整本地源码并配置igl::glfw；没有提供时明确配置失败，不自动联网或修改旧工程。
默认关闭此检查不表示可视化已可用。

详细依据与待实现内容：docs/实现规范.txt、docs/论文对应清单.tsv。
详细开发日志：工作日志.txt；实际构建输出：logs/。
每个后续模块开始前需用户单独确认，模块1确认不授权后续模块编写。

模块2已完成（2026-11-27）：输入与拓扑检查
当前可执行文件新增：
.\build\local-msvc\Debug\paper_sss.exe --inspect-input "..\6DOF_Robot-main\Input\E4r0.2.json"
.\build\local-msvc\Debug\paper_sss.exe --inspect-input "..\6DOF_Robot-main\Input\E1e0.2.json" --epsilon 0.125 --max-boxes 400000
输出为输入检查JSON，不是路径结果。--scene仍未支持，规划器尚未实现。
方法与限制：docs/模块2方法与限制.txt。构建与31项CTest见logs/module2_build.txt及module2_ctest.txt；26个真实场景报告见logs/module2_inputs/，汇总见module2_reference_inputs.json。
上文模块1“没有输入读取”描述是历史交付状态；现在模块2=INPUT_READY，3..8仍NOT_IMPLEMENTED。
