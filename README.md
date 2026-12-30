# MeArm AutoPad

用 Arduino UNO 和四个 SG90 驱动木质桌面机械臂。主板按 28 个点位搬运、堆叠三个物块。电脑端可以逐点调试、记录角度，也可以在自动运行中申请手柄接管。

**[查看 28 个点位](examples/stacking.csv)**

## 先在电脑上试用

使用带 Tkinter 的 Windows Python。开发时使用 Python 3.14 和 pyserial 3.5。BIGBIG WON AETHER 手柄可通过蓝牙连接电脑，并在 XInput 模式下使用；没有手柄也可用键盘和滑块。蓝牙配对步骤见[接线与校准](docs/setup.md)。

下载并解压整个项目，在项目根目录打开 PowerShell，执行以下命令。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe desktop\MeArm_AutoPad.py
```

用 PyCharm 时，打开整个项目，选上面创建的 `.venv`，运行 [desktop/MeArm_AutoPad.py](desktop/MeArm_AutoPad.py)。同目录的 `MeArm_PyCharm.py` 提供窗口和输入处理，请保留两个文件。未连接主板时，可以预览手动操作和导出点位。

## 接入实机

> **打开串口可能触发 UNO 复位。** 上电时固件会依次启用舵机，随后移向 `90,64,25,20`。首次烧录和连接前，请支撑机械臂，断开舵机电源。安装方向和连杆长度会改变可用行程，先核对[接线与校准](docs/setup.md)。

1. 在 Arduino IDE 安装 **Servo** 库，打开 [MeArm_AutoPad.ino](firmware/MeArm_AutoPad/MeArm_AutoPad.ino)，选择 Arduino Uno 及实际串口，上传后关闭串口监视器。
2. 在电脑端刷新端口并连接，等到显示「主板待机」。按装配情况确认启动路径，再给舵机通电。
3. 先空载逐点检查。第一次点击「逐点」进入该模式，再点一次执行第一个点位。检查整个轨迹后，再在待机状态点「开始自动」。
4. 自动运行时按电脑键盘 **F1**，主板走完当前点位后回位，随后进入人工模式。松开摇杆和扳机，等界面显示「主板人工控制」再操作。**F1 和「终止并回位」都不是紧急断电。**

## 按键速查

| 关节 | UNO 信号脚 | F1 手柄 | F2 键盘 | 默认人工范围 |
| --- | --- | --- | --- | --- |
| 底座 | D11 | 左摇杆左右 | A / D | 0–180° |
| 大臂（后臂） | D10 | 左摇杆上下 | S / W | 0–150° |
| 小臂（前臂） | D9 | 右摇杆上下 | F / R | 0–150° |
| 夹爪 | D6 | LT / RT | J / K | 0–60° |

人工模式每次调整一个关节。推杆幅度越大，步进越快。按手柄 B 或键盘空格暂停人工操作。窗口失焦后，松开控制键并按界面提示继续。

**自动轨迹有独立的限位。** 例如第 5、13、21 点夹爪目标是 70°，超出人工上限 60°。先确认夹爪在这些角度不会顶死。断开电脑不能保证停止已启动的自动流程。

## 项目资料

- [零件、供电、舵机校准和常见问题](docs/setup.md)
- [从抓取到回位、点位导出和串口协议](docs/control.md)
- [模拟测试与实机验证范围](tests/README.md)
- [单舵机回中示例](examples/ServoCenter/ServoCenter.ino)仅供拆开连杆、单独校准时使用。正常运行请烧录 `firmware` 中的固件。

## 来源和许可

机械结构参考 [MeArm 开源项目](https://github.com/MeArm/MeArm)。本项目在小组制作的木质机械臂上，结合协作调试时提供的自动轨迹和控制方案，加入手柄接管、键盘操作、点位导出与主板状态回报。仓库不含机械图纸或第三方装配教程。

本仓库程序和自编文档采用 [MIT 许可证](LICENSE)。MeArm、Arduino、BIGBIG WON、AETHER 等名称仅用于说明兼容对象或参考来源，本项目与相关权利人没有隶属或赞助关系。代码贡献者已同意本项目采用 MIT；第三方项目和依赖仍按各自许可使用，并保留其要求的署名和许可文本。

