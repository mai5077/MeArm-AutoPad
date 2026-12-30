# 验证

既有模拟覆盖 28 个自动点位与原版固件的逐步对照、串口分帧、逐点执行、人工接管、暂停和回位。Python 测试使用模拟串口，Tkinter 测试需要 Windows 图形桌面。

在仓库根目录运行已有的 Python 测试。

```powershell
$env:PYTHONPATH = Join-Path (Get-Location) 'desktop'
.\.venv\Scripts\python.exe -m unittest discover -s tests -p 'test_*.py'
```

用 Visual Studio 的 Developer PowerShell 编译并运行固件模拟。

```powershell
cl /std:c++17 /EHsc /utf-8 /I tests tests\firmware_sim.cpp /Fe:firmware_sim.exe
.\firmware_sim.exe
```

`fixtures/sketch_dec25a.ino` 是用于比对自动轨迹的原版草稿。实际使用时烧录 `firmware/MeArm_AutoPad/MeArm_AutoPad.ino`。

原装配上验证过空载 28 点、自动运行期间请求 F1 接管，以及接管后底座随摇杆移动并在松手后停止。扩大后的默认人工行程通过了软件模拟，实机使用前仍需校准。
