# Futtatási követelmények és tesztelt környezet

A projektet az alábbi szoftver- és hardverkörnyezetben készítettem el és teszteltem; ezekkel a verziókkal a rendszer igazoltan működik.

## Operációs rendszer
- Windows 11 (64-bit)

## Python (`vision/maze_solver.py`, `vision/maze_template_drawer.py`)
- Python `3.11.8` (`PATH`-on)
- `opencv-python` `5.0.0`
- `numpy` `2.4.2`
- `reportlab` `5.0.0`

## C# / .NET (`controller/AbbMazeSolver.csproj`, `controller/MazeRobotController.cs`)
- `.NET Framework 4.8` (Visual Studio)
- `System.Text.Json` NuGet csomag
- `ABB PC SDK 2025` (`ABB.Robotics.Controllers.PC.dll`, v25.4)

## ABB RAPID (`rapid/Module1.mod`)
- `ABB RobotStudio` (virtuális vezérlő és szimuláció)
- `ABB IRC5` vezérlő (`RobotWare 6.x`, PC Interface hálózati opcióval)

## Hardver (élő futtatáshoz)
- Logitech C270 HD USB webkamera (`1280×720`, Windows DirectShow)
- ABB IRB 140 ipari robotkar + IRC5 vezérlőegység, Ethernet LAN (közös alhálózat)
