# Gépi látáson alapuló dinamikus útvesztő-megoldó rendszer ABB IRB 140-es ipari robotkarral

**Szegedi Tudományegyetem, TTIK - Informatikai Intézet, Műszaki Informatika Tanszék (BSc szakdolgozat, 2026)**  
Készítette: Palkó Bertalan - Témavezető: Dr. Schäffer László

Ez a repozitórium a szakdolgozatom mellékleteként szolgál: tartalmazza a projekt teljes forráskódját, a 3D nyomtatott alkatrészek CAD-terveit, a RobotStudio szimulációs környezetet, a futtatási követelményeket, valamint a dokumentáció ábráit és videófelvételeit. A rendszer felépítésének, algoritmusainak és tesztelési eredményeinek részletes leírása a szakdolgozatban található.

## Tartalom
- `vision/` - Python (OpenCV, NumPy, ReportLab) képfeldolgozó, BFS-megoldó és PDF-sablongenerátor (`maze_solver.py`, `maze_template_drawer.py`)
- `controller/` - C# (.NET Framework 4.8) és ABB PC SDK alapú hálózati vezérlőalkalmazás (`MazeRobotController.cs`, `AbbMazeSolver.csproj`)
- `rapid/` - ABB IRC5 RAPID robotprogram (`Module1.mod`)
- `simulation/` - ABB RobotStudio szimulációs környezet (Pack & Go, `.rspag`)
- `cad/` - 3D nyomtatott alkatrészek műhelyrajzai (`pdf/`) és 3D modelljei (`stl/`)
- `docs/` - rendszerdiagramok (`diagrams/`), a munkacella és a képfeldolgozás képei (`images/`), valamint a megoldások videófelvételei (`videos/`)
- `requirements.md` - futtatási követelmények és tesztelt környezet

## Megjegyzés a C# vezérlő futtatásához
A `controller/AbbMazeSolver.csproj` fájl Visual Studióban megnyitható és fordítható telepített ABB PC SDK (`ABB.Robotics.Controllers.PC.dll`) mellett; fordításkor automatikusan átmásolja a `vision/` mappát a kimeneti könyvtárba. Valós robot esetén a `MazeRobotController.cs` elején meg kell adni az IRC5 vezérlő IP-címét és hitelesítő adatait.
