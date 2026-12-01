using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Net;
using System.Text.Json;
using System.Threading;
using ABB.Robotics.Controllers;
using ABB.Robotics.Controllers.Discovery;
using ABB.Robotics.Controllers.MotionDomain;
using ABB.Robotics.Controllers.RapidDomain;

namespace AbbMazeSolver
{
    // A robot_path.json fájl egyetlen töréspontját tároló adatosztály.
    public class PathWaypoint
    {
        public int step { get; set; }
        public double offsetX { get; set; }
        public double offsetY { get; set; }
    }

    class MazeRobotController
    {
        // --- ROBOT CSATLAKOZÁSI KONFIGURÁCIÓ ---
        // Valós robot használata esetén futtatás előtt
        // manuálisan meg kell adni az IRC5 vezérlő IP-címét, felhasználónevét és jelszavát!
        private const bool USE_REAL_ROBOT = true;
        private const string ROBOT_IP = "";
        private const string ROBOT_USERNAME = "";
        private const string ROBOT_PASSWORD = "";

        // Beállítja a RAPID programmutatót, átadja a pos állapotkódot, majd nem blokkoló
        // módon elindítja a robotprogram végrehajtását.
        static bool StartRapidMove(Controller ctrl, Task task, Module module, int posCode)
        {
            // 1. Programmutató visszaállítása és állapotkód átadása
            task.SetProgramPointer("Module1", "main");
            module.GetRapidData("pos").Value = new Num(posCode);

            // 2. RAPID feladat elindítása
            if (ctrl.Rapid.Start() != StartResult.Ok)
            {
                Console.WriteLine($"[HIBA] Nem sikerült elindítani a RAPID programot (pos={posCode})!");
                return false;
            }

            // 3. Rövid várakozás az IRC5 Running állapotának stabilizálódásáig
            Thread.Sleep(150);
            return true;
        }

        // 50 ms-os ciklusban figyeli az IRC5 állapotát, amíg a RAPID feladat befejeződik.
        static void WaitForRapidCompletion(Controller ctrl)
        {
            while (ctrl.Rapid.ExecutionStatus == ExecutionStatus.Running)
            {
                Thread.Sleep(50);
            }
        }

        // Blokkoló módon elindítja a megadott pos kódhoz tartozó mozgást és megvárja a végét.
        static bool ExecuteRapidMove(Controller ctrl, Task task, Module module, int posCode)
        {
            if (!StartRapidMove(ctrl, task, module, posCode)) return false;
            WaitForRapidCompletion(ctrl);
            return true;
        }

        // Feltölti a JSON-ből beolvasott töréspontokat a RAPID path_x és path_y tömbjeibe a belépési eltolás hozzáadásával.
        static bool UploadPathToRapidArrays(Module module, List<PathWaypoint> commands, double entryExitOffsetMm)
        {
            const int MAX_RAPID_ARRAY_SIZE = 100;

            // 1. Tömbtúlcsordulás ellenőrzése a 100 elemű RAPID pufferhez
            if (commands.Count > MAX_RAPID_ARRAY_SIZE)
            {
                Console.WriteLine($"[HIBA] Az útvonal több pontból áll ({commands.Count}), mint a RAPID tömb mérete ({MAX_RAPID_ARRAY_SIZE})!");
                return false;
            }

            // 2. Töréspontok számának írása és tömbreferenciák lekérése
            module.GetRapidData("path_count").Value = new Num(commands.Count);

            RapidData rxData = module.GetRapidData("path_x");
            RapidData ryData = module.GetRapidData("path_y");

            // 3. Koordináták eltolása és feltöltése (PC SDK 0-indexelt -> RAPID 1-indexelt)
            for (int i = 0; i < commands.Count; i++)
            {
                var cmd = commands[i];
                double robotX = entryExitOffsetMm + cmd.offsetX;
                double robotY = cmd.offsetY;

                Console.WriteLine($"   Tömb[{i + 1}] előkészítése (Lépés {cmd.step}): JSON (dX={cmd.offsetX}, dY={cmd.offsetY}) -> Robot (X={robotX} mm, Y={robotY} mm)");

                rxData.WriteItem(new Num(robotX), i);
                ryData.WriteItem(new Num(robotY), i);
            }

            return true;
        }

        // Külső folyamatként, pufferelés nélkül futtatja a Python képfeldolgozó szkriptet
        // és valós időben továbbítja annak kimenetét a konzolra.
        static bool RunPythonScript(string pythonExePath, string pythonScriptPath)
        {
            try
            {
                // 1. Külső Python folyamat indítási paramétereinek beállítása
                var startInfo = new ProcessStartInfo
                {
                    FileName = pythonExePath,
                    Arguments = $"-u \"{pythonScriptPath}\"",
                    WorkingDirectory = Path.GetDirectoryName(pythonScriptPath),
                    UseShellExecute = false,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true
                };

                // 2. Futtatás aszinkron konzol-átirányítással
                using (var process = new Process { StartInfo = startInfo })
                {
                    process.OutputDataReceived += (sender, e) => { if (!string.IsNullOrEmpty(e.Data)) Console.WriteLine(e.Data); };
                    process.ErrorDataReceived += (sender, e) => { if (!string.IsNullOrEmpty(e.Data)) Console.WriteLine("[PYTHON HIBA]: " + e.Data); };

                    process.Start();
                    process.BeginOutputReadLine();
                    process.BeginErrorReadLine();
                    process.WaitForExit();
                }

                Console.WriteLine("-> Python képfeldolgozás befejeződött.");
                return true;
            }
            catch (Exception ex)
            {
                Console.WriteLine("Hiba a Python futtatásakor: " + ex.Message);
                return false;
            }
        }

        // Belépési pont: csatlakozik a robotvezérlőhöz, majd levezényli a 0–5. fázisból álló
        // teljes labirintus-felismerési és rajzolási ciklust.
        static void Main(string[] args)
        {
            // 1. Elérési utak és központi mechanikai paraméterek beállítása
            string baseDir = AppContext.BaseDirectory;
            string visionDir = Directory.Exists(Path.Combine(baseDir, "vision"))
                ? Path.Combine(baseDir, "vision")
                : Directory.Exists(Path.Combine(baseDir, "Kepfeldolgozas"))
                    ? Path.Combine(baseDir, "Kepfeldolgozas")
                    : baseDir;

            string pythonExePath = "python.exe";
            string pythonScriptPath = Path.GetFullPath(Path.Combine(visionDir, "maze_solver.py"));
            string jsonPath = Path.GetFullPath(Path.Combine(visionDir, "robot_path.json"));

            double entryExitOffsetMm = 39.0;
            double penUpZ = 10;
            double penDownZ = -5;

            // Valós robot esetén ellenőrizzük, hogy a csatlakozási adatok ki lettek-e töltve
            if (USE_REAL_ROBOT && (string.IsNullOrWhiteSpace(ROBOT_IP) ||
                                   string.IsNullOrWhiteSpace(ROBOT_USERNAME) ||
                                   string.IsNullOrWhiteSpace(ROBOT_PASSWORD)))
            {
                Console.WriteLine("[HIBA] Valós robot használatához add meg a ROBOT_IP, ROBOT_USERNAME és ROBOT_PASSWORD értékeket a kód elején!");
                return;
            }

            // 2. Vezérlő felderítése hálózaton vagy helyi szimulációban
            NetworkScanner scanner = new NetworkScanner();
            Console.WriteLine(USE_REAL_ROBOT
                ? "Keresés: VALÓS fizikai robot..."
                : "Keresés: VIRTUÁLIS szimulációs robot...");

            if (USE_REAL_ROBOT)
            {
                NetworkScanner.AddRemoteController(IPAddress.Parse(ROBOT_IP));
            }

            scanner.Scan();
            ControllerInfo[] controllers = scanner.GetControllers(
                USE_REAL_ROBOT ? NetworkScannerSearchCriterias.Real : NetworkScannerSearchCriterias.Virtual);

            if (controllers == null || controllers.Length == 0)
            {
                Console.WriteLine("NEM TALÁLHATÓ VEZÉRLŐ!");
                Console.ReadLine();
                return;
            }

            Controller ctrl = null;
            try
            {
                // 3. Csatlakozás, bejelentkezés és kizárólagos jogosultság (Mastership) igénylése
                ctrl = Controller.Connect(controllers[0].SystemId, ConnectionType.Standalone);
                ctrl.Logon(USE_REAL_ROBOT ? new UserInfo(ROBOT_USERNAME, ROBOT_PASSWORD) : UserInfo.DefaultUser);

                Console.WriteLine($"Sikeresen csatlakozva a vezérlőhöz: {ctrl.SystemName}");

                using (Mastership.Request(ctrl))
                {
                    if (ctrl.State != ControllerState.MotorsOn)
                    {
                        Console.WriteLine("-> Motorok bekapcsolása folyamatban...");
                        ctrl.State = ControllerState.MotorsOn;
                        Thread.Sleep(1000);
                    }

                    // RAPID modul elérése és rajzolási paraméterek átadása
                    var task = ctrl.Rapid.GetTask("T_ROB1");
                    var module = task.GetModule("Module1");

                    module.GetRapidData("entry_exit_offs").Value = new Num(entryExitOffsetMm);
                    module.GetRapidData("pen_up_z").Value = new Num(penUpZ);
                    module.GetRapidData("pen_down_z").Value = new Num(penDownZ);

                    // 0. Fázis: alaphelyzetbe állás (pHome) és régi JSON törlése
                    Console.WriteLine("\n0. Fázis: Robot alaphelyzetbe küldése (pHome)...");
                    if (!ExecuteRapidMove(ctrl, task, module, posCode: 2)) return;
                    Console.WriteLine("-> Robot biztonságosan alaphelyzetben.");

                    if (File.Exists(jsonPath)) File.Delete(jsonPath);

                    // 1. Fázis: kiforgatás indítása blokkolás nélkül és valós idejű trigger figyelés
                    Console.WriteLine("\n1. Fázis: Robotkar kiforgatásának indítása oldalállásba (pos = 1)...");
                    if (!StartRapidMove(ctrl, task, module, posCode: 1)) return;

                    MechanicalUnit aMechUnit = ctrl.MotionSystem.ActiveMechanicalUnit;
                    double triggerY = 600.0;
                    Console.WriteLine($"-> Várakozás, amíg a robot eléri az Y > {triggerY} mm pozíciót...");

                    while (true)
                    {
                        RobTarget aRobTarget = aMechUnit.GetPosition(CoordinateSystemType.World);
                        JointTarget aJointTarget = aMechUnit.GetPosition();

                        // Ha az 1. tengely kifordult (> 25°) vagy az Y határ teljesült, indulhat a Python
                        if (aRobTarget.Trans.Y > triggerY || aJointTarget.RobAx.Rax_1 > 25.0)
                        {
                            Console.WriteLine($"-> Trigger elérve (Y = {aRobTarget.Trans.Y:F1} mm). Python indítása AZONNAL!");
                            break;
                        }

                        // Biztonsági kilépés, ha a mozgás a trigger előtt befejeződött
                        if (ctrl.Rapid.ExecutionStatus != ExecutionStatus.Running)
                        {
                            Console.WriteLine("-> FIGYELEM: A robot mozgása a trigger előtt befejeződött.");
                            break;
                        }

                        Thread.Sleep(50);
                    }

                    // 2. Fázis: Python képfeldolgozás párhuzamos futtatása, majd szinkronizáció
                    Console.WriteLine("\n2. Fázis: Fénykép készítése és képfeldolgozás indítása (Python)...");
                    if (!RunPythonScript(pythonExePath, pythonScriptPath)) return;

                    WaitForRapidCompletion(ctrl);

                    // JSON útvonal beolvasása és deszerializálása
                    if (!File.Exists(jsonPath))
                    {
                        Console.WriteLine("HIBA: A JSON fájl nem jött létre! A robot nem indul el.");
                        return;
                    }

                    Console.WriteLine("\nÚtvonal betöltése JSON fájlból...");
                    string jsonString = File.ReadAllText(jsonPath);
                    List<PathWaypoint> commands = JsonSerializer.Deserialize<List<PathWaypoint>>(jsonString);
                    Console.WriteLine($"Sikeresen betöltve {commands.Count} mozgási parancs.");

                    // 3. Fázis: visszaállás pHome pozícióba a rajzolás előtt
                    Console.WriteLine("\n3. Fázis: Mozgás a pHome pozícióba (pos = 2)...");
                    if (!ExecuteRapidMove(ctrl, task, module, posCode: 2)) return;

                    // 4. Fázis: tömbösített feltöltés és a labirintus folyamatos megrajzolása
                    Console.WriteLine("\n4. Fázis: Útvonal feltöltése a RAPID tömbökbe (path_x, path_y)...");
                    if (!UploadPathToRapidArrays(module, commands, entryExitOffsetMm)) return;

                    Console.WriteLine("-> Teljes labirintus folyamatos megrajzolásának indítása (pos = 3)...");
                    if (!ExecuteRapidMove(ctrl, task, module, posCode: 3)) return;

                    // 5. Fázis: biztonságos visszatérés pHome pozícióba
                    Console.WriteLine("\n5. Fázis: Visszatérés a pHome pozícióba (pos = 2)...");
                    ExecuteRapidMove(ctrl, task, module, posCode: 2);

                    Console.WriteLine("\n[SIKER] Teljes folyamat befejezve!");
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine("HIBA: " + ex.Message);
            }
            finally
            {
                // Kapcsolat tiszta bontása és erőforrások felszabadítása
                if (ctrl != null)
                {
                    ctrl.Logoff();
                    ctrl.Dispose();
                }
            }
        }
    }
}
