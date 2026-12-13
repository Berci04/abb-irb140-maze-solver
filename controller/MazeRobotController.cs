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
    public class PathWaypoint
    {
        public int step { get; set; }
        public double offsetX { get; set; }
        public double offsetY { get; set; }
    }

    class MazeRobotController
    {
        // --- KONFIGURÁCIÓ ---
        // false: RobotStudio szimuláció | true: valós IRC5 (IP és belépési adatok kötelezők)
        private const bool USE_REAL_ROBOT = true;
        private const string ROBOT_IP = "";
        private const string ROBOT_USERNAME = "";
        private const string ROBOT_PASSWORD = "";

        // Programmutató visszaállítása, pos átadása és nem blokkoló RAPID indítás.
        static bool StartRapidMove(Controller ctrl, Task task, Module module, int posCode)
        {
            task.SetProgramPointer("Module1", "main");
            module.GetRapidData("pos").Value = new Num(posCode);

            if (ctrl.Rapid.Start() != StartResult.Ok)
            {
                Console.WriteLine($"[HIBA] Nem sikerült elindítani a RAPID programot (pos={posCode})!");
                return false;
            }

            Thread.Sleep(150);
            return true;
        }

        // Várakozás a RAPID végrehajtás befejezésére.
        static void WaitForRapidCompletion(Controller ctrl)
        {
            while (ctrl.Rapid.ExecutionStatus == ExecutionStatus.Running)
            {
                Thread.Sleep(50);
            }
        }

        // Blokkoló RAPID mozgás indítása és bevárása.
        static bool ExecuteRapidMove(Controller ctrl, Task task, Module module, int posCode)
        {
            if (!StartRapidMove(ctrl, task, module, posCode)) return false;
            WaitForRapidCompletion(ctrl);
            return true;
        }

        // Töréspontok feltöltése a RAPID path_x és path_y tömbjeibe.
        static bool UploadPathToRapidArrays(Module module, List<PathWaypoint> commands, double entryExitOffsetMm)
        {
            const int MAX_RAPID_ARRAY_SIZE = 100;

            if (commands.Count > MAX_RAPID_ARRAY_SIZE)
            {
                Console.WriteLine($"[HIBA] Az útvonal több pontból áll ({commands.Count}), mint a RAPID tömb mérete ({MAX_RAPID_ARRAY_SIZE})!");
                return false;
            }

            module.GetRapidData("path_count").Value = new Num(commands.Count);
            RapidData rxData = module.GetRapidData("path_x");
            RapidData ryData = module.GetRapidData("path_y");

            for (int i = 0; i < commands.Count; i++)
            {
                var cmd = commands[i];
                double robotX = entryExitOffsetMm + cmd.offsetX;
                double robotY = cmd.offsetY;

                Console.WriteLine($"   Tömb[{i + 1}] (Lépés {cmd.step}): X={robotX} mm, Y={robotY} mm");
                rxData.WriteItem(new Num(robotX), i);
                ryData.WriteItem(new Num(robotY), i);
            }

            return true;
        }

        // Külső Python képfeldolgozó szkript futtatása konzol-átirányítással.
        static bool RunPythonScript(string pythonExePath, string pythonScriptPath)
        {
            try
            {
                var startInfo = new ProcessStartInfo
                {
                    FileName = pythonExePath,
                    Arguments = $"-u \"{pythonScriptPath}\"",
                    WorkingDirectory = Path.GetDirectoryName(pythonScriptPath),
                    UseShellExecute = false,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true
                };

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

        static void Main(string[] args)
        {
            // Elérési utak és mechanikai paraméterek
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

            if (USE_REAL_ROBOT && (string.IsNullOrWhiteSpace(ROBOT_IP) ||
                                   string.IsNullOrWhiteSpace(ROBOT_USERNAME) ||
                                   string.IsNullOrWhiteSpace(ROBOT_PASSWORD)))
            {
                Console.WriteLine("[HIBA] Valós robot használatához add meg a ROBOT_IP, ROBOT_USERNAME és ROBOT_PASSWORD értékeket!");
                Console.ReadLine();
                return;
            }

            // Vezérlő felderítése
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
                // Csatlakozás, bejelentkezés és Mastership igénylése
                ctrl = Controller.Connect(controllers[0].SystemId, ConnectionType.Standalone);
                ctrl.Logon(USE_REAL_ROBOT ? new UserInfo(ROBOT_USERNAME, ROBOT_PASSWORD) : UserInfo.DefaultUser);
                Console.WriteLine($"Sikeresen csatlakozva a vezérlőhöz: {ctrl.SystemName}");

                using (Mastership.Request(ctrl))
                {
                    if (ctrl.State != ControllerState.MotorsOn)
                    {
                        Console.WriteLine("-> Motorok bekapcsolása...");
                        ctrl.State = ControllerState.MotorsOn;
                        Thread.Sleep(1000);
                    }

                    var task = ctrl.Rapid.GetTask("T_ROB1");
                    var module = task.GetModule("Module1");

                    // 0. Fázis: alaphelyzetbe állás (pHome) és régi JSON törlése
                    Console.WriteLine("\n0. Fázis: Robot alaphelyzetbe küldése (pHome)...");
                    if (!ExecuteRapidMove(ctrl, task, module, posCode: 2)) return;
                    if (File.Exists(jsonPath)) File.Delete(jsonPath);

                    Stopwatch totalSw = Stopwatch.StartNew();

                    // 1. Fázis: kiforgatás oldalállásba és pozíció/szög trigger figyelése
                    Console.WriteLine("\n1. Fázis: Kiforgatás oldalállásba (pos = 1)...");
                    if (!StartRapidMove(ctrl, task, module, posCode: 1)) return;

                    MechanicalUnit aMechUnit = ctrl.MotionSystem.ActiveMechanicalUnit;
                    double triggerY = 600.0;

                    while (true)
                    {
                        RobTarget aRobTarget = aMechUnit.GetPosition(CoordinateSystemType.World);
                        JointTarget aJointTarget = aMechUnit.GetPosition();

                        if (aRobTarget.Trans.Y > triggerY || aJointTarget.RobAx.Rax_1 > 25.0)
                        {
                            Console.WriteLine($"-> Trigger elérve (Y = {aRobTarget.Trans.Y:F1} mm). Python indítása!");
                            break;
                        }

                        if (ctrl.Rapid.ExecutionStatus != ExecutionStatus.Running)
                        {
                            Console.WriteLine("-> FIGYELEM: A mozgás a trigger előtt befejeződött.");
                            break;
                        }

                        Thread.Sleep(50);
                    }

                    // 2. Fázis: párhuzamos Python képfeldolgozás és szinkronizáció
                    Console.WriteLine("\n2. Fázis: Képfeldolgozás indítása (Python)...");
                    Stopwatch pythonSw = Stopwatch.StartNew();
                    if (!RunPythonScript(pythonExePath, pythonScriptPath)) return;
                    pythonSw.Stop();

                    WaitForRapidCompletion(ctrl);

                    if (!File.Exists(jsonPath))
                    {
                        Console.WriteLine("HIBA: A JSON fájl nem jött létre!");
                        return;
                    }

                    string jsonString = File.ReadAllText(jsonPath);
                    List<PathWaypoint> commands = JsonSerializer.Deserialize<List<PathWaypoint>>(jsonString);
                    Console.WriteLine($"Betöltve {commands.Count} töréspont.");

                    // 3. Fázis: visszatérés pHome pozícióba rajzolás előtt
                    Console.WriteLine("\n3. Fázis: Mozgás a pHome pozícióba (pos = 2)...");
                    if (!ExecuteRapidMove(ctrl, task, module, posCode: 2)) return;

                    // 4. Fázis: PP visszaállítása, tömbfeltöltés és folyamatos rajzolás (pos = 3)
                    Console.WriteLine("\n4. Fázis: Útvonal feltöltése és rajzolás...");
                    task.SetProgramPointer("Module1", "main");
                    module.GetRapidData("entry_exit_offs").Value = new Num(entryExitOffsetMm);
                    module.GetRapidData("pen_up_z").Value = new Num(penUpZ);
                    module.GetRapidData("pen_down_z").Value = new Num(penDownZ);

                    if (!UploadPathToRapidArrays(module, commands, entryExitOffsetMm)) return;

                    Stopwatch drawSw = Stopwatch.StartNew();
                    module.GetRapidData("pos").Value = new Num(3);
                    if (ctrl.Rapid.Start() != StartResult.Ok)
                    {
                        Console.WriteLine("[HIBA] Nem sikerült elindítani a RAPID programot (pos=3)!");
                        return;
                    }
                    Thread.Sleep(150);
                    WaitForRapidCompletion(ctrl);
                    drawSw.Stop();

                    // 5. Fázis: visszatérés pHome pozícióba
                    Console.WriteLine("\n5. Fázis: Visszatérés a pHome pozícióba (pos = 2)...");
                    ExecuteRapidMove(ctrl, task, module, posCode: 2);

                    totalSw.Stop();

                    // Időmérési eredmények kiírása
                    Console.WriteLine("\n[SIKER] Teljes folyamat befejezve!");
                    Console.WriteLine($"[MÉRÉS] Töréspontok: {commands.Count} db | Python: {pythonSw.Elapsed.TotalSeconds:F2} s");
                    Console.WriteLine($"[MÉRÉS] Rajzolási fázis (pos=3): {drawSw.Elapsed.TotalSeconds:F2} s | Teljes ciklus: {totalSw.Elapsed.TotalSeconds:F2} s");
                }
            }
            catch (Exception ex)
            {
                Console.WriteLine("HIBA: " + ex.Message);
            }
            finally
            {
                if (ctrl != null)
                {
                    ctrl.Logoff();
                    ctrl.Dispose();
                }

                Console.WriteLine("\nNyomj Entert a kilépéshez...");
                Console.ReadLine();
            }
        }
    }
}
