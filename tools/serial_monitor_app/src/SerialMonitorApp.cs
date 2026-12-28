using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.IO.Ports;
using System.Management;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Windows.Forms;

namespace DSAdSerialMonitor
{
    internal sealed class PortInfo
    {
        public string PortName;
        public string Description;
        public string DeviceId;
        public string ChipHint;
        public bool IsBusy;

        public override string ToString()
        {
            string busyTag = IsBusy ? "  [ĐANG BẬN]" : "";
            string hintTag = string.IsNullOrEmpty(ChipHint) ? "" : (" [" + ChipHint + "]");
            string desc = string.IsNullOrEmpty(Description) ? "Serial Port" : Description;
            return string.Format("{0} — {1}{2}{3}", PortName, desc, hintTag, busyTag);
        }
    }

    internal sealed class AppSettings
    {
        public string LastPort = "";
        public int LastBaud = 115200;
        public string Engine = "native"; // native | pyserial | arduino
        public string TerminalHost = "wt"; // wt | conhost
        public string Eol = "LF";
        public bool LocalEcho = true;
        public bool LineMode = true;
        public bool NoReset = false;

        private static string GetSettingsPath()
        {
            string dir = Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),
                "DSAdSerialMonitor");
            return Path.Combine(dir, "settings.ini");
        }

        public static AppSettings Load()
        {
            AppSettings s = new AppSettings();
            try
            {
                string path = GetSettingsPath();
                if (!File.Exists(path))
                {
                    return s;
                }
                string[] lines = File.ReadAllLines(path, Encoding.UTF8);
                for (int i = 0; i < lines.Length; i++)
                {
                    string line = lines[i].Trim();
                    int eq = line.IndexOf('=');
                    if (eq <= 0 || line.StartsWith("#"))
                    {
                        continue;
                    }
                    string k = line.Substring(0, eq).Trim();
                    string v = line.Substring(eq + 1).Trim();
                    if (k == "LastPort") s.LastPort = v;
                    else if (k == "LastBaud")
                    {
                        int b;
                        if (int.TryParse(v, out b) && b >= 300 && b <= 4000000) s.LastBaud = b;
                    }
                    else if (k == "Engine") s.Engine = v;
                    else if (k == "TerminalHost") s.TerminalHost = v;
                    else if (k == "Eol") s.Eol = v;
                    else if (k == "LocalEcho") s.LocalEcho = (v == "1" || v.Equals("true", StringComparison.OrdinalIgnoreCase));
                    else if (k == "LineMode") s.LineMode = (v == "1" || v.Equals("true", StringComparison.OrdinalIgnoreCase));
                    else if (k == "NoReset") s.NoReset = (v == "1" || v.Equals("true", StringComparison.OrdinalIgnoreCase));
                }
            }
            catch
            {
            }
            return s;
        }

        public void Save()
        {
            try
            {
                string path = GetSettingsPath();
                string dir = Path.GetDirectoryName(path);
                if (!Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }
                StringBuilder sb = new StringBuilder();
                sb.AppendLine("LastPort=" + (LastPort ?? ""));
                sb.AppendLine("LastBaud=" + LastBaud.ToString());
                sb.AppendLine("Engine=" + (Engine ?? "native"));
                sb.AppendLine("TerminalHost=" + (TerminalHost ?? "wt"));
                sb.AppendLine("Eol=" + (Eol ?? "LF"));
                sb.AppendLine("LocalEcho=" + (LocalEcho ? "1" : "0"));
                sb.AppendLine("LineMode=" + (LineMode ? "1" : "0"));
                sb.AppendLine("NoReset=" + (NoReset ? "1" : "0"));
                File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
            }
            catch
            {
            }
        }
    }

    internal sealed class MonitorSession
    {
        public string PortName;
        public int BaudRate;
        public string EngineLabel;
        public string HostLabel;
        public DateTime StartedAt;
        public Process DirectProcess;
        public string PidFile;
        public int ResolvedPid;
        public bool IsExternal;
        public bool IsUnknownHolder;

        public string SessionKey()
        {
            if (ResolvedPid > 0)
            {
                return "PID:" + ResolvedPid.ToString();
            }
            if (IsUnknownHolder)
            {
                return "EXT:" + (PortName ?? "");
            }
            return "PENDING:" + (PortName ?? "") + ":" + StartedAt.Ticks.ToString();
        }

        public bool ResolvePidFromFile()
        {
            if (ResolvedPid > 0)
            {
                return true;
            }
            if (!string.IsNullOrEmpty(PidFile) && File.Exists(PidFile))
            {
                try
                {
                    int pid;
                    if (int.TryParse(File.ReadAllText(PidFile).Trim(), out pid) && pid > 0)
                    {
                        ResolvedPid = pid;
                        return true;
                    }
                }
                catch
                {
                }
            }
            return false;
        }

        public bool IsAlive()
        {
            if (IsUnknownHolder)
            {
                return true;
            }

            if (ResolvePidFromFile() || ResolvedPid > 0)
            {
                try
                {
                    Process p = Process.GetProcessById(ResolvedPid);
                    return !p.HasExited;
                }
                catch
                {
                    return false;
                }
            }

            if (DirectProcess != null)
            {
                try
                {
                    if (!DirectProcess.HasExited)
                    {
                        return true;
                    }
                }
                catch
                {
                    return false;
                }
                if ((DateTime.Now - StartedAt).TotalSeconds < 6.0)
                {
                    return true;
                }
            }
            return false;
        }

        public bool Close()
        {
            if (IsUnknownHolder)
            {
                return false;
            }

            ResolvePidFromFile();
            int targetPid = ResolvedPid;
            if (targetPid <= 0 && DirectProcess != null)
            {
                try
                {
                    if (!DirectProcess.HasExited)
                    {
                        targetPid = DirectProcess.Id;
                    }
                }
                catch
                {
                }
            }

            if (targetPid > 0)
            {
                // First ask SerialMonitorConsole.exe to exit gracefully via named event.
                try
                {
                    string stopName = "DSAdSerialMonitor_Stop_" + targetPid.ToString();
                    using (EventWaitHandle ev = EventWaitHandle.OpenExisting(stopName))
                    {
                        ev.Set();
                    }
                }
                catch
                {
                }

                try
                {
                    Process p = Process.GetProcessById(targetPid);
                    if (!p.HasExited)
                    {
                        p.WaitForExit(600);
                    }
                    if (!p.HasExited)
                    {
                        p.Kill();
                        p.WaitForExit(500);
                    }
                }
                catch
                {
                }
            }

            if (!string.IsNullOrEmpty(PidFile))
            {
                try
                {
                    if (File.Exists(PidFile))
                    {
                        File.Delete(PidFile);
                    }
                }
                catch
                {
                }
            }
            return true;
        }
    }

    internal static class SessionScanner
    {
        private static readonly Regex NativePortRegex = new Regex(@"--port\s+""?(COM\d+)""?", RegexOptions.IgnoreCase);
        private static readonly Regex NativeBaudRegex = new Regex(@"--baud\s+(\d+)", RegexOptions.IgnoreCase);
        private static readonly Regex MinitermCheckRegex = new Regex(@"miniterm", RegexOptions.IgnoreCase);
        private static readonly Regex MinitermPortBaudRegex = new Regex(@"\b(COM\d+)\b(?:\s+(\d+))?", RegexOptions.IgnoreCase);
        private static readonly Regex IdfCheckRegex = new Regex(@"esp_idf_monitor|idf_monitor", RegexOptions.IgnoreCase);
        private static readonly Regex FlagPortRegex = new Regex(@"(?:-p|--port)\s+""?(COM\d+)""?", RegexOptions.IgnoreCase);
        private static readonly Regex FlagBaudRegex = new Regex(@"(?:-b|--baud)\s+(\d+)", RegexOptions.IgnoreCase);
        private static readonly Regex ArduinoMonitorRegex = new Regex(@"\bmonitor\b", RegexOptions.IgnoreCase);
        private static readonly Regex ArduinoBaudRegex = new Regex(@"baudrate=(\d+)", RegexOptions.IgnoreCase);
        private static readonly Regex PuttySerialRegex = new Regex(@"-serial\b", RegexOptions.IgnoreCase);
        private static readonly Regex ComWordRegex = new Regex(@"\b(COM\d+)\b", RegexOptions.IgnoreCase);
        private static readonly Regex PuttyBaudRegex = new Regex(@"-sercfg\s+(\d+)", RegexOptions.IgnoreCase);

        public static List<MonitorSession> ScanRunningMonitors()
        {
            List<MonitorSession> results = new List<MonitorSession>();
            try
            {
                string query =
                    "SELECT ProcessId, ParentProcessId, Name, CommandLine, CreationDate " +
                    "FROM Win32_Process " +
                    "WHERE Name = 'SerialMonitorConsole.exe' " +
                    "OR Name = 'python.exe' " +
                    "OR Name = 'python3.exe' " +
                    "OR Name = 'arduino-cli.exe' " +
                    "OR Name = 'putty.exe' " +
                    "OR Name = 'plink.exe'";

                using (ManagementObjectSearcher searcher = new ManagementObjectSearcher(query))
                {
                    foreach (ManagementObject obj in searcher.Get())
                    {
                        try
                        {
                            int pid = Convert.ToInt32(obj["ProcessId"]);
                            int ppid = Convert.ToInt32(obj["ParentProcessId"]);
                            string name = obj["Name"] != null ? obj["Name"].ToString() : "";
                            string cmd = obj["CommandLine"] != null ? obj["CommandLine"].ToString() : "";
                            DateTime startedAt = DateTime.Now;
                            if (obj["CreationDate"] != null)
                            {
                                try
                                {
                                    startedAt = ManagementDateTimeConverter.ToDateTime(obj["CreationDate"].ToString());
                                }
                                catch
                                {
                                    startedAt = DateTime.Now;
                                }
                            }

                            MonitorSession s = TryParseProcess(pid, ppid, name, cmd, startedAt);
                            if (s != null)
                            {
                                results.Add(s);
                            }
                        }
                        catch
                        {
                        }
                    }
                }
            }
            catch
            {
            }
            return results;
        }

        public static MonitorSession TryParseProcess(int pid, int ppid, string procName, string cmdLine, DateTime startedAt)
        {
            if (string.IsNullOrEmpty(procName) || string.IsNullOrEmpty(cmdLine))
            {
                return null;
            }

            string lowerName = procName.ToLowerInvariant();
            string portName = null;
            int baudRate = 0;
            string engineLabel = null;

            if (lowerName == "serialmonitorconsole.exe")
            {
                Match mp = NativePortRegex.Match(cmdLine);
                if (!mp.Success)
                {
                    return null;
                }
                portName = mp.Groups[1].Value.ToUpperInvariant();
                baudRate = 115200;
                Match mb = NativeBaudRegex.Match(cmdLine);
                if (mb.Success)
                {
                    int.TryParse(mb.Groups[1].Value, out baudRate);
                }
                engineLabel = "Native Console";
            }
            else if (lowerName == "python.exe" || lowerName == "python3.exe")
            {
                if (MinitermCheckRegex.IsMatch(cmdLine))
                {
                    Match m = MinitermPortBaudRegex.Match(cmdLine);
                    if (!m.Success)
                    {
                        return null;
                    }
                    portName = m.Groups[1].Value.ToUpperInvariant();
                    baudRate = 9600;
                    if (m.Groups[2].Success)
                    {
                        int.TryParse(m.Groups[2].Value, out baudRate);
                    }
                    engineLabel = "pyserial";
                }
                else if (IdfCheckRegex.IsMatch(cmdLine))
                {
                    Match mp = FlagPortRegex.Match(cmdLine);
                    if (!mp.Success)
                    {
                        return null;
                    }
                    portName = mp.Groups[1].Value.ToUpperInvariant();
                    baudRate = 115200;
                    Match mb = FlagBaudRegex.Match(cmdLine);
                    if (mb.Success)
                    {
                        int.TryParse(mb.Groups[1].Value, out baudRate);
                    }
                    engineLabel = "ESP-IDF monitor";
                }
                else
                {
                    return null;
                }
            }
            else if (lowerName == "arduino-cli.exe")
            {
                if (!ArduinoMonitorRegex.IsMatch(cmdLine))
                {
                    return null;
                }
                Match mp = FlagPortRegex.Match(cmdLine);
                if (!mp.Success)
                {
                    return null;
                }
                portName = mp.Groups[1].Value.ToUpperInvariant();
                baudRate = 9600;
                Match mb = ArduinoBaudRegex.Match(cmdLine);
                if (mb.Success)
                {
                    int.TryParse(mb.Groups[1].Value, out baudRate);
                }
                engineLabel = "arduino-cli";
            }
            else if (lowerName == "putty.exe" || lowerName == "plink.exe")
            {
                if (!PuttySerialRegex.IsMatch(cmdLine))
                {
                    return null;
                }
                Match mp = ComWordRegex.Match(cmdLine);
                if (!mp.Success)
                {
                    return null;
                }
                portName = mp.Groups[1].Value.ToUpperInvariant();
                baudRate = 9600;
                Match mb = PuttyBaudRegex.Match(cmdLine);
                if (mb.Success)
                {
                    int.TryParse(mb.Groups[1].Value, out baudRate);
                }
                engineLabel = "PuTTY";
            }
            else
            {
                return null;
            }

            MonitorSession s = new MonitorSession();
            s.PortName = portName;
            s.BaudRate = baudRate;
            s.EngineLabel = engineLabel;
            s.HostLabel = ResolveHostLabel(ppid);
            s.StartedAt = startedAt;
            s.ResolvedPid = pid;
            s.IsExternal = true;
            s.IsUnknownHolder = false;
            return s;
        }

        private static string ResolveHostLabel(int ppid)
        {
            if (ppid <= 0)
            {
                return "Windows Console";
            }
            try
            {
                Process parent = Process.GetProcessById(ppid);
                string pn = (parent.ProcessName ?? "").ToLowerInvariant();
                if (pn == "windowsterminal" || pn == "openconsole")
                {
                    return "Windows Terminal";
                }
                if (pn == "powershell" || pn == "pwsh" || pn == "cmd")
                {
                    return "Terminal ngoài";
                }
            }
            catch
            {
            }
            return "Windows Console";
        }
    }

    internal sealed class DoubleBufferedListView : ListView
    {
        public DoubleBufferedListView()
        {
            this.DoubleBuffered = true;
            this.SetStyle(ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint, true);
        }
    }

    internal static class ToolLocator
    {
        public static string FindWindowsTerminal()
        {
            string local = Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                @"Microsoft\WindowsApps\wt.exe");
            if (File.Exists(local))
            {
                return local;
            }
            return FindInPath("wt.exe");
        }

        public static string FindNativeConsole()
        {
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;
            string p = Path.Combine(baseDir, "SerialMonitorConsole.exe");
            if (File.Exists(p))
            {
                return p;
            }
            return null;
        }

        public static string FindPythonForPySerial()
        {
            string[] candidates = new string[]
            {
                @"C:\Espressif\tools\python\venv\Scripts\python.exe"
            };
            for (int i = 0; i < candidates.Length; i++)
            {
                if (File.Exists(candidates[i]))
                {
                    return candidates[i];
                }
            }
            // Scan C:\Espressif\tools\python\* for venvs
            try
            {
                string pyRoot = @"C:\Espressif\tools\python";
                if (Directory.Exists(pyRoot))
                {
                    string[] dirs = Directory.GetDirectories(pyRoot);
                    for (int i = 0; i < dirs.Length; i++)
                    {
                        string venvPy = Path.Combine(dirs[i], @"venv\Scripts\python.exe");
                        if (File.Exists(venvPy))
                        {
                            return venvPy;
                        }
                    }
                }
            }
            catch
            {
            }
            return FindInPath("python.exe");
        }

        public static string FindArduinoCli()
        {
            string[] candidates = new string[]
            {
                @"C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe",
                Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                    @"Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe")
            };
            for (int i = 0; i < candidates.Length; i++)
            {
                if (File.Exists(candidates[i]))
                {
                    return candidates[i];
                }
            }
            return FindInPath("arduino-cli.exe");
        }

        private static string FindInPath(string exeName)
        {
            string pathEnv = Environment.GetEnvironmentVariable("PATH");
            if (string.IsNullOrEmpty(pathEnv))
            {
                return null;
            }
            string[] parts = pathEnv.Split(';');
            for (int i = 0; i < parts.Length; i++)
            {
                string dir = parts[i].Trim();
                if (dir.Length == 0)
                {
                    continue;
                }
                try
                {
                    string full = Path.Combine(dir, exeName);
                    if (File.Exists(full))
                    {
                        return full;
                    }
                }
                catch
                {
                }
            }
            return null;
        }
    }

    internal static class PortScanner
    {
        private static readonly Regex ComRegex = new Regex(@"\((COM\d+)\)", RegexOptions.IgnoreCase);

        private static string InferChipHint(string deviceId, string desc)
        {
            string id = (deviceId ?? "").ToUpperInvariant();
            string d = (desc ?? "").ToUpperInvariant();
            if (id.Contains("VID_303A&PID_1001")) return "ESP32 USB-JTAG";
            if (id.Contains("VID_303A")) return "Espressif ESP32";
            if (id.Contains("VID_1A86&PID_7523")) return "CH340";
            if (id.Contains("VID_1A86&PID_55D4")) return "CH9102";
            if (id.Contains("VID_10C4&PID_EA60")) return "CP2102";
            if (id.Contains("VID_0403&PID_6001")) return "FTDI";
            if (d.Contains("CH340")) return "CH340";
            if (d.Contains("CP210")) return "CP210x";
            return "";
        }

        public static int ExtractPortNumber(string portName)
        {
            int n = 9999;
            if (!string.IsNullOrEmpty(portName) && portName.StartsWith("COM", StringComparison.OrdinalIgnoreCase))
            {
                int.TryParse(portName.Substring(3), out n);
            }
            return n;
        }

        public static List<PortInfo> ScanPorts(bool probeBusy)
        {
            Dictionary<string, PortInfo> map = new Dictionary<string, PortInfo>(StringComparer.OrdinalIgnoreCase);

            try
            {
                string[] rawNames = SerialPort.GetPortNames();
                for (int i = 0; i < rawNames.Length; i++)
                {
                    string name = rawNames[i].Trim();
                    if (!map.ContainsKey(name))
                    {
                        PortInfo info = new PortInfo();
                        info.PortName = name.ToUpperInvariant();
                        info.Description = "Serial Port";
                        info.DeviceId = "";
                        info.ChipHint = "";
                        map[info.PortName] = info;
                    }
                }
            }
            catch
            {
            }

            try
            {
                using (ManagementObjectSearcher searcher = new ManagementObjectSearcher(
                    "SELECT Name, DeviceID FROM Win32_PnPEntity WHERE Name LIKE '%(COM%'"))
                {
                    foreach (ManagementObject obj in searcher.Get())
                    {
                        string name = obj["Name"] != null ? obj["Name"].ToString() : "";
                        string devId = obj["DeviceID"] != null ? obj["DeviceID"].ToString() : "";
                        Match m = ComRegex.Match(name);
                        if (!m.Success)
                        {
                            continue;
                        }
                        string portName = m.Groups[1].Value.ToUpperInvariant();
                        string cleanDesc = Regex.Replace(name, @"\s*\(COM\d+\)\s*", "", RegexOptions.IgnoreCase).Trim();
                        PortInfo info;
                        if (!map.TryGetValue(portName, out info))
                        {
                            info = new PortInfo();
                            info.PortName = portName;
                            map[portName] = info;
                        }
                        info.Description = cleanDesc;
                        info.DeviceId = devId;
                        info.ChipHint = InferChipHint(devId, cleanDesc);
                    }
                }
            }
            catch
            {
            }

            List<PortInfo> list = new List<PortInfo>(map.Values);
            list.Sort(delegate(PortInfo a, PortInfo b)
            {
                return ExtractPortNumber(a.PortName).CompareTo(ExtractPortNumber(b.PortName));
            });

            if (probeBusy)
            {
                for (int i = 0; i < list.Count; i++)
                {
                    list[i].IsBusy = IsPortBusy(list[i].PortName);
                }
            }
            return list;
        }

        [System.Runtime.InteropServices.DllImport("kernel32.dll", SetLastError = true, CharSet = System.Runtime.InteropServices.CharSet.Unicode)]
        private static extern IntPtr CreateFileW(
            string lpFileName,
            uint dwDesiredAccess,
            uint dwShareMode,
            IntPtr lpSecurityAttributes,
            uint dwCreationDisposition,
            uint dwFlagsAndAttributes,
            IntPtr hTemplateFile);

        [System.Runtime.InteropServices.DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool CloseHandle(IntPtr hObject);

        public static bool IsPortBusy(string portName)
        {
            // Probe with dwDesiredAccess = 0 (metadata/share check only) so we NEVER pulse DTR/RTS
            // or reset connected ESP32/ESP8266 boards just by refreshing the port dropdown.
            const uint OPEN_EXISTING = 3;
            const int ERROR_ACCESS_DENIED = 5;
            const int ERROR_SHARING_VIOLATION = 32;
            IntPtr h = CreateFileW(@"\\.\" + portName, 0, 0, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
            if (h == new IntPtr(-1))
            {
                int err = System.Runtime.InteropServices.Marshal.GetLastWin32Error();
                return (err == ERROR_ACCESS_DENIED || err == ERROR_SHARING_VIOLATION);
            }
            CloseHandle(h);
            return false;
        }
    }

    internal static class CommandBuilder
    {
        public static string QuoteArg(string arg)
        {
            if (arg == null)
            {
                return "\"\"";
            }
            if (arg.Length > 0 && arg.IndexOfAny(new char[] { ' ', '\t', '"' }) < 0)
            {
                return arg;
            }
            return "\"" + arg.Replace("\"", "\\\"") + "\"";
        }

        public static void BuildTargetCommand(
            string engine,
            string portName,
            int baudRate,
            string eol,
            bool localEcho,
            bool lineMode,
            bool noReset,
            string title,
            string pidFile,
            out string exePath,
            out string args)
        {
            if (engine == "pyserial")
            {
                string py = ToolLocator.FindPythonForPySerial();
                if (string.IsNullOrEmpty(py))
                {
                    throw new FileNotFoundException("Khong tim thay Python / pyserial. Hay chon engine Native Console.");
                }
                exePath = py;
                StringBuilder sb = new StringBuilder();
                sb.Append("-m serial.tools.miniterm ");
                sb.Append(QuoteArg(portName)).Append(" ");
                sb.Append(baudRate.ToString());
                sb.Append(" --eol ").Append(eol);
                if (localEcho)
                {
                    sb.Append(" --echo");
                }
                args = sb.ToString();
                return;
            }

            if (engine == "arduino")
            {
                string acli = ToolLocator.FindArduinoCli();
                if (string.IsNullOrEmpty(acli))
                {
                    throw new FileNotFoundException("Khong tim thay arduino-cli.exe. Hay chon engine Native Console.");
                }
                exePath = acli;
                args = string.Format("monitor -p {0} -c baudrate={1}", QuoteArg(portName), baudRate);
                return;
            }

            // Default: built-in Native Console
            string native = ToolLocator.FindNativeConsole();
            if (string.IsNullOrEmpty(native))
            {
                throw new FileNotFoundException("Khong tim thay SerialMonitorConsole.exe cung thu muc.");
            }
            exePath = native;
            StringBuilder nsb = new StringBuilder();
            nsb.Append("--port ").Append(QuoteArg(portName));
            nsb.Append(" --baud ").Append(baudRate.ToString());
            nsb.Append(" --eol ").Append(eol);
            if (localEcho) nsb.Append(" --echo");
            if (!lineMode) nsb.Append(" --raw");
            if (noReset) nsb.Append(" --no-reset");
            if (!string.IsNullOrEmpty(title)) nsb.Append(" --title ").Append(QuoteArg(title));
            if (!string.IsNullOrEmpty(pidFile)) nsb.Append(" --pidfile ").Append(QuoteArg(pidFile));
            args = nsb.ToString();
        }

        public static string BuildWtArgs(string title, string targetExe, string targetArgs)
        {
            return string.Format("-w new new-tab --title {0} -- {1} {2}",
                QuoteArg(title), QuoteArg(targetExe), targetArgs);
        }
    }

    internal sealed class RoundedPanel : Panel
    {
        public Color BorderColor = Color.FromArgb(51, 65, 85);
        public int CornerRadius = 10;

        public RoundedPanel()
        {
            this.SetStyle(
                ControlStyles.AllPaintingInWmPaint |
                ControlStyles.OptimizedDoubleBuffer |
                ControlStyles.UserPaint |
                ControlStyles.ResizeRedraw,
                true);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            Rectangle rect = new Rectangle(0, 0, this.Width - 1, this.Height - 1);
            using (GraphicsPath path = CreateRoundRect(rect, CornerRadius))
            using (SolidBrush bg = new SolidBrush(this.BackColor))
            using (Pen border = new Pen(BorderColor, 1f))
            {
                e.Graphics.FillPath(bg, path);
                e.Graphics.DrawPath(border, path);
            }
        }

        public static GraphicsPath CreateRoundRect(Rectangle r, int radius)
        {
            int d = radius * 2;
            GraphicsPath path = new GraphicsPath();
            if (radius <= 0)
            {
                path.AddRectangle(r);
                return path;
            }
            path.AddArc(r.X, r.Y, d, d, 180, 90);
            path.AddArc(r.Right - d, r.Y, d, d, 270, 90);
            path.AddArc(r.Right - d, r.Bottom - d, d, d, 0, 90);
            path.AddArc(r.X, r.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }

    internal sealed class MainForm : Form
    {
        private const int WM_DEVICECHANGE = 0x0219;

        // Palette (Modern dark slate developer theme)
        private static readonly Color BgWindow = Color.FromArgb(15, 23, 42);       // #0F172A
        private static readonly Color BgCard = Color.FromArgb(30, 41, 59);         // #1E293B
        private static readonly Color BgInput = Color.FromArgb(15, 23, 42);        // #0F172A
        private static readonly Color BorderSubtle = Color.FromArgb(51, 65, 85);   // #334155
        private static readonly Color TextPrimary = Color.FromArgb(248, 250, 252); // #F8FAFC
        private static readonly Color TextMuted = Color.FromArgb(148, 163, 184);   // #94A3B8
        private static readonly Color AccentBlue = Color.FromArgb(14, 165, 233);   // #0EA5E9
        private static readonly Color AccentBlueHover = Color.FromArgb(56, 189, 248);
        private static readonly Color AccentGreen = Color.FromArgb(16, 185, 129);  // #10B981
        private static readonly Color AccentAmber = Color.FromArgb(245, 158, 11);  // #F59E0B
        private static readonly Color AccentRed = Color.FromArgb(220, 38, 38);     // #DC2626
        private static readonly Color BgPill = Color.FromArgb(51, 65, 85);

        private AppSettings _settings;
        private List<PortInfo> _ports = new List<PortInfo>();
        private List<MonitorSession> _launchedSessions = new List<MonitorSession>();
        private List<MonitorSession> _activeSessions = new List<MonitorSession>();
        private int _scanInFlight = 0;
        private int _tickCount = 0;

        private ComboBox _cmbPort;
        private Button _btnRefresh;
        private Label _lblPortStatus;
        private Label _lblPortDot;
        private ComboBox _cmbBaud;
        private ComboBox _cmbEngine;
        private ComboBox _cmbHost;
        private ComboBox _cmbEol;
        private CheckBox _chkEcho;
        private CheckBox _chkLineMode;
        private CheckBox _chkNoReset;
        private Button _btnLaunch;
        private Label _lblSessHead;
        private ListView _lvSessions;
        private Button _btnCloseSel;
        private Button _btnCloseAll;
        private Label _lblFooter;
        private System.Windows.Forms.Timer _refreshTimer;
        private System.Windows.Forms.Timer _deviceTimer;
        private System.Windows.Forms.Timer _quickScanTimer;

        private readonly string[] _baudPresets = new string[]
        {
            "9600", "19200", "38400", "57600", "74880",
            "115200", "230400", "460800", "921600", "1000000", "2000000"
        };

        public MainForm()
        {
            _settings = AppSettings.Load();
            InitializeUi();
            ApplySettings();
            RefreshPorts(true);
            TriggerAsyncScan();
        }

        private void InitializeUi()
        {
            this.Text = "DSAd Serial Monitor Launcher";
            this.StartPosition = FormStartPosition.CenterScreen;
            this.ClientSize = new Size(680, 650);
            this.MinimumSize = new Size(660, 620);
            this.BackColor = BgWindow;
            this.ForeColor = TextPrimary;
            this.Font = new Font("Segoe UI", 9.5f, FontStyle.Regular);
            this.FormBorderStyle = FormBorderStyle.Sizable;
            this.MaximizeBox = true;

            try
            {
                string icoPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, @"..\assets\app.ico");
                if (!File.Exists(icoPath))
                {
                    icoPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "app.ico");
                }
                if (File.Exists(icoPath))
                {
                    this.Icon = new Icon(icoPath);
                }
                else
                {
                    this.Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
                }
            }
            catch
            {
            }

            // Header
            Panel header = new Panel();
            header.Dock = DockStyle.Top;
            header.Height = 68;
            header.BackColor = Color.FromArgb(11, 18, 34);
            header.Paint += delegate(object s, PaintEventArgs e)
            {
                using (Pen p = new Pen(BorderSubtle, 1f))
                {
                    e.Graphics.DrawLine(p, 0, header.Height - 1, header.Width, header.Height - 1);
                }
            };

            Label lblTitle = new Label();
            lblTitle.Text = "DSAd Serial Monitor";
            lblTitle.Font = new Font("Segoe UI", 15f, FontStyle.Bold);
            lblTitle.ForeColor = TextPrimary;
            lblTitle.AutoSize = true;
            lblTitle.Location = new Point(22, 12);

            Label lblSubtitle = new Label();
            lblSubtitle.Text = "Chọn cổng COM và baud rate để mở Serial Monitor trong cửa sổ terminal mới";
            lblSubtitle.Font = new Font("Segoe UI", 9f, FontStyle.Regular);
            lblSubtitle.ForeColor = TextMuted;
            lblSubtitle.AutoSize = true;
            lblSubtitle.Location = new Point(24, 41);

            Label lblVer = new Label();
            lblVer.Text = "NATIVE WIN32";
            lblVer.Font = new Font("Segoe UI", 7.5f, FontStyle.Bold);
            lblVer.ForeColor = Color.FromArgb(125, 211, 252);
            lblVer.BackColor = Color.FromArgb(12, 74, 110);
            lblVer.TextAlign = ContentAlignment.MiddleCenter;
            lblVer.Size = new Size(92, 22);
            lblVer.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            lblVer.Location = new Point(header.Width - 114, 23);

            header.Controls.Add(lblTitle);
            header.Controls.Add(lblSubtitle);
            header.Controls.Add(lblVer);
            this.Controls.Add(header);

            // Card 1: Connection settings
            RoundedPanel cardConn = new RoundedPanel();
            cardConn.BackColor = BgCard;
            cardConn.Location = new Point(20, 84);
            cardConn.Size = new Size(640, 224);
            cardConn.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            this.Controls.Add(cardConn);

            Label lblConnHead = new Label();
            lblConnHead.Text = "CẤU HÌNH KẾT NỐI";
            lblConnHead.Font = new Font("Segoe UI", 8f, FontStyle.Bold);
            lblConnHead.ForeColor = Color.FromArgb(56, 189, 248);
            lblConnHead.AutoSize = true;
            lblConnHead.Location = new Point(18, 13);
            cardConn.Controls.Add(lblConnHead);

            // Port row
            Label lblPort = new Label();
            lblPort.Text = "Cổng COM";
            lblPort.ForeColor = TextMuted;
            lblPort.AutoSize = true;
            lblPort.Location = new Point(18, 38);
            cardConn.Controls.Add(lblPort);

            _cmbPort = new ComboBox();
            _cmbPort.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbPort.FlatStyle = FlatStyle.Flat;
            _cmbPort.BackColor = BgInput;
            _cmbPort.ForeColor = TextPrimary;
            _cmbPort.Font = new Font("Segoe UI", 9.5f, FontStyle.Regular);
            _cmbPort.Location = new Point(18, 59);
            _cmbPort.Size = new Size(494, 28);
            _cmbPort.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            AttachDarkComboBox(_cmbPort);
            _cmbPort.SelectedIndexChanged += delegate
            {
                UpdatePortStatusIndicator();
            };
            cardConn.Controls.Add(_cmbPort);

            _btnRefresh = CreateStyledButton("Làm mới", BgPill, Color.FromArgb(71, 85, 105), TextPrimary);
            _btnRefresh.Location = new Point(522, 58);
            _btnRefresh.Size = new Size(100, 29);
            _btnRefresh.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            _btnRefresh.Click += delegate
            {
                RefreshPorts(true);
            };
            cardConn.Controls.Add(_btnRefresh);

            _lblPortDot = new Label();
            _lblPortDot.Text = "●";
            _lblPortDot.Font = new Font("Segoe UI", 9f, FontStyle.Bold);
            _lblPortDot.ForeColor = TextMuted;
            _lblPortDot.AutoSize = true;
            _lblPortDot.Location = new Point(18, 91);
            cardConn.Controls.Add(_lblPortDot);

            _lblPortStatus = new Label();
            _lblPortStatus.UseMnemonic = false;
            _lblPortStatus.Text = "Đang quét cổng COM...";
            _lblPortStatus.Font = new Font("Segoe UI", 8.5f, FontStyle.Regular);
            _lblPortStatus.ForeColor = TextMuted;
            _lblPortStatus.AutoSize = true;
            _lblPortStatus.Location = new Point(35, 92);
            cardConn.Controls.Add(_lblPortStatus);

            // Baud rate row
            Label lblBaud = new Label();
            lblBaud.Text = "Baud Rate (nhập tay hoặc chọn nhanh)";
            lblBaud.ForeColor = TextMuted;
            lblBaud.AutoSize = true;
            lblBaud.Location = new Point(18, 120);
            cardConn.Controls.Add(lblBaud);

            _cmbBaud = new ComboBox();
            _cmbBaud.DropDownStyle = ComboBoxStyle.DropDown;
            _cmbBaud.FlatStyle = FlatStyle.Flat;
            _cmbBaud.BackColor = BgInput;
            _cmbBaud.ForeColor = TextPrimary;
            _cmbBaud.Font = new Font("Cascadia Mono", 10f, FontStyle.Regular);
            _cmbBaud.Location = new Point(18, 141);
            _cmbBaud.Size = new Size(180, 28);
            for (int i = 0; i < _baudPresets.Length; i++)
            {
                _cmbBaud.Items.Add(_baudPresets[i]);
            }
            cardConn.Controls.Add(_cmbBaud);

            string[] quickBauds = new string[] { "115200", "230400", "74880", "921600" };
            int pillX = 212;
            for (int i = 0; i < quickBauds.Length; i++)
            {
                string val = quickBauds[i];
                Button pill = CreateStyledButton(val, BgPill, Color.FromArgb(71, 85, 105), TextPrimary);
                pill.Font = new Font("Segoe UI", 8.5f, FontStyle.Regular);
                pill.Location = new Point(pillX, 141);
                pill.Size = new Size(74, 28);
                pill.Click += delegate
                {
                    _cmbBaud.Text = val;
                };
                cardConn.Controls.Add(pill);
                pillX += 80;
            }

            // Hint label
            Label lblHint = new Label();
            lblHint.Text = "Gợi ý DSAd: ESP32-C3 TX thường dùng 115200  •  ESP8266EX RX thường dùng 230400";
            lblHint.Font = new Font("Segoe UI", 8.2f, FontStyle.Italic);
            lblHint.ForeColor = TextMuted;
            lblHint.AutoSize = true;
            lblHint.Location = new Point(18, 182);
            cardConn.Controls.Add(lblHint);

            // Card 2: Terminal & Serial Options
            RoundedPanel cardOpt = new RoundedPanel();
            cardOpt.BackColor = BgCard;
            cardOpt.Location = new Point(20, 320);
            cardOpt.Size = new Size(640, 114);
            cardOpt.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            this.Controls.Add(cardOpt);

            Label lblOptHead = new Label();
            lblOptHead.UseMnemonic = false;
            lblOptHead.Text = "TÙY CHỌN TERMINAL & GIAO TIẾP";
            lblOptHead.Font = new Font("Segoe UI", 8f, FontStyle.Bold);
            lblOptHead.ForeColor = Color.FromArgb(56, 189, 248);
            lblOptHead.AutoSize = true;
            lblOptHead.Location = new Point(18, 12);
            cardOpt.Controls.Add(lblOptHead);

            Label lblEngine = new Label();
            lblEngine.Text = "Công cụ Monitor";
            lblEngine.ForeColor = TextMuted;
            lblEngine.Font = new Font("Segoe UI", 8.5f);
            lblEngine.AutoSize = true;
            lblEngine.Location = new Point(18, 33);
            cardOpt.Controls.Add(lblEngine);

            _cmbEngine = new ComboBox();
            _cmbEngine.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbEngine.FlatStyle = FlatStyle.Flat;
            _cmbEngine.BackColor = BgInput;
            _cmbEngine.ForeColor = TextPrimary;
            _cmbEngine.Location = new Point(18, 52);
            _cmbEngine.Size = new Size(216, 26);
            _cmbEngine.Items.Add("Native Console (Tích hợp)");
            _cmbEngine.Items.Add("pyserial miniterm");
            _cmbEngine.Items.Add("arduino-cli monitor");
            AttachDarkComboBox(_cmbEngine);
            cardOpt.Controls.Add(_cmbEngine);

            Label lblHost = new Label();
            lblHost.Text = "Cửa sổ Terminal";
            lblHost.ForeColor = TextMuted;
            lblHost.Font = new Font("Segoe UI", 8.5f);
            lblHost.AutoSize = true;
            lblHost.Location = new Point(250, 33);
            cardOpt.Controls.Add(lblHost);

            _cmbHost = new ComboBox();
            _cmbHost.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbHost.FlatStyle = FlatStyle.Flat;
            _cmbHost.BackColor = BgInput;
            _cmbHost.ForeColor = TextPrimary;
            _cmbHost.Location = new Point(250, 52);
            _cmbHost.Size = new Size(220, 26);
            _cmbHost.Items.Add("Windows Terminal (wt.exe)");
            _cmbHost.Items.Add("Windows Console (conhost)");
            AttachDarkComboBox(_cmbHost);
            cardOpt.Controls.Add(_cmbHost);

            Label lblEol = new Label();
            lblEol.Text = "Kết thúc dòng (EOL)";
            lblEol.ForeColor = TextMuted;
            lblEol.Font = new Font("Segoe UI", 8.5f);
            lblEol.AutoSize = true;
            lblEol.Location = new Point(486, 33);
            cardOpt.Controls.Add(lblEol);

            _cmbEol = new ComboBox();
            _cmbEol.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbEol.FlatStyle = FlatStyle.Flat;
            _cmbEol.BackColor = BgInput;
            _cmbEol.ForeColor = TextPrimary;
            _cmbEol.Location = new Point(486, 52);
            _cmbEol.Size = new Size(136, 26);
            _cmbEol.Items.Add("LF");
            _cmbEol.Items.Add("CRLF");
            _cmbEol.Items.Add("CR");
            AttachDarkComboBox(_cmbEol);
            cardOpt.Controls.Add(_cmbEol);

            _chkEcho = new CheckBox();
            _chkEcho.Text = "Local Echo (hiện chữ gửi)";
            _chkEcho.ForeColor = TextPrimary;
            _chkEcho.Font = new Font("Segoe UI", 8.75f);
            _chkEcho.AutoSize = true;
            _chkEcho.Location = new Point(18, 86);
            cardOpt.Controls.Add(_chkEcho);

            _chkLineMode = new CheckBox();
            _chkLineMode.Text = "Chế độ dòng (paste 16KB+)";
            _chkLineMode.ForeColor = TextPrimary;
            _chkLineMode.Font = new Font("Segoe UI", 8.75f);
            _chkLineMode.AutoSize = true;
            _chkLineMode.Location = new Point(214, 86);
            cardOpt.Controls.Add(_chkLineMode);

            _chkNoReset = new CheckBox();
            _chkNoReset.Text = "Không reset mạch (DTR/RTS Off)";
            _chkNoReset.ForeColor = TextPrimary;
            _chkNoReset.Font = new Font("Segoe UI", 8.75f);
            _chkNoReset.AutoSize = true;
            _chkNoReset.Location = new Point(416, 86);
            cardOpt.Controls.Add(_chkNoReset);

            // Primary Launch Button
            _btnLaunch = CreateStyledButton("▶  Mở Serial Monitor trong cửa sổ Terminal mới", AccentBlue, AccentBlueHover, Color.White);
            _btnLaunch.Font = new Font("Segoe UI", 10.5f, FontStyle.Bold);
            _btnLaunch.Location = new Point(20, 444);
            _btnLaunch.Size = new Size(640, 42);
            _btnLaunch.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            _btnLaunch.Click += delegate
            {
                LaunchSelectedMonitor();
            };
            this.Controls.Add(_btnLaunch);

            // Card 3: Active Sessions
            RoundedPanel cardSessions = new RoundedPanel();
            cardSessions.BackColor = BgCard;
            cardSessions.Location = new Point(20, 496);
            cardSessions.Size = new Size(640, 128);
            cardSessions.Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right;
            this.Controls.Add(cardSessions);

            _lblSessHead = new Label();
            _lblSessHead.Text = "PHIÊN ĐANG MỞ (0)";
            _lblSessHead.Font = new Font("Segoe UI", 8f, FontStyle.Bold);
            _lblSessHead.ForeColor = Color.FromArgb(56, 189, 248);
            _lblSessHead.AutoSize = true;
            _lblSessHead.Location = new Point(18, 10);
            cardSessions.Controls.Add(_lblSessHead);

            _btnCloseSel = CreateStyledButton("Đóng phiên", BgPill, AccentRed, TextPrimary);
            _btnCloseSel.Font = new Font("Segoe UI", 8f);
            _btnCloseSel.Location = new Point(450, 6);
            _btnCloseSel.Size = new Size(84, 22);
            _btnCloseSel.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            _btnCloseSel.Click += delegate
            {
                CloseSelectedSession();
            };
            cardSessions.Controls.Add(_btnCloseSel);

            _btnCloseAll = CreateStyledButton("Đóng tất cả", BgPill, AccentRed, TextPrimary);
            _btnCloseAll.Font = new Font("Segoe UI", 8f);
            _btnCloseAll.Location = new Point(540, 6);
            _btnCloseAll.Size = new Size(84, 22);
            _btnCloseAll.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            _btnCloseAll.Click += delegate
            {
                CloseAllSessions();
            };
            cardSessions.Controls.Add(_btnCloseAll);

            _lvSessions = new DoubleBufferedListView();
            _lvSessions.View = View.Details;
            _lvSessions.FullRowSelect = true;
            _lvSessions.GridLines = false;
            _lvSessions.HeaderStyle = ColumnHeaderStyle.Nonclickable;
            _lvSessions.BackColor = BgInput;
            _lvSessions.ForeColor = TextPrimary;
            _lvSessions.BorderStyle = BorderStyle.None;
            _lvSessions.OwnerDraw = true;
            _lvSessions.Font = new Font("Segoe UI", 8.5f);
            _lvSessions.Location = new Point(18, 33);
            _lvSessions.Size = new Size(604, 84);
            _lvSessions.Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right;
            _lvSessions.Columns.Add("Cổng", 64);
            _lvSessions.Columns.Add("Baud", 74);
            _lvSessions.Columns.Add("Công cụ", 122);
            _lvSessions.Columns.Add("Terminal", 164);
            _lvSessions.Columns.Add("Thời gian", 74);
            _lvSessions.Columns.Add("Trạng thái", 106);
            AttachDarkListView(_lvSessions);
            cardSessions.Controls.Add(_lvSessions);

            // Footer status bar
            _lblFooter = new Label();
            _lblFooter.Text = "Sẵn sàng. Phím tắt: F5 làm mới cổng • Enter mở monitor";
            _lblFooter.Font = new Font("Segoe UI", 8f);
            _lblFooter.ForeColor = TextMuted;
            _lblFooter.Dock = DockStyle.Bottom;
            _lblFooter.Height = 20;
            _lblFooter.Padding = new Padding(22, 2, 0, 0);
            this.Controls.Add(_lblFooter);

            this.AcceptButton = _btnLaunch;
            this.KeyPreview = true;
            this.KeyDown += delegate(object s, KeyEventArgs e)
            {
                if (e.KeyCode == Keys.F5)
                {
                    RefreshPorts(true);
                    TriggerAsyncScan();
                    e.Handled = true;
                }
            };

            _refreshTimer = new System.Windows.Forms.Timer();
            _refreshTimer.Interval = 1000;
            _refreshTimer.Tick += delegate
            {
                _tickCount++;
                RenderSessionsList();
                if (_tickCount % 2 == 0)
                {
                    TriggerAsyncScan();
                }
            };
            _refreshTimer.Start();

            _deviceTimer = new System.Windows.Forms.Timer();
            _deviceTimer.Interval = 600;
            _deviceTimer.Tick += delegate
            {
                _deviceTimer.Stop();
                RefreshPorts(true);
                TriggerAsyncScan();
            };

            _quickScanTimer = new System.Windows.Forms.Timer();
            _quickScanTimer.Interval = 500;
            _quickScanTimer.Tick += delegate
            {
                _quickScanTimer.Stop();
                TriggerAsyncScan();
            };
        }

        private static void AttachDarkComboBox(ComboBox cmb)
        {
            cmb.DrawMode = DrawMode.OwnerDrawFixed;
            cmb.ItemHeight = 20;
            cmb.DrawItem += delegate(object s, DrawItemEventArgs e)
            {
                bool isEdit = ((e.State & DrawItemState.ComboBoxEdit) == DrawItemState.ComboBoxEdit);
                bool isSel = ((e.State & DrawItemState.Selected) == DrawItemState.Selected) && !isEdit;
                Color bg = isSel ? AccentBlue : BgInput;
                Color fg = TextPrimary;
                using (SolidBrush br = new SolidBrush(bg))
                {
                    e.Graphics.FillRectangle(br, e.Bounds);
                }
                if (e.Index >= 0 && e.Index < cmb.Items.Count)
                {
                    string txt = cmb.Items[e.Index].ToString();
                    Rectangle textRect = new Rectangle(e.Bounds.X + 6, e.Bounds.Y, e.Bounds.Width - 10, e.Bounds.Height);
                    TextRenderer.DrawText(e.Graphics, txt, cmb.Font, textRect, fg,
                        TextFormatFlags.VerticalCenter | TextFormatFlags.Left | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
                }
            };
        }

        private static void AttachDarkListView(ListView lv)
        {
            lv.DrawColumnHeader += delegate(object s, DrawListViewColumnHeaderEventArgs e)
            {
                using (SolidBrush bg = new SolidBrush(Color.FromArgb(24, 34, 52)))
                using (Pen border = new Pen(BorderSubtle, 1f))
                {
                    e.Graphics.FillRectangle(bg, e.Bounds);
                    e.Graphics.DrawLine(border, e.Bounds.Left, e.Bounds.Bottom - 1, e.Bounds.Right, e.Bounds.Bottom - 1);
                }
                Rectangle textRect = new Rectangle(e.Bounds.X + 6, e.Bounds.Y, e.Bounds.Width - 8, e.Bounds.Height);
                using (Font hdrFont = new Font("Segoe UI", 8.2f, FontStyle.Bold))
                {
                    TextRenderer.DrawText(e.Graphics, e.Header.Text, hdrFont,
                        textRect, TextMuted, TextFormatFlags.VerticalCenter | TextFormatFlags.Left | TextFormatFlags.NoPrefix);
                }
            };
            lv.DrawItem += delegate(object s, DrawListViewItemEventArgs e)
            {
                Color bg = e.Item.Selected ? Color.FromArgb(14, 74, 110) : BgInput;
                using (SolidBrush br = new SolidBrush(bg))
                {
                    e.Graphics.FillRectangle(br, e.Bounds);
                }
            };
            lv.DrawSubItem += delegate(object s, DrawListViewSubItemEventArgs e)
            {
                Color bg = e.Item.Selected ? Color.FromArgb(14, 74, 110) : BgInput;
                using (SolidBrush br = new SolidBrush(bg))
                {
                    e.Graphics.FillRectangle(br, e.Bounds);
                }
                string txt = e.SubItem.Text ?? "";
                Color fg;
                if (e.ColumnIndex == 5)
                {
                    fg = e.Item.ForeColor;
                }
                else if (txt == "—")
                {
                    fg = TextMuted;
                }
                else
                {
                    fg = TextPrimary;
                }
                Rectangle textRect = new Rectangle(e.Bounds.X + 6, e.Bounds.Y, e.Bounds.Width - 8, e.Bounds.Height);
                TextRenderer.DrawText(e.Graphics, txt, lv.Font, textRect, fg,
                    TextFormatFlags.VerticalCenter | TextFormatFlags.Left | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix);
            };
        }

        private Button CreateStyledButton(string text, Color bg, Color hover, Color fg)
        {
            Button btn = new Button();
            btn.Text = text;
            btn.FlatStyle = FlatStyle.Flat;
            btn.FlatAppearance.BorderSize = 0;
            btn.FlatAppearance.MouseOverBackColor = hover;
            btn.BackColor = bg;
            btn.ForeColor = fg;
            btn.Cursor = Cursors.Hand;
            btn.UseVisualStyleBackColor = false;
            return btn;
        }

        protected override void WndProc(ref Message m)
        {
            base.WndProc(ref m);
            if (m.Msg == WM_DEVICECHANGE && _deviceTimer != null)
            {
                _deviceTimer.Stop();
                _deviceTimer.Start();
            }
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            SaveSettingsFromUi();
            if (_refreshTimer != null) _refreshTimer.Stop();
            if (_deviceTimer != null) _deviceTimer.Stop();
            if (_quickScanTimer != null) _quickScanTimer.Stop();
            base.OnFormClosing(e);
        }

        private void ApplySettings()
        {
            _cmbBaud.Text = _settings.LastBaud.ToString();

            if (_settings.Engine == "pyserial") _cmbEngine.SelectedIndex = 1;
            else if (_settings.Engine == "arduino") _cmbEngine.SelectedIndex = 2;
            else _cmbEngine.SelectedIndex = 0;

            bool hasWt = !string.IsNullOrEmpty(ToolLocator.FindWindowsTerminal());
            if (_settings.TerminalHost == "conhost" || !hasWt) _cmbHost.SelectedIndex = 1;
            else _cmbHost.SelectedIndex = 0;

            int eolIdx = _cmbEol.Items.IndexOf(_settings.Eol.ToUpperInvariant());
            _cmbEol.SelectedIndex = (eolIdx >= 0) ? eolIdx : 0;

            _chkEcho.Checked = _settings.LocalEcho;
            _chkLineMode.Checked = _settings.LineMode;
            _chkNoReset.Checked = _settings.NoReset;
        }

        private string SelectedEngineKey()
        {
            if (_cmbEngine.SelectedIndex == 1) return "pyserial";
            if (_cmbEngine.SelectedIndex == 2) return "arduino";
            return "native";
        }

        private string SelectedHostKey()
        {
            return (_cmbHost.SelectedIndex == 0) ? "wt" : "conhost";
        }

        private void SaveSettingsFromUi()
        {
            PortInfo pi = _cmbPort.SelectedItem as PortInfo;
            if (pi != null)
            {
                _settings.LastPort = pi.PortName;
            }
            int baud;
            if (int.TryParse(_cmbBaud.Text.Trim(), out baud) && baud >= 300 && baud <= 4000000)
            {
                _settings.LastBaud = baud;
            }
            _settings.Engine = SelectedEngineKey();
            _settings.TerminalHost = SelectedHostKey();
            _settings.Eol = _cmbEol.SelectedItem != null ? _cmbEol.SelectedItem.ToString() : "LF";
            _settings.LocalEcho = _chkEcho.Checked;
            _settings.LineMode = _chkLineMode.Checked;
            _settings.NoReset = _chkNoReset.Checked;
            _settings.Save();
        }

        private void RefreshPorts(bool probeBusy)
        {
            string prevSelected = _settings.LastPort;
            PortInfo cur = _cmbPort.SelectedItem as PortInfo;
            if (cur != null)
            {
                prevSelected = cur.PortName;
            }

            _ports = PortScanner.ScanPorts(probeBusy);
            _cmbPort.BeginUpdate();
            _cmbPort.Items.Clear();
            int selIdx = -1;
            for (int i = 0; i < _ports.Count; i++)
            {
                _cmbPort.Items.Add(_ports[i]);
                if (!string.IsNullOrEmpty(prevSelected) &&
                    string.Equals(_ports[i].PortName, prevSelected, StringComparison.OrdinalIgnoreCase))
                {
                    selIdx = i;
                }
            }
            if (_ports.Count > 0)
            {
                _cmbPort.SelectedIndex = (selIdx >= 0) ? selIdx : 0;
            }
            _cmbPort.EndUpdate();
            UpdatePortStatusIndicator();
        }

        private void UpdatePortStatusIndicator()
        {
            PortInfo pi = _cmbPort.SelectedItem as PortInfo;
            if (pi == null)
            {
                _lblPortDot.ForeColor = AccentAmber;
                _lblPortStatus.ForeColor = AccentAmber;
                _lblPortStatus.Text = "Không phát hiện cổng COM nào. Hãy cắm USB thiết bị và nhấn Làm mới (F5).";
                _btnLaunch.Enabled = false;
                return;
            }

            _btnLaunch.Enabled = true;
            if (pi.IsBusy)
            {
                _lblPortDot.ForeColor = AccentAmber;
                _lblPortStatus.ForeColor = AccentAmber;
                _lblPortStatus.Text = string.Format("Phát hiện {0} cổng — {1} hiện đang bận (có thể đang mở monitor khác).", _ports.Count, pi.PortName);
            }
            else
            {
                _lblPortDot.ForeColor = AccentGreen;
                _lblPortStatus.ForeColor = AccentGreen;
                string extra = string.IsNullOrEmpty(pi.DeviceId) ? "" : (" • " + ShortenDeviceId(pi.DeviceId));
                _lblPortStatus.Text = string.Format("Sẵn sàng • Tìm thấy {0} cổng COM{1}", _ports.Count, extra);
            }
        }

        private static string ShortenDeviceId(string id)
        {
            Match m = Regex.Match(id, @"VID_[0-9A-F]{4}&PID_[0-9A-F]{4}", RegexOptions.IgnoreCase);
            return m.Success ? m.Value.ToUpperInvariant() : "";
        }

        private void LaunchSelectedMonitor()
        {
            if (_cmbPort.SelectedItem == null)
            {
                MessageBox.Show(this, "Vui lòng chọn một cổng COM hợp lệ.", "Thiếu cổng COM",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            PortInfo pi = _cmbPort.SelectedItem as PortInfo;

            bool alreadyOpen = pi.IsBusy;
            if (!alreadyOpen)
            {
                for (int i = 0; i < _activeSessions.Count; i++)
                {
                    if (string.Equals(_activeSessions[i].PortName, pi.PortName, StringComparison.OrdinalIgnoreCase))
                    {
                        alreadyOpen = true;
                        break;
                    }
                }
            }
            if (alreadyOpen)
            {
                DialogResult ans = MessageBox.Show(
                    this,
                    string.Format("Cổng {0} hiện đang được mở bởi một phiên khác.\nBạn vẫn muốn mở thêm cửa sổ monitor mới?", pi.PortName),
                    "Cổng đang bận",
                    MessageBoxButtons.YesNo,
                    MessageBoxIcon.Warning,
                    MessageBoxDefaultButton.Button2);
                if (ans != DialogResult.Yes)
                {
                    return;
                }
            }

            int baud;
            if (!int.TryParse(_cmbBaud.Text.Trim(), out baud) || baud < 300 || baud > 4000000)
            {
                MessageBox.Show(this, "Baud rate phải là số nguyên từ 300 đến 4000000.", "Baud rate không hợp lệ",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
                _cmbBaud.Focus();
                return;
            }

            SaveSettingsFromUi();

            string engine = SelectedEngineKey();
            string host = SelectedHostKey();
            string eol = _cmbEol.SelectedItem != null ? _cmbEol.SelectedItem.ToString() : "LF";
            string title = string.Format("DSAd Monitor • {0} @ {1}", pi.PortName, baud);
            string pidFile = (engine == "native")
                ? Path.Combine(Path.GetTempPath(), string.Format("dsad_mon_{0}_{1}.pid", pi.PortName, Guid.NewGuid().ToString("N").Substring(0, 8)))
                : null;

            string targetExe;
            string targetArgs;
            try
            {
                CommandBuilder.BuildTargetCommand(
                    engine, pi.PortName, baud, eol,
                    _chkEcho.Checked, _chkLineMode.Checked, _chkNoReset.Checked,
                    title, pidFile, out targetExe, out targetArgs);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, ex.Message, "Không thể khởi tạo monitor",
                    MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }

            try
            {
                Process proc;
                string hostLabel;
                string wtPath = ToolLocator.FindWindowsTerminal();
                if (host == "wt" && !string.IsNullOrEmpty(wtPath))
                {
                    ProcessStartInfo psi = new ProcessStartInfo();
                    psi.FileName = wtPath;
                    psi.Arguments = CommandBuilder.BuildWtArgs(title, targetExe, targetArgs);
                    psi.UseShellExecute = false;
                    psi.WorkingDirectory = AppDomain.CurrentDomain.BaseDirectory;
                    proc = Process.Start(psi);
                    hostLabel = "Windows Terminal";
                }
                else
                {
                    ProcessStartInfo psi = new ProcessStartInfo();
                    psi.FileName = targetExe;
                    psi.Arguments = targetArgs;
                    psi.UseShellExecute = true;
                    psi.WorkingDirectory = AppDomain.CurrentDomain.BaseDirectory;
                    proc = Process.Start(psi);
                    hostLabel = "Windows Console";
                }

                MonitorSession sess = new MonitorSession();
                sess.PortName = pi.PortName;
                sess.BaudRate = baud;
                sess.EngineLabel = (engine == "pyserial") ? "pyserial" : (engine == "arduino" ? "arduino-cli" : "Native Console");
                sess.HostLabel = hostLabel;
                sess.StartedAt = DateTime.Now;
                sess.DirectProcess = proc;
                sess.PidFile = pidFile;
                sess.IsExternal = false;
                sess.IsUnknownHolder = false;
                _launchedSessions.Add(sess);
                _activeSessions.Add(sess);
                RenderSessionsList();
                ScheduleQuickScan(500);
                _tickCount = 1; // Next 1s timer tick also triggers a background scan
                _lblFooter.Text = string.Format("Đã mở {0} @ {1} baud trong {2} lúc {3:HH:mm:ss}.",
                    pi.PortName, baud, hostLabel, DateTime.Now);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, "Không mở được cửa sổ terminal mới:\n" + ex.Message,
                    "Lỗi khởi chạy", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void ScheduleQuickScan(int delayMs)
        {
            if (_quickScanTimer == null)
            {
                return;
            }
            _quickScanTimer.Stop();
            _quickScanTimer.Interval = delayMs;
            _quickScanTimer.Start();
        }

        private void TriggerAsyncScan()
        {
            if (Interlocked.CompareExchange(ref _scanInFlight, 1, 0) != 0)
            {
                return;
            }

            List<string> portNames = new List<string>(_ports.Count);
            for (int i = 0; i < _ports.Count; i++)
            {
                portNames.Add(_ports[i].PortName);
            }

            ThreadPool.QueueUserWorkItem(delegate
            {
                List<MonitorSession> discovered = new List<MonitorSession>();
                Dictionary<string, bool> busyMap = new Dictionary<string, bool>(StringComparer.OrdinalIgnoreCase);
                try
                {
                    discovered = SessionScanner.ScanRunningMonitors();
                    for (int i = 0; i < portNames.Count; i++)
                    {
                        busyMap[portNames[i]] = PortScanner.IsPortBusy(portNames[i]);
                    }
                }
                catch
                {
                }
                finally
                {
                    Interlocked.Exchange(ref _scanInFlight, 0);
                }

                try
                {
                    if (!this.IsDisposed && this.IsHandleCreated)
                    {
                        this.BeginInvoke((MethodInvoker)delegate
                        {
                            if (!this.IsDisposed)
                            {
                                ApplyScanResults(discovered, busyMap);
                            }
                        });
                    }
                }
                catch
                {
                }
            });
        }

        private void RunSyncScanOnce()
        {
            List<MonitorSession> discovered = SessionScanner.ScanRunningMonitors();
            Dictionary<string, bool> busyMap = new Dictionary<string, bool>(StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < _ports.Count; i++)
            {
                busyMap[_ports[i].PortName] = PortScanner.IsPortBusy(_ports[i].PortName);
            }
            ApplyScanResults(discovered, busyMap);
        }

        private void ApplyScanResults(List<MonitorSession> discovered, Dictionary<string, bool> busyMap)
        {
            bool busyChanged = false;
            for (int i = 0; i < _ports.Count; i++)
            {
                bool isBusy;
                if (busyMap.TryGetValue(_ports[i].PortName, out isBusy))
                {
                    if (_ports[i].IsBusy != isBusy)
                    {
                        _ports[i].IsBusy = isBusy;
                        busyChanged = true;
                    }
                }
            }
            if (busyChanged && !_cmbPort.DroppedDown)
            {
                _cmbPort.Invalidate();
                UpdatePortStatusIndicator();
            }

            for (int i = 0; i < _launchedSessions.Count; i++)
            {
                _launchedSessions[i].ResolvePidFromFile();
            }

            List<MonitorSession> merged = new List<MonitorSession>();
            HashSet<string> coveredPorts = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            HashSet<int> alivePids = new HashSet<int>();

            for (int i = 0; i < discovered.Count; i++)
            {
                MonitorSession d = discovered[i];
                for (int j = 0; j < _launchedSessions.Count; j++)
                {
                    MonitorSession ls = _launchedSessions[j];
                    bool pidMatch = (ls.ResolvedPid > 0 && ls.ResolvedPid == d.ResolvedPid);
                    bool pendingMatch = (ls.ResolvedPid <= 0 &&
                        string.Equals(ls.PortName, d.PortName, StringComparison.OrdinalIgnoreCase) &&
                        ls.BaudRate == d.BaudRate &&
                        (DateTime.Now - ls.StartedAt).TotalSeconds < 15.0);
                    if (pidMatch || pendingMatch)
                    {
                        ls.ResolvedPid = d.ResolvedPid;
                        d.PidFile = ls.PidFile;
                        if (!string.IsNullOrEmpty(ls.HostLabel) &&
                            (d.HostLabel == "Windows Console" || string.IsNullOrEmpty(d.HostLabel)))
                        {
                            d.HostLabel = ls.HostLabel;
                        }
                        d.IsExternal = false;
                        break;
                    }
                }
                merged.Add(d);
                coveredPorts.Add(d.PortName);
                if (d.ResolvedPid > 0)
                {
                    alivePids.Add(d.ResolvedPid);
                }
            }

            for (int i = _launchedSessions.Count - 1; i >= 0; i--)
            {
                MonitorSession ls = _launchedSessions[i];
                bool keepAlive = (ls.ResolvedPid > 0 && alivePids.Contains(ls.ResolvedPid));
                bool keepPending = (ls.ResolvedPid <= 0 && (DateTime.Now - ls.StartedAt).TotalSeconds < 6.0);
                if (!keepAlive && !keepPending)
                {
                    _launchedSessions.RemoveAt(i);
                    continue;
                }
                if (keepPending && !coveredPorts.Contains(ls.PortName))
                {
                    merged.Add(ls);
                    coveredPorts.Add(ls.PortName);
                }
            }

            for (int i = 0; i < _ports.Count; i++)
            {
                PortInfo p = _ports[i];
                if (p.IsBusy && !coveredPorts.Contains(p.PortName))
                {
                    MonitorSession ext = new MonitorSession();
                    ext.PortName = p.PortName;
                    ext.BaudRate = 0;
                    ext.EngineLabel = "Ứng dụng khác";
                    ext.HostLabel = "Ngoài app";
                    ext.StartedAt = DateTime.Now;
                    ext.ResolvedPid = 0;
                    ext.IsExternal = true;
                    ext.IsUnknownHolder = true;
                    merged.Add(ext);
                    coveredPorts.Add(p.PortName);
                }
            }

            merged.Sort(delegate(MonitorSession a, MonitorSession b)
            {
                int cmp = PortScanner.ExtractPortNumber(a.PortName).CompareTo(PortScanner.ExtractPortNumber(b.PortName));
                if (cmp != 0) return cmp;
                return a.StartedAt.CompareTo(b.StartedAt);
            });

            _activeSessions = merged;
            RenderSessionsList();
        }

        private void RenderSessionsList()
        {
            string selKey = null;
            if (_lvSessions.SelectedItems.Count > 0)
            {
                MonitorSession old = _lvSessions.SelectedItems[0].Tag as MonitorSession;
                if (old != null) selKey = old.SessionKey();
            }

            if (_lblSessHead != null)
            {
                _lblSessHead.Text = string.Format("PHIÊN ĐANG MỞ ({0})", _activeSessions.Count);
            }

            _lvSessions.BeginUpdate();
            _lvSessions.Items.Clear();
            for (int i = 0; i < _activeSessions.Count; i++)
            {
                MonitorSession s = _activeSessions[i];
                string baudText = (s.BaudRate > 0) ? s.BaudRate.ToString() : "—";
                string hostText = (s.ResolvedPid > 0)
                    ? string.Format("{0} (#{1})", s.HostLabel, s.ResolvedPid)
                    : s.HostLabel;

                string durText;
                string statusText;
                Color statusColor;

                if (s.IsUnknownHolder)
                {
                    durText = "—";
                    statusText = "Đang giữ cổng";
                    statusColor = AccentAmber;
                }
                else if (s.ResolvedPid <= 0)
                {
                    TimeSpan dur = DateTime.Now - s.StartedAt;
                    if (dur.TotalSeconds < 0) dur = TimeSpan.Zero;
                    durText = string.Format("{0:00}:{1:00}", (int)dur.TotalMinutes, dur.Seconds);
                    statusText = "Đang mở...";
                    statusColor = AccentBlue;
                }
                else
                {
                    TimeSpan dur = DateTime.Now - s.StartedAt;
                    if (dur.TotalSeconds < 0) dur = TimeSpan.Zero;
                    durText = string.Format("{0:00}:{1:00}", (int)dur.TotalMinutes, dur.Seconds);
                    statusText = "Đang chạy";
                    statusColor = AccentGreen;
                }

                ListViewItem item = new ListViewItem(s.PortName);
                item.SubItems.Add(baudText);
                item.SubItems.Add(s.EngineLabel);
                item.SubItems.Add(hostText);
                item.SubItems.Add(durText);
                item.SubItems.Add(statusText);
                item.ForeColor = statusColor;
                item.Tag = s;
                _lvSessions.Items.Add(item);
                if (selKey != null && selKey == s.SessionKey())
                {
                    item.Selected = true;
                }
            }
            _lvSessions.EndUpdate();
        }

        private void CloseSelectedSession()
        {
            if (_lvSessions.SelectedItems.Count == 0)
            {
                return;
            }
            MonitorSession s = _lvSessions.SelectedItems[0].Tag as MonitorSession;
            if (s == null)
            {
                return;
            }
            if (s.IsUnknownHolder)
            {
                MessageBox.Show(
                    this,
                    string.Format("Cổng {0} đang bị giữ bởi một ứng dụng ngoài không rõ PID.\nVui lòng đóng ứng dụng đó trực tiếp.", s.PortName),
                    "Không thể đóng tự động",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Information);
                return;
            }
            s.Close();
            _launchedSessions.RemoveAll(delegate(MonitorSession ls)
            {
                return (s.ResolvedPid > 0 && ls.ResolvedPid == s.ResolvedPid) || ls == s;
            });
            _activeSessions.Remove(s);
            RenderSessionsList();
            ScheduleQuickScan(300);
            _lblFooter.Text = string.Format("Đã đóng phiên {0}{1}.",
                s.PortName, (s.BaudRate > 0) ? (" @ " + s.BaudRate.ToString()) : "");
        }

        private void CloseAllSessions()
        {
            int closed = 0;
            int skipped = 0;
            for (int i = 0; i < _activeSessions.Count; i++)
            {
                MonitorSession s = _activeSessions[i];
                if (s.IsUnknownHolder)
                {
                    skipped++;
                    continue;
                }
                if (s.Close())
                {
                    closed++;
                }
            }
            _launchedSessions.Clear();
            _activeSessions.RemoveAll(delegate(MonitorSession s)
            {
                return !s.IsUnknownHolder;
            });
            RenderSessionsList();
            if (closed > 0 || skipped > 0)
            {
                ScheduleQuickScan(300);
                if (skipped > 0)
                {
                    _lblFooter.Text = string.Format("Đã đóng {0} phiên (bỏ qua {1} cổng do ứng dụng ngoài giữ).", closed, skipped);
                }
                else
                {
                    _lblFooter.Text = string.Format("Đã đóng {0} phiên monitor.", closed);
                }
            }
        }

        public void RenderScreenshot(string outPath)
        {
            this.StartPosition = FormStartPosition.Manual;
            this.Location = new Point(-32000, -32000); // Render off-screen cleanly
            this.CreateControl();
            this.PerformLayout();
            this.Show();
            RunSyncScanOnce();
            this.Refresh();
            Application.DoEvents();
            using (Bitmap bmp = new Bitmap(this.Width, this.Height))
            {
                this.DrawToBitmap(bmp, new Rectangle(0, 0, this.Width, this.Height));
                string dir = Path.GetDirectoryName(outPath);
                if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }
                bmp.Save(outPath, System.Drawing.Imaging.ImageFormat.Png);
            }
        }
    }

    internal static class Program
    {
        private static int RunSelfTest()
        {
            try
            {
                List<PortInfo> ports = PortScanner.ScanPorts(false);
                Console.WriteLine("SELF_TEST ports_found=" + ports.Count);
                for (int i = 0; i < ports.Count; i++)
                {
                    Console.WriteLine("  " + ports[i].ToString());
                }

                string exe, args;
                CommandBuilder.BuildTargetCommand("native", "COM9", 115200, "LF", true, true, false,
                    "Test Title", @"C:\temp\a.pid", out exe, out args);
                Console.WriteLine("CMD native: " + exe + " " + args);
                string wtArgs = CommandBuilder.BuildWtArgs("Test Title", exe, args);
                Console.WriteLine("CMD wt: " + wtArgs);

                if (!string.IsNullOrEmpty(ToolLocator.FindPythonForPySerial()))
                {
                    CommandBuilder.BuildTargetCommand("pyserial", "COM11", 230400, "LF", false, true, false,
                        "RX", null, out exe, out args);
                    Console.WriteLine("CMD pyserial: " + exe + " " + args);
                }
                if (!string.IsNullOrEmpty(ToolLocator.FindArduinoCli()))
                {
                    CommandBuilder.BuildTargetCommand("arduino", "COM11", 230400, "LF", false, true, false,
                        "RX", null, out exe, out args);
                    Console.WriteLine("CMD arduino: " + exe + " " + args);
                }

                AppSettings s = new AppSettings();
                s.LastPort = "COM9";
                s.LastBaud = 230400;
                s.Save();
                AppSettings s2 = AppSettings.Load();
                if (s2.LastPort != "COM9" || s2.LastBaud != 230400)
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: settings round-trip mismatch");
                    return 1;
                }
                Console.WriteLine("SELF_TEST settings_roundtrip=OK");
                Console.WriteLine("SELF_TEST wt_available=" + (!string.IsNullOrEmpty(ToolLocator.FindWindowsTerminal())));

                // Parser unit tests for SessionScanner
                MonitorSession p1 = SessionScanner.TryParseProcess(101, 0, "SerialMonitorConsole.exe",
                    @"SerialMonitorConsole.exe --port COM9 --baud 115200 --eol LF --pidfile C:\t\a.pid", DateTime.Now);
                if (p1 == null || p1.PortName != "COM9" || p1.BaudRate != 115200 || p1.EngineLabel != "Native Console")
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: parser case 1 (native)");
                    return 1;
                }
                MonitorSession p2 = SessionScanner.TryParseProcess(102, 0, "python.exe",
                    @"python.exe -m serial.tools.miniterm COM12 230400 --eol LF --echo", DateTime.Now);
                if (p2 == null || p2.PortName != "COM12" || p2.BaudRate != 230400 || p2.EngineLabel != "pyserial")
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: parser case 2 (pyserial)");
                    return 1;
                }
                MonitorSession p3 = SessionScanner.TryParseProcess(103, 0, "arduino-cli.exe",
                    @"arduino-cli.exe monitor -p COM12 -c baudrate=230400", DateTime.Now);
                if (p3 == null || p3.PortName != "COM12" || p3.BaudRate != 230400 || p3.EngineLabel != "arduino-cli")
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: parser case 3 (arduino-cli)");
                    return 1;
                }
                MonitorSession p4 = SessionScanner.TryParseProcess(104, 0, "python.exe",
                    @"python.exe -m esp_idf_monitor -p COM9 -b 115200", DateTime.Now);
                if (p4 == null || p4.PortName != "COM9" || p4.BaudRate != 115200 || p4.EngineLabel != "ESP-IDF monitor")
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: parser case 4 (esp_idf_monitor)");
                    return 1;
                }
                MonitorSession p5 = SessionScanner.TryParseProcess(105, 0, "python.exe",
                    @"python.exe C:\scripts\sample_worker.py --daemon", DateTime.Now);
                if (p5 != null)
                {
                    Console.Error.WriteLine("SELF_TEST FAIL: parser case 5 (unrelated python should be null)");
                    return 1;
                }
                Console.WriteLine("SELF_TEST session_parser=OK");

                List<MonitorSession> running = SessionScanner.ScanRunningMonitors();
                Console.WriteLine("SELF_TEST running_monitors=" + running.Count);
                for (int i = 0; i < running.Count; i++)
                {
                    Console.WriteLine(string.Format("  {0} @ {1} ({2}, PID={3}, Host={4})",
                        running[i].PortName, running[i].BaudRate, running[i].EngineLabel,
                        running[i].ResolvedPid, running[i].HostLabel));
                }

                Console.WriteLine("SELF_TEST_PASS");
                return 0;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine("SELF_TEST FAIL: " + ex.ToString());
                return 1;
            }
        }

        [STAThread]
        private static int Main(string[] args)
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);

            for (int i = 0; i < args.Length; i++)
            {
                if (args[i] == "--self-test")
                {
                    return RunSelfTest();
                }
                if (args[i] == "--screenshot" && i + 1 < args.Length)
                {
                    string outPath = args[i + 1];
                    try
                    {
                        using (MainForm f = new MainForm())
                        {
                            f.RenderScreenshot(outPath);
                        }
                        return 0;
                    }
                    catch (Exception ex)
                    {
                        File.WriteAllText(outPath + ".err.txt", ex.ToString(), new UTF8Encoding(false));
                        return 1;
                    }
                }
            }

            Application.Run(new MainForm());
            return 0;
        }
    }
}
