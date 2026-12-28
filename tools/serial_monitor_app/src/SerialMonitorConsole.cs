using System;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

namespace DSAdSerialMonitor
{
    internal static class SerialMonitorConsole
    {
        private const int STD_OUTPUT_HANDLE = -11;
        private const int STD_INPUT_HANDLE = -10;
        private const uint ENABLE_VIRTUAL_TERMINAL_PROCESSING = 0x0004;
        private const int BUFFER_SIZE = 65536;

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern IntPtr GetStdHandle(int nStdHandle);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool GetConsoleMode(IntPtr hConsoleHandle, out uint lpMode);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetConsoleMode(IntPtr hConsoleHandle, uint dwMode);

        private static bool s_ansiEnabled = false;
        private static volatile bool s_stopRequested = false;
        private static SerialPort s_port = null;
        private static readonly object s_consoleLock = new object();

        private static string Color(string code, string text)
        {
            if (!s_ansiEnabled)
            {
                return text;
            }
            return "\x1b[" + code + "m" + text + "\x1b[0m";
        }

        private static void TryEnableAnsi()
        {
            try
            {
                IntPtr handle = GetStdHandle(STD_OUTPUT_HANDLE);
                if (handle == IntPtr.Zero || handle == new IntPtr(-1))
                {
                    return;
                }
                uint mode;
                if (GetConsoleMode(handle, out mode))
                {
                    if (SetConsoleMode(handle, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING))
                    {
                        s_ansiEnabled = true;
                    }
                }
            }
            catch
            {
                s_ansiEnabled = false;
            }
        }

        private static void WriteBannerLine(string line)
        {
            lock (s_consoleLock)
            {
                Console.WriteLine(line);
            }
        }

        private static void PrintHelp()
        {
            Console.WriteLine("DSAd Native Serial Monitor Console");
            Console.WriteLine("Cach dung:");
            Console.WriteLine("  SerialMonitorConsole.exe --port COM9 --baud 115200 [options]");
            Console.WriteLine("");
            Console.WriteLine("Tuy chon:");
            Console.WriteLine("  --port <COMx>          Cong COM can mo (bat buoc)");
            Console.WriteLine("  --baud <rate>          Toc do baud (mac dinh: 115200)");
            Console.WriteLine("  --eol <LF|CRLF|CR>     Ky tu ket thuc dong khi gui (mac dinh: LF)");
            Console.WriteLine("  --echo                 Hien thi lai ky tu vua gui (Local Echo)");
            Console.WriteLine("  --raw                  Che do tung phim (khong dung bo dem dong 64 KB)");
            Console.WriteLine("  --no-reset             Tat DTR va RTS khi mo cong (tranh reset bo mach)");
            Console.WriteLine("  --title <text>         Tieu de cua so terminal");
            Console.WriteLine("  --pidfile <path>       Ghi PID cua tien trinh monitor vao tep");
            Console.WriteLine("  --test-seconds <sec>   Tu dong thoat sau <sec> giay (dung kiem thu)");
            Console.WriteLine("  --test-send <text>     Tu dong gui chuoi + EOL sau khi mo cong");
            Console.WriteLine("  --no-pause             Khong dung cho nhan Enter khi gap loi");
            Console.WriteLine("  --help, -h             Hien thi huong dan");
        }

        private static void MaybePause(bool noPause)
        {
            if (noPause)
            {
                return;
            }
            try
            {
                if (!Console.IsInputRedirected)
                {
                    Console.WriteLine();
                    Console.Write("Nhan Enter de dong cua so...");
                    Console.ReadLine();
                }
            }
            catch
            {
            }
        }

        private static string GetEolString(string eolMode)
        {
            if (string.Equals(eolMode, "CRLF", StringComparison.OrdinalIgnoreCase))
            {
                return "\r\n";
            }
            if (string.Equals(eolMode, "CR", StringComparison.OrdinalIgnoreCase))
            {
                return "\r";
            }
            return "\n";
        }

        private static int Main(string[] args)
        {
            TryEnableAnsi();
            try
            {
                Console.OutputEncoding = new UTF8Encoding(false);
                Console.InputEncoding = new UTF8Encoding(false);
            }
            catch
            {
            }

            string portName = null;
            int baudRate = 115200;
            string eolMode = "LF";
            bool localEcho = false;
            bool rawMode = false;
            bool noReset = false;
            bool noPause = false;
            string title = null;
            string pidFile = null;
            double testSeconds = 0.0;
            string testSend = null;

            for (int i = 0; i < args.Length; i++)
            {
                string a = args[i];
                if (a == "--help" || a == "-h" || a == "/?")
                {
                    PrintHelp();
                    return 0;
                }
                else if (a == "--port" && i + 1 < args.Length)
                {
                    portName = args[++i].Trim();
                }
                else if (a == "--baud" && i + 1 < args.Length)
                {
                    int parsed;
                    if (!int.TryParse(args[++i].Trim(), out parsed) || parsed < 300 || parsed > 4000000)
                    {
                        Console.Error.WriteLine(Color("91", "[LOI] Baud rate khong hop le (300..4000000)."));
                        MaybePause(noPause);
                        return 2;
                    }
                    baudRate = parsed;
                }
                else if (a == "--eol" && i + 1 < args.Length)
                {
                    eolMode = args[++i].Trim().ToUpperInvariant();
                    if (eolMode != "LF" && eolMode != "CRLF" && eolMode != "CR")
                    {
                        Console.Error.WriteLine(Color("91", "[LOI] --eol chi ho tro LF, CRLF hoac CR."));
                        MaybePause(noPause);
                        return 2;
                    }
                }
                else if (a == "--echo")
                {
                    localEcho = true;
                }
                else if (a == "--raw")
                {
                    rawMode = true;
                }
                else if (a == "--no-reset")
                {
                    noReset = true;
                }
                else if (a == "--no-pause")
                {
                    noPause = true;
                }
                else if (a == "--title" && i + 1 < args.Length)
                {
                    title = args[++i];
                }
                else if (a == "--pidfile" && i + 1 < args.Length)
                {
                    pidFile = args[++i];
                }
                else if (a == "--test-seconds" && i + 1 < args.Length)
                {
                    double sec;
                    if (double.TryParse(args[++i].Trim(), System.Globalization.NumberStyles.Float,
                        System.Globalization.CultureInfo.InvariantCulture, out sec) && sec >= 0.0)
                    {
                        testSeconds = sec;
                    }
                }
                else if (a == "--test-send" && i + 1 < args.Length)
                {
                    testSend = args[++i];
                }
            }

            if (string.IsNullOrEmpty(portName))
            {
                Console.Error.WriteLine(Color("91", "[LOI] Thieu tham so --port (vi du: --port COM9)."));
                PrintHelp();
                MaybePause(noPause);
                return 2;
            }

            if (string.IsNullOrEmpty(title))
            {
                title = string.Format("DSAd Serial Monitor - {0} @ {1}", portName, baudRate);
            }
            try
            {
                Console.Title = title;
            }
            catch
            {
            }

            if (!string.IsNullOrEmpty(pidFile))
            {
                try
                {
                    string dir = Path.GetDirectoryName(pidFile);
                    if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir))
                    {
                        Directory.CreateDirectory(dir);
                    }
                    File.WriteAllText(pidFile, Process.GetCurrentProcess().Id.ToString(), new UTF8Encoding(false));
                }
                catch
                {
                }
            }

            string eolStr = GetEolString(eolMode);
            byte[] eolBytes = Encoding.ASCII.GetBytes(eolStr);

            Console.CancelKeyPress += delegate(object sender, ConsoleCancelEventArgs e)
            {
                e.Cancel = true;
                s_stopRequested = true;
            };

            SerialPort sp = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One);
            sp.Encoding = new UTF8Encoding(false);
            sp.Handshake = Handshake.None;
            sp.ReadBufferSize = BUFFER_SIZE;
            sp.WriteBufferSize = BUFFER_SIZE;
            sp.ReadTimeout = 100;
            sp.WriteTimeout = 3000;
            sp.DtrEnable = !noReset;
            sp.RtsEnable = !noReset;

            s_port = sp;

            EventWaitHandle stopEvent = null;
            RegisteredWaitHandle stopWaitHandle = null;

            try
            {
                sp.Open();
            }
            catch (UnauthorizedAccessException)
            {
                Console.Error.WriteLine(Color("91", string.Format("[LOI] Khong the mo {0}: cong dang duoc ung dung khac su dung (Access denied).", portName)));
                CleanupPidFile(pidFile);
                MaybePause(noPause);
                return 1;
            }
            catch (IOException ex)
            {
                Console.Error.WriteLine(Color("91", string.Format("[LOI] Khong the mo {0}: {1}", portName, ex.Message)));
                CleanupPidFile(pidFile);
                MaybePause(noPause);
                return 1;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine(Color("91", string.Format("[LOI] Loi mo cong {0}: {1}", portName, ex.Message)));
                CleanupPidFile(pidFile);
                MaybePause(noPause);
                return 1;
            }

            try
            {
                string stopEventName = "DSAdSerialMonitor_Stop_" + Process.GetCurrentProcess().Id.ToString();
                stopEvent = new EventWaitHandle(false, EventResetMode.ManualReset, stopEventName);
                stopWaitHandle = ThreadPool.RegisterWaitForSingleObject(
                    stopEvent,
                    delegate(object state, bool timedOut)
                    {
                        s_stopRequested = true;
                    },
                    null,
                    -1,
                    true);
            }
            catch
            {
            }

            string headerLine = string.Format(
                "=== DSAd Serial Monitor | {0} @ {1} baud | EOL={2} | Mode={3} | Echo={4} | DTR/RTS={5} ===",
                portName,
                baudRate,
                eolMode,
                rawMode ? "RAW" : "LINE (64KB+)",
                localEcho ? "ON" : "OFF",
                noReset ? "OFF (No Reset)" : "ON");
            WriteBannerLine(Color("96;1", headerLine));
            WriteBannerLine(Color("90", "Nhan Ctrl+C hoac Ctrl+] de thoat va giai phong cong COM."));
            WriteBannerLine(Color("90", new string('-', Math.Min(headerLine.Length, 96))));

            Thread rxThread = new Thread(delegate()
            {
                byte[] rxBuf = new byte[4096];
                Decoder utf8Dec = Encoding.UTF8.GetDecoder();
                char[] charBuf = new char[4096];

                while (!s_stopRequested)
                {
                    try
                    {
                        if (!sp.IsOpen)
                        {
                            break;
                        }
                        int n = sp.BaseStream.Read(rxBuf, 0, rxBuf.Length);
                        if (n > 0)
                        {
                            int chars = utf8Dec.GetChars(rxBuf, 0, n, charBuf, 0, false);
                            if (chars > 0)
                            {
                                lock (s_consoleLock)
                                {
                                    Console.Write(charBuf, 0, chars);
                                }
                            }
                        }
                    }
                    catch (TimeoutException)
                    {
                    }
                    catch (IOException ex)
                    {
                        if (!s_stopRequested)
                        {
                            WriteBannerLine("");
                            WriteBannerLine(Color("91", "[NGAT KET NOI] " + ex.Message));
                            s_stopRequested = true;
                        }
                        break;
                    }
                    catch (InvalidOperationException)
                    {
                        break;
                    }
                    catch (Exception ex)
                    {
                        if (!s_stopRequested)
                        {
                            WriteBannerLine("");
                            WriteBannerLine(Color("91", "[LOI RX] " + ex.Message));
                            s_stopRequested = true;
                        }
                        break;
                    }
                }
            });
            rxThread.IsBackground = true;
            rxThread.Name = "SerialRxThread";
            rxThread.Start();

            int exitCode = 0;
            try
            {
                if (testSend != null)
                {
                    Thread.Sleep(250);
                    byte[] payload = Encoding.UTF8.GetBytes(testSend);
                    lock (s_consoleLock)
                    {
                        if (localEcho)
                        {
                            Console.WriteLine(Color("93", "[TX] " + testSend));
                        }
                    }
                    sp.BaseStream.Write(payload, 0, payload.Length);
                    sp.BaseStream.Write(eolBytes, 0, eolBytes.Length);
                    sp.BaseStream.Flush();
                }

                if (testSeconds > 0.0)
                {
                    DateTime deadline = DateTime.UtcNow.AddSeconds(testSeconds);
                    while (!s_stopRequested && DateTime.UtcNow < deadline)
                    {
                        Thread.Sleep(25);
                    }
                }
                else if (rawMode && !Console.IsInputRedirected)
                {
                    RunRawInputLoop(sp, eolBytes, localEcho);
                }
                else
                {
                    RunLineInputLoop(sp, eolBytes, localEcho);
                }
            }
            catch (Exception ex)
            {
                WriteBannerLine("");
                WriteBannerLine(Color("91", "[LOI TX] " + ex.Message));
                exitCode = 1;
            }
            finally
            {
                s_stopRequested = true;
                if (stopWaitHandle != null)
                {
                    try
                    {
                        stopWaitHandle.Unregister(null);
                    }
                    catch
                    {
                    }
                    stopWaitHandle = null;
                }
                if (stopEvent != null)
                {
                    try
                    {
                        stopEvent.Close();
                    }
                    catch
                    {
                    }
                    stopEvent = null;
                }
                try
                {
                    if (sp.IsOpen)
                    {
                        sp.Close();
                    }
                }
                catch
                {
                }
                try
                {
                    rxThread.Join(500);
                }
                catch
                {
                }
                try
                {
                    sp.Dispose();
                }
                catch
                {
                }
                s_port = null;
                CleanupPidFile(pidFile);
            }

            WriteBannerLine("");
            WriteBannerLine(Color("92", string.Format("[DA DONG] Giai phong cong {0} thanh cong.", portName)));
            return exitCode;
        }

        private static void RunRawInputLoop(SerialPort sp, byte[] eolBytes, bool localEcho)
        {
            while (!s_stopRequested)
            {
                if (!Console.KeyAvailable)
                {
                    Thread.Sleep(10);
                    continue;
                }
                ConsoleKeyInfo key = Console.ReadKey(true);
                if (key.KeyChar == (char)29) // Ctrl+]
                {
                    s_stopRequested = true;
                    break;
                }
                if (key.Key == ConsoleKey.Enter)
                {
                    sp.BaseStream.Write(eolBytes, 0, eolBytes.Length);
                    sp.BaseStream.Flush();
                    if (localEcho)
                    {
                        lock (s_consoleLock)
                        {
                            Console.WriteLine();
                        }
                    }
                }
                else if (key.KeyChar != '\0')
                {
                    byte[] data = Encoding.UTF8.GetBytes(new char[] { key.KeyChar });
                    sp.BaseStream.Write(data, 0, data.Length);
                    sp.BaseStream.Flush();
                    if (localEcho)
                    {
                        lock (s_consoleLock)
                        {
                            Console.Write(key.KeyChar);
                        }
                    }
                }
            }
        }

        private static void RunLineInputLoop(SerialPort sp, byte[] eolBytes, bool localEcho)
        {
            // Dedicated thread so Ctrl+C or port disconnect cleanly exits even while ReadLine waits.
            Thread txThread = new Thread(delegate()
            {
                try
                {
                    using (Stream stdin = Console.OpenStandardInput(BUFFER_SIZE))
                    using (StreamReader reader = new StreamReader(stdin, new UTF8Encoding(false), false, BUFFER_SIZE))
                    {
                        while (!s_stopRequested)
                        {
                            string line = reader.ReadLine();
                            if (line == null)
                            {
                                s_stopRequested = true;
                                break;
                            }
                            if (line.Length == 1 && line[0] == (char)29) // Ctrl+]
                            {
                                s_stopRequested = true;
                                break;
                            }
                            byte[] data = Encoding.UTF8.GetBytes(line);
                            if (data.Length > 0)
                            {
                                sp.BaseStream.Write(data, 0, data.Length);
                            }
                            sp.BaseStream.Write(eolBytes, 0, eolBytes.Length);
                            sp.BaseStream.Flush();
                            if (localEcho)
                            {
                                lock (s_consoleLock)
                                {
                                    string preview = (line.Length > 160)
                                        ? (line.Substring(0, 120) + "... (" + line.Length + " ky tu)")
                                        : line;
                                    Console.WriteLine(Color("93", "[TX] " + preview));
                                }
                            }
                        }
                    }
                }
                catch
                {
                    s_stopRequested = true;
                }
            });
            txThread.IsBackground = true;
            txThread.Name = "SerialTxThread";
            txThread.Start();

            while (!s_stopRequested)
            {
                Thread.Sleep(30);
            }
        }

        private static void CleanupPidFile(string pidFile)
        {
            if (string.IsNullOrEmpty(pidFile))
            {
                return;
            }
            try
            {
                if (File.Exists(pidFile))
                {
                    File.Delete(pidFile);
                }
            }
            catch
            {
            }
        }
    }
}
