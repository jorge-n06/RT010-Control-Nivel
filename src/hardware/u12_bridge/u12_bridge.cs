using System;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;

namespace GuntRT010Bridge
{
    internal static class Program
    {
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private static readonly object LjLock = new object();

        private static bool _demoMode = false;
        private static bool _readOnly = false;
        private static int _deviceId = -1;
        private static int _watchdogMs = 5000;
        private static string _dllDir = @"C:\Program Files (x86)\GUNT\RT0X0\data";

        private static volatile bool _running = true;
        private static volatile bool _outputsActive = false;
        private static long _lastCmdTicksUtc = DateTime.UtcNow.Ticks;

        [DllImport("kernel32.dll", CharSet = CharSet.Auto, SetLastError = true)]
        private static extern bool SetDllDirectory(string lpPathName);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern float GetDriverVersion();

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern float GetFirmwareVersion(ref int idnum);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall, CharSet = CharSet.Ansi)]
        private static extern void GetErrorString(int errorcode, StringBuilder errorString);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern int ListAll(
            [Out] int[] productIDList,
            [Out] int[] serialnumList,
            [Out] int[] localIDList,
            [Out] int[] powerList,
            [Out] int[] calMatrix,
            ref int numberFound,
            ref int fcddMaxSize,
            ref int hvcMaxSize);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern int EAnalogIn(
            ref int idnum,
            int demo,
            int channel,
            int gain,
            ref int overVoltage,
            ref float voltage);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern int EAnalogOut(
            ref int idnum,
            int demo,
            float analogOut0,
            float analogOut1);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern int AISample(
            ref int idnum,
            int demo,
            ref int stateIO,
            int updateIO,
            int ledOn,
            int numChannels,
            int[] channels,
            int[] gains,
            int disableCal,
            ref int overVoltage,
            [Out] float[] voltages);

        [DllImport("ljackuw.dll", CallingConvention = CallingConvention.StdCall)]
        private static extern int DigitalIO(
            ref int idnum,
            int demo,
            ref int trisD,
            int trisIO,
            ref int stateD,
            ref int stateIO,
            int updateDigital,
            ref int outputD);

        private static int Main(string[] args)
        {
            Thread.CurrentThread.CurrentCulture = Inv;
            Thread.CurrentThread.CurrentUICulture = Inv;

            if (!ParseArgs(args))
            {
                return 2;
            }

            if (!string.IsNullOrEmpty(_dllDir) && Directory.Exists(_dllDir))
            {
                SetDllDirectory(_dllDir);
            }
            else if (File.Exists(@"C:\Windows\SysWOW64\ljackuw.dll"))
            {
                _dllDir = @"C:\Windows\SysWOW64";
                SetDllDirectory(_dllDir);
            }

            Thread wdThread = null;
            if (!_demoMode && !_readOnly && _watchdogMs > 0)
            {
                wdThread = new Thread(WatchdogLoop)
                {
                    IsBackground = true,
                    Name = "U12SafetyWatchdog"
                };
                wdThread.Start();
            }

            try
            {
                // Pre-verificar carga de DLL llamando GetDriverVersion
                float drvVer;
                lock (LjLock)
                {
                    drvVer = GetDriverVersion();
                }

                string modeStr = _demoMode ? "demo" : (_readOnly ? "read_only" : "live");
                WriteLineSafe(string.Format(Inv, "READY mode={0} drv={1:F2} dll={2}", modeStr, drvVer, _dllDir));

                string line;
                while ((line = Console.ReadLine()) != null)
                {
                    Interlocked.Exchange(ref _lastCmdTicksUtc, DateTime.UtcNow.Ticks);
                    string trimmed = line.Trim();
                    if (trimmed.Length == 0)
                    {
                        continue;
                    }

                    bool shouldExit = HandleCommand(trimmed);
                    if (shouldExit)
                    {
                        break;
                    }
                }
            }
            catch (Exception ex)
            {
                WriteLineSafe("ERR EXCEPTION " + ex.Message.Replace('\r', ' ').Replace('\n', ' '));
                return 1;
            }
            finally
            {
                _running = false;
                SafeZeroOutputs();
            }

            return 0;
        }

        private static bool ParseArgs(string[] args)
        {
            for (int i = 0; i < args.Length; i++)
            {
                string a = args[i];
                if (a == "--demo")
                {
                    _demoMode = true;
                }
                else if (a == "--read-only")
                {
                    _readOnly = true;
                }
                else if (a == "--id" && i + 1 < args.Length)
                {
                    int val;
                    if (!int.TryParse(args[++i], NumberStyles.Integer, Inv, out val))
                    {
                        Console.Error.WriteLine("Invalid --id");
                        return false;
                    }
                    _deviceId = val;
                }
                else if (a == "--watchdog-ms" && i + 1 < args.Length)
                {
                    int val;
                    if (!int.TryParse(args[++i], NumberStyles.Integer, Inv, out val) || val < 0)
                    {
                        Console.Error.WriteLine("Invalid --watchdog-ms");
                        return false;
                    }
                    _watchdogMs = val;
                }
                else if (a == "--dll-dir" && i + 1 < args.Length)
                {
                    _dllDir = args[++i];
                }
            }
            return true;
        }

        private static void WatchdogLoop()
        {
            while (_running)
            {
                Thread.Sleep(500);
                if (!_running)
                {
                    break;
                }
                if (_outputsActive)
                {
                    long lastTicks = Interlocked.Read(ref _lastCmdTicksUtc);
                    double elapsedMs = (DateTime.UtcNow.Ticks - lastTicks) / (double)TimeSpan.TicksPerMillisecond;
                    if (elapsedMs > _watchdogMs)
                    {
                        SafeZeroOutputs();
                    }
                }
            }
        }

        private static void SafeZeroOutputs()
        {
            if (_demoMode || _readOnly || !_outputsActive)
            {
                return;
            }
            lock (LjLock)
            {
                try
                {
                    int id = _deviceId;
                    EAnalogOut(ref id, 0, 0.0f, 0.0f);
                    _outputsActive = false;
                }
                catch
                {
                    // Ignorar errores al apagar de emergencia
                }
            }
        }

        private static bool HandleCommand(string cmdLine)
        {
            string[] parts = cmdLine.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length == 0)
            {
                return false;
            }

            string op = parts[0].ToUpperInvariant();
            int demoFlag = _demoMode ? 1 : 0;

            switch (op)
            {
                case "PING":
                    WriteLineSafe("OK PONG");
                    return false;

                case "INFO":
                {
                    lock (LjLock)
                    {
                        float drv = GetDriverVersion();
                        if (_demoMode)
                        {
                            WriteLineSafe(string.Format(Inv, "OK INFO drv={0:F2} fw=0.00 count=0 id=-1 serial=0 demo=1", drv));
                            return false;
                        }

                        int[] prod = new int[127];
                        int[] serials = new int[127];
                        int[] lids = new int[127];
                        int[] pwr = new int[127];
                        int[] cal = new int[127 * 20];
                        int nFound = 0, fcdd = 0, hvc = 0;

                        int errList = ListAll(prod, serials, lids, pwr, cal, ref nFound, ref fcdd, ref hvc);
                        if (errList != 0 && errList != 52)
                        {
                            WriteError(errList);
                            return false;
                        }

                        int id = _deviceId;
                        float fw = GetFirmwareVersion(ref id);
                        int sn = (nFound >= 1) ? serials[0] : 0;
                        int lid = (nFound >= 1) ? lids[0] : id;
                        WriteLineSafe(string.Format(Inv,
                            "OK INFO drv={0:F2} fw={1:F2} count={2} id={3} serial={4} demo=0",
                            drv, fw, nFound, lid, sn));
                    }
                    return false;
                }

                case "READ":
                {
                    if (parts.Length < 2)
                    {
                        WriteLineSafe("ERR SYNTAX READ <ch> [gain]");
                        return false;
                    }
                    int ch;
                    int gain = 0;
                    if (!int.TryParse(parts[1], NumberStyles.Integer, Inv, out ch) || ch < 0 || ch > 11)
                    {
                        WriteLineSafe("ERR BAD_CHANNEL");
                        return false;
                    }
                    if (parts.Length >= 3 && (!int.TryParse(parts[2], NumberStyles.Integer, Inv, out gain) || gain < 0 || gain > 7))
                    {
                        WriteLineSafe("ERR BAD_GAIN");
                        return false;
                    }

                    lock (LjLock)
                    {
                        int id = _deviceId;
                        int ov = 0;
                        float v = 0.0f;
                        int err = EAnalogIn(ref id, demoFlag, ch, gain, ref ov, ref v);
                        if (err != 0)
                        {
                            WriteError(err);
                            return false;
                        }
                        if (_deviceId == -1 && id >= 0)
                        {
                            _deviceId = id;
                        }
                        WriteLineSafe(string.Format(Inv, "OK READ v={0:F5} ov={1} id={2}", v, ov, id));
                    }
                    return false;
                }

                case "SCAN":
                {
                    lock (LjLock)
                    {
                        int id = _deviceId;
                        int stateIO = 0;
                        int ov1 = 0, ov2 = 0;
                        float[] v1 = new float[4];
                        float[] v2 = new float[4];
                        int[] ch1 = new[] { 0, 1, 2, 3 };
                        int[] ch2 = new[] { 4, 5, 6, 7 };
                        int[] g0 = new[] { 0, 0, 0, 0 };

                        int err1 = AISample(ref id, demoFlag, ref stateIO, 0, 1, 4, ch1, g0, 0, ref ov1, v1);
                        if (err1 != 0)
                        {
                            WriteError(err1);
                            return false;
                        }
                        int err2 = AISample(ref id, demoFlag, ref stateIO, 0, 1, 4, ch2, g0, 0, ref ov2, v2);
                        if (err2 != 0)
                        {
                            WriteError(err2);
                            return false;
                        }

                        int trisD = 0, stateD = 0, outD = 0;
                        int errDio = DigitalIO(ref id, demoFlag, ref trisD, 0, ref stateD, ref stateIO, 0, ref outD);
                        if (errDio != 0)
                        {
                            WriteError(errDio);
                            return false;
                        }
                        if (_deviceId == -1 && id >= 0)
                        {
                            _deviceId = id;
                        }

                        int ovAll = (ov1 > 0 || ov2 > 0) ? 1 : 0;
                        WriteLineSafe(string.Format(Inv,
                            "OK SCAN ai={0:F5},{1:F5},{2:F5},{3:F5},{4:F5},{5:F5},{6:F5},{7:F5} io={8} d={9} ov={10} id={11}",
                            v1[0], v1[1], v1[2], v1[3], v2[0], v2[1], v2[2], v2[3],
                            stateIO, stateD, ovAll, id));
                    }
                    return false;
                }

                case "WRITE":
                {
                    if (_readOnly)
                    {
                        WriteLineSafe("ERR READ_ONLY");
                        return false;
                    }
                    if (parts.Length < 3)
                    {
                        WriteLineSafe("ERR SYNTAX WRITE <ao0_V> <ao1_V>");
                        return false;
                    }
                    float ao0, ao1;
                    if (!float.TryParse(parts[1], NumberStyles.Float, Inv, out ao0) ||
                        !float.TryParse(parts[2], NumberStyles.Float, Inv, out ao1) ||
                        float.IsNaN(ao0) || float.IsInfinity(ao0) ||
                        float.IsNaN(ao1) || float.IsInfinity(ao1))
                    {
                        WriteLineSafe("ERR BAD_VOLTAGE");
                        return false;
                    }

                    ao0 = Math.Max(0.0f, Math.Min(5.0f, ao0));
                    ao1 = Math.Max(0.0f, Math.Min(5.0f, ao1));

                    lock (LjLock)
                    {
                        int id = _deviceId;
                        int err = EAnalogOut(ref id, demoFlag, ao0, ao1);
                        if (err != 0)
                        {
                            WriteError(err);
                            return false;
                        }
                        if (!_demoMode)
                        {
                            _outputsActive = (ao0 > 0.0f || ao1 > 0.0f);
                        }
                        if (_deviceId == -1 && id >= 0)
                        {
                            _deviceId = id;
                        }
                        WriteLineSafe(string.Format(Inv, "OK WRITE ao0={0:F5} ao1={1:F5} id={2}", ao0, ao1, id));
                    }
                    return false;
                }

                case "ZERO":
                {
                    if (_readOnly)
                    {
                        WriteLineSafe("ERR READ_ONLY");
                        return false;
                    }
                    lock (LjLock)
                    {
                        int id = _deviceId;
                        int err = EAnalogOut(ref id, demoFlag, 0.0f, 0.0f);
                        _outputsActive = false;
                        if (err != 0)
                        {
                            WriteError(err);
                            return false;
                        }
                        WriteLineSafe("OK ZERO");
                    }
                    return false;
                }

                case "QUIT":
                    SafeZeroOutputs();
                    WriteLineSafe("OK BYE");
                    return true;

                default:
                    WriteLineSafe("ERR UNKNOWN_CMD " + op);
                    return false;
            }
        }

        private static void WriteError(int errCode)
        {
            StringBuilder sb = new StringBuilder(128);
            try
            {
                GetErrorString(errCode, sb);
            }
            catch
            {
                sb.Append("Unknown LabJack error");
            }
            string msg = sb.ToString().Trim().Replace('\r', ' ').Replace('\n', ' ');
            WriteLineSafe(string.Format(Inv, "ERR CODE={0} MSG={1}", errCode, msg));
        }

        private static void WriteLineSafe(string msg)
        {
            Console.Out.WriteLine(msg);
            Console.Out.Flush();
        }
    }
}
