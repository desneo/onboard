param(
    [Parameter(Mandatory = $true)]
    [ValidateSet("list", "inspect", "apply")]
    [string]$Mode,

    [string]$PortName = "COM4",
    [int]$BaudRate = 115200,
    [string]$OutFile = "",
    [string]$Params = ""
)

$ErrorActionPreference = "Stop"

if ($Mode -eq "list") {
    Write-Output "=== Serial Registry (SERIALCOMM) ==="
    try {
        $reg = Get-ItemProperty -Path "HKLM:\HARDWARE\DEVICEMAP\SERIALCOMM" -ErrorAction Stop
        $reg.PSObject.Properties | Where-Object { $_.Name -notlike "PS*" } | ForEach-Object {
            Write-Output ("{0} => {1}" -f $_.Name, $_.Value)
        }
    } catch {
        Write-Output "(none)"
    }

    Write-Output "=== PnP Serial / Flight Controller Devices ==="
    Get-CimInstance Win32_PnPEntity |
        Where-Object { $_.Name -match 'COM[0-9]+' -or $_.DeviceID -match 'VID_1B8C|VID_26AC|VID_0483' } |
        Select-Object Name, DeviceID, Status |
        Format-Table -AutoSize | Out-String | Write-Output

    Write-Output "=== Potential Port-Holding Processes ==="
    $procs = Get-Process | Where-Object { $_.ProcessName -match 'QGround|Mission|mav|putty|teraterm|sscom' }
    if ($procs) {
        $procs | Select-Object ProcessName, Id | Format-Table -AutoSize | Out-String | Write-Output
    } else {
        Write-Output "(none)"
    }
    exit 0
}

$code = @"
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

public class Px4UsbTool {
    static ushort CrcAccumulate(byte b, ushort crc) {
        byte tmp = (byte)(b ^ (byte)(crc & 0xFF));
        tmp = (byte)(tmp ^ (tmp << 4));
        return (ushort)((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
    }

    static byte[] BuildMavlinkV2(byte seq, uint msgId, byte[] payload, byte crcExtra) {
        int len = payload.Length;
        while (len > 1 && payload[len - 1] == 0) len--;
        byte[] pkt = new byte[12 + len];
        pkt[0] = 0xFD;
        pkt[1] = (byte)len;
        pkt[4] = seq;
        pkt[5] = 255;
        pkt[6] = 190;
        pkt[7] = (byte)(msgId & 0xFF);
        pkt[8] = (byte)((msgId >> 8) & 0xFF);
        pkt[9] = (byte)((msgId >> 16) & 0xFF);
        Array.Copy(payload, 0, pkt, 10, len);
        ushort crc = 0xFFFF;
        for (int i = 1; i < 10 + len; i++) crc = CrcAccumulate(pkt[i], crc);
        crc = CrcAccumulate(crcExtra, crc);
        pkt[10 + len] = (byte)(crc & 0xFF);
        pkt[11 + len] = (byte)((crc >> 8) & 0xFF);
        return pkt;
    }

    class Frame {
        public uint MsgId;
        public byte SysId;
        public byte CompId;
        public byte[] Payload;
    }

    class Parser {
        int st = 0, pl = 0, inc = 0, hi = 0, pi = 0, ci = 0, sr = 0;
        bool v2 = false;
        byte[] h = new byte[10], p = new byte[256];

        public Frame Feed(byte b) {
            if (st == 0) {
                if (b == 0xFD) { v2 = true; h[0] = b; hi = 1; st = 1; }
                else if (b == 0xFE) { v2 = false; h[0] = b; hi = 1; st = 1; }
            } else if (st == 1) {
                h[hi++] = b;
                if (hi == (v2 ? 10 : 6)) {
                    pl = h[1];
                    inc = v2 ? h[2] : 0;
                    pi = 0; ci = 0;
                    st = (pl > 0) ? 2 : 3;
                }
            } else if (st == 2) {
                p[pi++] = b;
                if (pi == pl) st = 3;
            } else if (st == 3) {
                if (++ci == 2) {
                    if (v2 && (inc & 1) != 0) { sr = 13; st = 4; }
                    else { st = 0; return Emit(); }
                }
            } else if (st == 4) {
                if (--sr == 0) { st = 0; return Emit(); }
            }
            return null;
        }

        Frame Emit() {
            var f = new Frame();
            if (v2) {
                f.SysId = h[5];
                f.CompId = h[6];
                f.MsgId = (uint)(h[7] | (h[8] << 8) | (h[9] << 16));
            } else {
                f.SysId = h[3];
                f.CompId = h[4];
                f.MsgId = h[5];
            }
            f.Payload = new byte[pl];
            Array.Copy(p, 0, f.Payload, 0, pl);
            return f;
        }
    }

    static bool WaitHeartbeat(SerialPort sp, Parser ps, out byte sysId, out byte compId, double timeoutSec) {
        sysId = 0; compId = 0;
        byte[] buf = new byte[4096];
        var t0 = DateTime.UtcNow;
        while ((DateTime.UtcNow - t0).TotalSeconds < timeoutSec) {
            int n = 0;
            try { n = sp.Read(buf, 0, buf.Length); } catch (TimeoutException) {}
            for (int i = 0; i < n; i++) {
                var f = ps.Feed(buf[i]);
                if (f != null && f.MsgId == 0) {
                    sysId = f.SysId;
                    compId = f.CompId;
                    return true;
                }
            }
        }
        return false;
    }

    static void DumpAllParams(SerialPort sp, Parser ps, ref byte seq, byte sysId, byte compId, string outFile) {
        byte[] reqPkt = BuildMavlinkV2(seq++, 21, new byte[] { sysId, compId }, 159);
        sp.Write(reqPkt, 0, reqPkt.Length);
        var paramMap = new SortedDictionary<string, string>();
        int totalExpected = -1;
        var lastRx = DateTime.UtcNow;
        var reqStart = DateTime.UtcNow;
        byte[] buf = new byte[4096];
        while ((DateTime.UtcNow - reqStart).TotalSeconds < 12.0) {
            int n = 0;
            try { n = sp.Read(buf, 0, buf.Length); } catch (TimeoutException) {}
            for (int i = 0; i < n; i++) {
                var f = ps.Feed(buf[i]);
                if (f != null && f.MsgId == 22) {
                    byte[] p = new byte[25];
                    Array.Copy(f.Payload, 0, p, 0, Math.Min(f.Payload.Length, 25));
                    float fval = BitConverter.ToSingle(p, 0);
                    int ival = BitConverter.ToInt32(p, 0);
                    ushort pcount = BitConverter.ToUInt16(p, 4);
                    byte ptype = p[24];
                    string pid = Encoding.ASCII.GetString(p, 8, 16).TrimEnd('\0');
                    totalExpected = pcount;
                    string valStr = (ptype == 9) ? fval.ToString("G") : ival.ToString();
                    string typeStr = (ptype == 9) ? "FLOAT" : ("INT(" + ptype + ")");
                    paramMap[pid] = valStr + "\t" + typeStr;
                    lastRx = DateTime.UtcNow;
                }
            }
            if (totalExpected > 0 && paramMap.Count >= totalExpected) break;
            if (paramMap.Count > 0 && (DateTime.UtcNow - lastRx).TotalSeconds > 1.5) break;
        }
        Console.WriteLine("[OK] Received " + paramMap.Count + " / " + totalExpected + " parameters");
        if (!string.IsNullOrEmpty(outFile)) {
            string dir = Path.GetDirectoryName(outFile);
            if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir)) Directory.CreateDirectory(dir);
            using (var sw = new StreamWriter(outFile, false, Encoding.UTF8)) {
                foreach (var kv in paramMap) sw.WriteLine(kv.Key + "\t" + kv.Value);
            }
            Console.WriteLine("[OK] Saved parameter snapshot to " + outFile);
        }
    }

    static string RunNsh(SerialPort sp, Parser ps, ref byte seq, string cmd, int waitMs) {
        Console.WriteLine("=== NSH: " + cmd + " ===");
        byte[] b = Encoding.ASCII.GetBytes(cmd + "\n");
        byte[] pay = new byte[79];
        pay[6] = 10; // SERIAL_CONTROL_DEV_SHELL
        pay[7] = 22; // RESPOND | EXCLUSIVE | MULTI
        pay[8] = (byte)Math.Min(b.Length, 70);
        Array.Copy(b, 0, pay, 9, pay[8]);
        byte[] pkt = BuildMavlinkV2(seq++, 126, pay, 220);
        sp.Write(pkt, 0, pkt.Length);

        var sb = new StringBuilder();
        byte[] buf = new byte[4096];
        var t0 = DateTime.UtcNow;
        var lo = t0;
        while ((DateTime.UtcNow - t0).TotalMilliseconds < waitMs) {
            int n = 0;
            try { n = sp.Read(buf, 0, buf.Length); } catch (TimeoutException) {}
            for (int i = 0; i < n; i++) {
                var f = ps.Feed(buf[i]);
                if (f != null && f.MsgId == 126) {
                    byte[] d = new byte[79];
                    Array.Copy(f.Payload, 0, d, 0, Math.Min(f.Payload.Length, 79));
                    int c = Math.Min((int)d[8], 70);
                    if (c > 0) {
                        sb.Append(Encoding.UTF8.GetString(d, 9, c));
                        lo = DateTime.UtcNow;
                    }
                }
            }
            if (sb.Length > 0 && (DateTime.UtcNow - lo).TotalMilliseconds > 500) break;
        }
        string outStr = sb.ToString();
        Console.WriteLine(outStr);
        return outStr;
    }

    public static void Inspect(string port, int baud, string outFile) {
        using (var sp = new SerialPort(port, baud, Parity.None, 8, StopBits.One)) {
            sp.ReadTimeout = 100; sp.WriteTimeout = 1000; sp.DtrEnable = true; sp.RtsEnable = true;
            sp.Open();
            Console.WriteLine("[OK] Opened " + port + " @ " + baud);
            var ps = new Parser(); byte seq = 0; byte sysId, compId;
            if (!WaitHeartbeat(sp, ps, out sysId, out compId, 5.0)) {
                throw new Exception("No MAVLink HEARTBEAT received within 5s");
            }
            Console.WriteLine("[OK] HEARTBEAT from sys=" + sysId + " comp=" + compId);
            DumpAllParams(sp, ps, ref seq, sysId, compId, outFile);

            RunNsh(sp, ps, ref seq, "", 600);
            RunNsh(sp, ps, ref seq, "ver all", 1500);
            RunNsh(sp, ps, ref seq, "mavlink status", 2200);
            RunNsh(sp, ps, ref seq, "serial_probe status", 1500);
            RunNsh(sp, ps, ref seq, "cat /etc/init.d/rc.serial_port", 2000);
            RunNsh(sp, ps, ref seq, "cat /etc/init.d/rc.serial", 3000);
            RunNsh(sp, ps, ref seq, "cat /etc/init.d/rc.board_defaults", 1500);
            RunNsh(sp, ps, ref seq, "dmesg", 2500);
        }
    }

    public static void ApplyAndVerify(string port, int baud, string[] pairs, string outFile) {
        if (pairs == null || pairs.Length == 0) {
            throw new Exception("No parameters specified for apply mode");
        }
        var parsed = new List<KeyValuePair<string, string>>();
        foreach (var raw in pairs) {
            string item = raw.Trim();
            if (string.IsNullOrEmpty(item)) continue;
            int eq = item.IndexOf('=');
            if (eq <= 0 || eq == item.Length - 1) {
                throw new Exception("Invalid parameter pair (expected NAME=VALUE): " + item);
            }
            parsed.Add(new KeyValuePair<string, string>(item.Substring(0, eq).Trim(), item.Substring(eq + 1).Trim()));
        }
        if (parsed.Count == 0) throw new Exception("No valid NAME=VALUE pairs provided");

        using (var sp = new SerialPort(port, baud, Parity.None, 8, StopBits.One)) {
            sp.ReadTimeout = 100; sp.WriteTimeout = 1000; sp.DtrEnable = true; sp.RtsEnable = true;
            sp.Open();
            var ps = new Parser(); byte seq = 0; byte sysId, compId;
            if (!WaitHeartbeat(sp, ps, out sysId, out compId, 5.0)) {
                throw new Exception("No HEARTBEAT before apply");
            }
            Console.WriteLine("[OK] Connected before apply: sys=" + sysId + " comp=" + compId);
            RunNsh(sp, ps, ref seq, "", 600);
            foreach (var kv in parsed) {
                RunNsh(sp, ps, ref seq, "param set " + kv.Key + " " + kv.Value, 1500);
            }
            RunNsh(sp, ps, ref seq, "param save", 2500);
            foreach (var kv in parsed) {
                string check = RunNsh(sp, ps, ref seq, "param show " + kv.Key, 1500);
                if (!check.Contains(kv.Value)) {
                    throw new Exception("Pre-reboot verification failed for " + kv.Key + " expected " + kv.Value);
                }
            }
            Console.WriteLine("[OK] Parameters set & saved, issuing reboot...");
            try {
                RunNsh(sp, ps, ref seq, "reboot", 1000);
            } catch (Exception ex) {
                Console.WriteLine("[INFO] Serial closed during reboot (expected): " + ex.Message);
            }
        }

        Console.WriteLine("[INFO] Waiting for FC reboot & USB re-enumeration...");
        Thread.Sleep(5000);
        SerialPort sp2 = null;
        var waitStart = DateTime.UtcNow;
        while ((DateTime.UtcNow - waitStart).TotalSeconds < 25.0) {
            try {
                var c = new SerialPort(port, baud, Parity.None, 8, StopBits.One);
                c.ReadTimeout = 100; c.WriteTimeout = 1000; c.DtrEnable = true; c.RtsEnable = true;
                c.Open();
                sp2 = c;
                break;
            } catch {
                Thread.Sleep(1000);
            }
        }
        if (sp2 == null) throw new Exception("Timed out waiting for " + port + " after reboot");

        using (sp2) {
            var ps = new Parser(); byte seq = 0; byte sysId, compId;
            if (!WaitHeartbeat(sp2, ps, out sysId, out compId, 8.0)) {
                throw new Exception("No HEARTBEAT after reboot");
            }
            Console.WriteLine("[OK] Reconnected after reboot: sys=" + sysId + " comp=" + compId);
            DumpAllParams(sp2, ps, ref seq, sysId, compId, outFile);

            RunNsh(sp2, ps, ref seq, "", 600);
            foreach (var kv in parsed) {
                RunNsh(sp2, ps, ref seq, "param show " + kv.Key, 1500);
            }
            RunNsh(sp2, ps, ref seq, "mavlink status", 2200);
            RunNsh(sp2, ps, ref seq, "serial_probe status", 1500);
            RunNsh(sp2, ps, ref seq, "dmesg", 2500);
        }
    }
}
"@

Add-Type -TypeDefinition $code -Language CSharp

if ($Mode -eq "inspect") {
    [Px4UsbTool]::Inspect($PortName, $BaudRate, $OutFile)
} elseif ($Mode -eq "apply") {
    $pairs = $Params -split ','
    [Px4UsbTool]::ApplyAndVerify($PortName, $BaudRate, $pairs, $OutFile)
}
