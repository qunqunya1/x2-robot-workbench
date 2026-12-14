using System;
using System.ComponentModel;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text;

namespace X2Desktop
{
    internal sealed class ProgramRun : IDisposable
    {
        internal static readonly string[] RobotSshOptions = {
            "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=8", "-o", "BatchMode=no",
            "-o", "PreferredAuthentications=publickey,password", "-o", "NumberOfPasswordPrompts=1"
        };
        private IntPtr job;
        private readonly Process process;
        public bool Exited { get { return process.HasExited; } }
        public int ExitCode { get { return process.ExitCode; } }
        public void DrainOutput() { process.WaitForExit(); }

        private ProgramRun(Process process)
        {
            this.process = process;
            job = CreateJobObject(IntPtr.Zero, null);
            if (job == IntPtr.Zero) throw new Win32Exception();
            var limits = new JobLimits();
            limits.Basic.LimitFlags = 0x2000; // Kill local child processes when the app exits.
            if (!SetInformationJobObject(job, 9, ref limits, Marshal.SizeOf(typeof(JobLimits))))
            {
                var error = new Win32Exception();
                CloseHandle(job);
                throw error;
            }
        }

        public static ProgramRun Start(string executable, string[] arguments, string folder, Action<string> log,
            string input = null, bool keepInput = false, string robotSshHost = null)
        {
            var info = new ProcessStartInfo(executable, string.Join(" ", arguments.Select(Quote)))
            {
                UseShellExecute = false,
                CreateNoWindow = true,
                WorkingDirectory = folder,
                RedirectStandardInput = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            if (robotSshHost != null)
            {
                info.EnvironmentVariables["SSH_ASKPASS"] = PrepareAskPass();
                info.EnvironmentVariables["SSH_ASKPASS_REQUIRE"] = "force";
                info.EnvironmentVariables["X2_WORKBENCH_SSH_HOST"] = robotSshHost;
            }
            info.EnvironmentVariables["PYTHONUTF8"] = "1";
            var process = new Process { StartInfo = info };
            process.OutputDataReceived += (sender, e) => { if (e.Data != null) log(e.Data); };
            process.ErrorDataReceived += (sender, e) => { if (e.Data != null) log(e.Data); };
            var run = new ProgramRun(process);
            try
            {
                process.Start();
                if (!AssignProcessToJobObject(run.job, process.Handle) && !process.HasExited)
                    throw new Win32Exception();
                process.BeginOutputReadLine();
                process.BeginErrorReadLine();
                if (input != null)
                {
                    var bytes = Encoding.UTF8.GetBytes(input);
                    process.StandardInput.BaseStream.Write(bytes, 0, bytes.Length);
                    process.StandardInput.BaseStream.Flush();
                }
                if (!keepInput) process.StandardInput.Close();
                return run;
            }
            catch
            {
                try { if (!process.HasExited) process.Kill(); }
                catch (InvalidOperationException) { }
                finally { run.Dispose(); }
                throw;
            }
        }

        public static string PowerShellCommand(string file, params string[] arguments)
        {
            var command = "[Console]::OutputEncoding = [Text.Encoding]::UTF8\n& '" + file.Replace("'", "''") + "'";
            foreach (var argument in arguments)
                command += argument.StartsWith("-", StringComparison.Ordinal) ? " " + argument : " '" + argument.Replace("'", "''") + "'";
            return Convert.ToBase64String(Encoding.Unicode.GetBytes(command + "\nif ($LASTEXITCODE) { exit $LASTEXITCODE }"));
        }

        private static string PrepareAskPass()
        {
            // Windows OpenSSH cannot spawn AskPass directly from this Unicode project path.
            var helper = File.ReadAllBytes(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "X2AskPass.exe"));
            string version;
            using (var sha = SHA256.Create())
                version = BitConverter.ToString(sha.ComputeHash(helper)).Replace("-", "").Substring(0, 16);
            var folder = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "X2Control", "ssh-auth", version);
            var target = Path.Combine(folder, "X2AskPass.exe");
            Directory.CreateDirectory(folder);
            if (!File.Exists(target))
            {
                var candidate = target + "." + Guid.NewGuid().ToString("N");
                try
                {
                    File.WriteAllBytes(candidate, helper);
                    try { File.Move(candidate, target); }
                    catch (IOException) { if (!File.Exists(target)) throw; }
                }
                finally { File.Delete(candidate); }
            }
            return target;
        }

        private static string Quote(string value)
        {
            var result = new StringBuilder("\"");
            var slashes = 0;
            foreach (var c in value)
            {
                if (c == '\\') { slashes++; continue; }
                result.Append('\\', c == '"' ? slashes * 2 + 1 : slashes);
                result.Append(c);
                slashes = 0;
            }
            return result.Append('\\', slashes * 2).Append('"').ToString();
        }

        public void SendLine(string line)
        {
            try
            {
                process.StandardInput.WriteLine(line);
                process.StandardInput.Flush();
            }
            catch (IOException) { }
            catch (InvalidOperationException) { }
        }

        public void Dispose()
        {
            if (job == IntPtr.Zero) return;
            CloseHandle(job);
            job = IntPtr.Zero;
            process.Dispose();
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct BasicLimits
        {
            public long ProcessTime, JobTime;
            public uint LimitFlags;
            public UIntPtr MinimumWorkingSet, MaximumWorkingSet;
            public uint ActiveProcessLimit;
            public UIntPtr Affinity;
            public uint PriorityClass, SchedulingClass;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct JobLimits
        {
            public BasicLimits Basic;
            public ulong ReadOperations, WriteOperations, OtherOperations, ReadBytes, WriteBytes, OtherBytes;
            public UIntPtr ProcessMemory, JobMemory, PeakProcessMemory, PeakJobMemory;
        }

        [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern IntPtr CreateJobObject(IntPtr attributes, string name);
        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetInformationJobObject(IntPtr handle, int kind, ref JobLimits limits, int length);
        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool AssignProcessToJobObject(IntPtr job, IntPtr process);
        [DllImport("kernel32.dll")]
        private static extern bool CloseHandle(IntPtr handle);
    }
}
