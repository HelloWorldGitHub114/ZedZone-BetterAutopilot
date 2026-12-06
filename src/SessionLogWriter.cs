using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using BepInEx;

namespace ZedZone.BetterAutopilot
{
    /// <summary>
    /// 按游戏启动场次隔离的轮转诊断日志写入器：
    /// 每次启用 VerboseLog 时在 BepInEx\logs\BetterAutopilot\ 创建带时间戳的独立文件，
    /// 自动保留最近 MaxSessionFiles 份历史日志，避免重启游戏或跑测试覆盖上次联机记录。
    /// </summary>
    internal static class SessionLogWriter
    {
        private const int MaxSessionFiles = 10;
        private const string FilePrefix = "autopilot_";
        private const string FilePattern = "autopilot_*.log";

        private static readonly object WriteLock = new object();
        private static StreamWriter s_writer;
        private static string s_currentPath;
        private static bool s_initialized;

        internal static string CurrentLogPath
        {
            get
            {
                lock (WriteLock) return s_currentPath;
            }
        }

        internal static void InitializeIfEnabled(bool enabled)
        {
            if (!enabled) return;

            lock (WriteLock)
            {
                if (s_initialized) return;
                s_initialized = true;

                try
                {
                    string root = Paths.BepInExRootPath;
                    if (string.IsNullOrWhiteSpace(root))
                        root = Path.GetDirectoryName(typeof(Plugin).Assembly.Location) ?? ".";

                    string logDir = Path.Combine(root, "logs", "BetterAutopilot");
                    Directory.CreateDirectory(logDir);

                    PruneOldLogs(logDir, MaxSessionFiles - 1);

                    string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss", CultureInfo.InvariantCulture);
                    string filePath = Path.Combine(logDir, $"{FilePrefix}{stamp}.log");
                    if (File.Exists(filePath))
                        filePath = Path.Combine(logDir, $"{FilePrefix}{stamp}_{Environment.ProcessId}.log");

                    var fs = new FileStream(filePath, FileMode.Create, FileAccess.Write, FileShare.Read);
                    s_writer = new StreamWriter(fs, new UTF8Encoding(false)) { AutoFlush = true };
                    s_currentPath = filePath;

                    s_writer.WriteLine($"# BetterAutopilot Session Log ({DateTime.Now:yyyy-MM-dd HH:mm:ss}) PID={Environment.ProcessId}");
                }
                catch (Exception ex)
                {
                    s_writer = null;
                    s_currentPath = null;
                    Plugin.Logs?.LogWarning($"[SessionLog] Failed to initialize rolling log file: {ex.Message}");
                }
            }
        }

        internal static void WriteLine(string category, string message)
        {
            lock (WriteLock)
            {
                if (s_writer == null) return;
                try
                {
                    string ts = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                    s_writer.WriteLine($"[{ts}] [{category}] {message}");
                }
                catch
                {
                    // 磁盘写满或句柄异常时静默关闭文件写入，避免影响游戏运行
                    CloseUnlocked();
                }
            }
        }

        internal static void Shutdown()
        {
            lock (WriteLock)
            {
                CloseUnlocked();
                s_initialized = false;
            }
        }

        private static void CloseUnlocked()
        {
            if (s_writer != null)
            {
                try
                {
                    s_writer.Flush();
                    s_writer.Dispose();
                }
                catch
                {
                    // 忽略关闭期 I/O 异常
                }
                s_writer = null;
            }
            s_currentPath = null;
        }

        private static void PruneOldLogs(string logDir, int keepCount)
        {
            try
            {
                var files = new DirectoryInfo(logDir)
                    .GetFiles(FilePattern)
                    .OrderByDescending(f => f.LastWriteTimeUtc)
                    .ThenByDescending(f => f.Name, StringComparer.Ordinal)
                    .ToList();

                for (int i = keepCount; i < files.Count; i++)
                {
                    try { files[i].Delete(); } catch { }
                }
            }
            catch
            {
                // 清理失败不影响当前会话日志写入
            }
        }
    }
}
