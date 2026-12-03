// BuildStampPreprocessor.cs — Generates Resources/BuildInfo.txt at build time.
using System;
using System.IO;
using System.Collections.Generic;
using System.Diagnostics;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEngine;

namespace F1Sim.Editor
{
    public class BuildStampPreprocessor : IPreprocessBuildWithReport
    {
        public int callbackOrder => 0;

        public void OnPreprocessBuild(BuildReport report)
        {
            GenerateBuildStamp(report);
        }

        public static string GenerateBuildStamp(BuildReport report = null)
        {
            string timestamp = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss");
            string gitHash = GetGitShortHash();
            bool isDirty = IsGitWorkingTreeDirty();
            string sourceFingerprint = ComputeSourceFingerprint("Assets/Scripts");
            string buildId = Guid.NewGuid().ToString("N").Substring(0, 8);
            string unityVer = Application.unityVersion;
            int versionCode = PlayerSettings.Android.bundleVersionCode;

            List<string> sceneNames = new List<string>();
            foreach (var s in EditorBuildSettings.scenes)
            {
                if (s.enabled)
                {
                    sceneNames.Add(Path.GetFileNameWithoutExtension(s.path));
                }
            }
            string sceneListStr = string.Join(";", sceneNames);

            string content =
                $"timestamp={timestamp}\n" +
                $"gitHash={gitHash}\n" +
                $"dirty={isDirty.ToString().ToLowerInvariant()}\n" +
                $"sourceFingerprint={sourceFingerprint}\n" +
                $"buildId={buildId}\n" +
                $"unityVersion={unityVer}\n" +
                $"versionCode={versionCode}\n" +
                $"scenes={sceneListStr}\n";

            string resDir = "Assets/Resources";
            if (!Directory.Exists(resDir)) Directory.CreateDirectory(resDir);

            string buildInfoPath = Path.Combine(resDir, "BuildInfo.txt");
            File.WriteAllText(buildInfoPath, content);
            AssetDatabase.ImportAsset("Assets/Resources/BuildInfo.txt", ImportAssetOptions.ForceUpdate);

            string dirtyTag = isDirty ? "dirty" : "clean";
            UnityEngine.Debug.Log($"[BuildStamp] Generated BuildInfo: {timestamp} {gitHash}-{dirtyTag} src={sourceFingerprint} id={buildId} | Unity {unityVer} | v{versionCode} | Scenes: {sceneListStr}");
            return content;
        }

        public static bool IsGitWorkingTreeDirty()
        {
            try
            {
                var psi = new ProcessStartInfo("git", "status --porcelain")
                {
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    UseShellExecute = false,
                    CreateNoWindow = true
                };
                using var p = Process.Start(psi);
                if (p != null)
                {
                    string output = p.StandardOutput.ReadToEnd().Trim();
                    p.WaitForExit(3000);
                    if (p.ExitCode == 0)
                    {
                        return !string.IsNullOrEmpty(output);
                    }
                }
            }
            catch (Exception ex)
            {
                UnityEngine.Debug.LogWarning($"[BuildStamp] git status failed: {ex.Message}");
            }
            return true; // Unknown git state conservatively marked dirty
        }

        public static string ComputeSourceFingerprint(string scriptsRoot)
        {
            try
            {
                if (!Directory.Exists(scriptsRoot)) return "nosrc";
                string[] files = Directory.GetFiles(scriptsRoot, "*.cs", SearchOption.AllDirectories);
                Array.Sort(files, StringComparer.OrdinalIgnoreCase);

                using var sha = System.Security.Cryptography.SHA256.Create();
                foreach (string f in files)
                {
                    string normPath = f.Replace('\\', '/');
                    byte[] pathBytes = System.Text.Encoding.UTF8.GetBytes(normPath + "\n");
                    sha.TransformBlock(pathBytes, 0, pathBytes.Length, null, 0);

                    byte[] fileBytes = File.ReadAllBytes(f);
                    sha.TransformBlock(fileBytes, 0, fileBytes.Length, null, 0);
                }
                sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
                return BitConverter.ToString(sha.Hash).Replace("-", "").ToLowerInvariant().Substring(0, 12);
            }
            catch (Exception ex)
            {
                UnityEngine.Debug.LogWarning($"[BuildStamp] source fingerprint failed: {ex.Message}");
                return "errsrc";
            }
        }

        public static string GetGitShortHash()
        {
            try
            {
                var psi = new ProcessStartInfo("git", "rev-parse --short HEAD")
                {
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    UseShellExecute = false,
                    CreateNoWindow = true
                };
                using var p = Process.Start(psi);
                if (p != null)
                {
                    string output = p.StandardOutput.ReadToEnd().Trim();
                    p.WaitForExit(3000);
                    if (p.ExitCode == 0 && !string.IsNullOrEmpty(output))
                    {
                        return output;
                    }
                }
            }
            catch (Exception ex)
            {
                UnityEngine.Debug.LogWarning($"[BuildStamp] git rev-parse failed: {ex.Message}");
            }
            return "nogit";
        }
    }
}

