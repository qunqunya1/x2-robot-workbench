using System;
using System.IO;
using System.Security.Cryptography;

internal static class AskPass
{
    private static readonly string CredentialPath = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "X2Control", "robot-ssh.dpapi");

    private static int Main(string[] arguments)
    {
        if (arguments.Length != 1) return 1;
        if (arguments[0] == "--store") return StoreCredential();

        var host = Environment.GetEnvironmentVariable("X2_WORKBENCH_SSH_HOST");
        if ((host != "10.0.1.41" && host != "192.168.31.149") ||
            !string.Equals(arguments[0].TrimEnd(), "agi@" + host + "'s password:", StringComparison.Ordinal))
            return 1;

        byte[] password = null;
        try
        {
            password = ProtectedData.Unprotect(File.ReadAllBytes(CredentialPath), null, DataProtectionScope.CurrentUser);
            using (var output = Console.OpenStandardOutput())
            {
                output.Write(password, 0, password.Length);
                output.WriteByte((byte)'\n');
            }
            return 0;
        }
        catch (IOException) { return CredentialUnavailable(); }
        catch (UnauthorizedAccessException) { return CredentialUnavailable(); }
        catch (CryptographicException) { return CredentialUnavailable(); }
        finally
        {
            if (password != null) Array.Clear(password, 0, password.Length);
        }
    }

    private static int StoreCredential()
    {
        if (!Console.IsInputRedirected) return 1;
        var buffer = new byte[1025];
        byte[] password = null;
        string temporary = null;
        try
        {
            int size = 0, count;
            using (var input = Console.OpenStandardInput())
                while (size < buffer.Length && (count = input.Read(buffer, size, buffer.Length - size)) != 0)
                    size += count;
            if (size == 0 || size == buffer.Length) return 1;
            for (var i = 0; i < size; i++)
                if (buffer[i] == 0 || buffer[i] == '\r' || buffer[i] == '\n') return 1;
            password = new byte[size];
            Buffer.BlockCopy(buffer, 0, password, 0, size);
            Directory.CreateDirectory(Path.GetDirectoryName(CredentialPath));
            temporary = CredentialPath + "." + Guid.NewGuid().ToString("N");
            File.WriteAllBytes(temporary, ProtectedData.Protect(password, null, DataProtectionScope.CurrentUser));
            if (File.Exists(CredentialPath)) File.Replace(temporary, CredentialPath, null);
            else File.Move(temporary, CredentialPath);
            return 0;
        }
        catch (IOException) { return CredentialUnavailable(); }
        catch (UnauthorizedAccessException) { return CredentialUnavailable(); }
        catch (CryptographicException) { return CredentialUnavailable(); }
        finally
        {
            Array.Clear(buffer, 0, buffer.Length);
            if (password != null) Array.Clear(password, 0, password.Length);
            if (temporary != null && File.Exists(temporary)) File.Delete(temporary);
        }
    }

    private static int CredentialUnavailable()
    {
        Console.Error.WriteLine("X2 SSH credential is unavailable for this Windows user.");
        return 1;
    }
}
