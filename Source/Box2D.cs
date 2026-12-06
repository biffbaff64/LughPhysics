// ///////////////////////////////////////////////////////////////////////////////
// MIT License
//
// Copyright (c) 2024 Circa64 Software Projects / Richard Ikin.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
// ///////////////////////////////////////////////////////////////////////////////

using System.Reflection;
using System.Runtime.InteropServices;

namespace LughPhysics.Source;

[PublicAPI]
public class Box2D
{
    /// <summary>
    /// Logical name of the native Box2D shim (built from the <c>native/</c> folder). The
    /// runtime maps this to <c>lughbox2d.dll</c>, <c>liblughbox2d.so</c> or
    /// <c>liblughbox2d.dylib</c> depending on the platform.
    /// </summary>
    public const string Box2DDllFile = "lughbox2d";

    // ========================================================================

    private static readonly object SyncRoot = new();
    private static          bool   _initialised;

    // ========================================================================

    private Box2D()
    {
    }

    /// <summary>
    /// Initialise the Box2D native library. This must be called before any of the box2d
    /// classes/methods can be used, with the exception of the <see cref="World"/> class,
    /// which will also cause the Box2D natives to be loaded. Safe to call more than once.
    /// </summary>
    public static void Init()
    {
        if ( _initialised ) return;

        lock ( SyncRoot )
        {
            if ( _initialised ) return;

            NativeLibrary.SetDllImportResolver( typeof( Box2D ).Assembly, ResolveNativeLibrary );

            _initialised = true;
        }
    }

    /// <summary>
    /// Probes the usual places for the native shim. Returning <see cref="IntPtr.Zero"/>
    /// lets the runtime fall back to its default probing (application directory,
    /// NuGet <c>runtimes/&lt;rid&gt;/native</c>, system paths).
    /// </summary>
    private static IntPtr ResolveNativeLibrary( string libraryName, Assembly assembly, DllImportSearchPath? searchPath )
    {
        if ( libraryName != Box2DDllFile ) return IntPtr.Zero;

        string fileName;
        string os;

        if ( OperatingSystem.IsWindows() )
        {
            fileName = "lughbox2d.dll";
            os       = "win";
        }
        else if ( OperatingSystem.IsMacOS() )
        {
            fileName = "liblughbox2d.dylib";
            os       = "osx";
        }
        else
        {
            fileName = "liblughbox2d.so";
            os       = "linux";
        }

        string arch    = RuntimeInformation.ProcessArchitecture.ToString().ToLowerInvariant();
        string baseDir = AppContext.BaseDirectory;
        string asmDir  = Path.GetDirectoryName( assembly.Location ) ?? baseDir;

        string[] candidates =
        [
            Path.Combine( baseDir, fileName ),
            Path.Combine( baseDir, "runtimes", $"{os}-{arch}", "native", fileName ),
            Path.Combine( asmDir, fileName ),
            Path.Combine( asmDir, "runtimes", $"{os}-{arch}", "native", fileName ),
        ];

        foreach ( string path in candidates )
        {
            if ( File.Exists( path ) && NativeLibrary.TryLoad( path, out IntPtr handle ) )
            {
                return handle;
            }
        }

        return IntPtr.Zero;
    }
}

// ============================================================================
// ============================================================================
