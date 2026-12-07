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

namespace LughPhysics.Source;

/// <summary>
/// A tiny block of unmanaged memory that the native Box2D shim writes results into
/// (positions, velocities, ...). It must be real native memory: the address is handed to
/// native code, so it cannot be a managed array/buffer that the GC is free to move.
/// </summary>
internal sealed class NativeScratch
{
    /// <summary>
    /// The native address to pass to the jni* functions.
    /// </summary>
    public long Address => ( long )_ptr;

    private readonly IntPtr _ptr;

    /// <summary>
    /// Creates a new block of unmanaged memory.
    /// </summary>
    /// <param name="sizeInBytes"></param>
    public NativeScratch( int sizeInBytes )
    {
        _ptr = Marshal.AllocHGlobal( sizeInBytes );

        for ( var i = 0; i < sizeInBytes; i++ )
        {
            Marshal.WriteByte( _ptr, i, 0 );
        }
    }

    /// <summary>
    /// Reads a float at the given byte offset.
    /// </summary>
    public float GetFloat( int byteOffset )
    {
        return BitConverter.Int32BitsToSingle( Marshal.ReadInt32( _ptr, byteOffset ) );
    }

    /// <inheritdoc />
    ~NativeScratch()
    {
        Marshal.FreeHGlobal( _ptr );
    }
}

// ============================================================================
// ============================================================================


