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

[PublicAPI]
public class Contact
{
    /// the address 
    public long Addr;

    /// the world 
    protected World World;

    /// the world manifold 
    protected WorldManifold WorldManifold = new WorldManifold();

    // ========================================================================

    private float[] _tmp = new float[ 8 ];

    // ========================================================================

    /// <summary>
    /// Creates a new contact object.
    /// </summary>
    /// <param name="world"> The world that owns this contact. </param>
    /// <param name="addr"> The native address of the contact. </param>
    public Contact( World world, long addr )
    {
        this.Addr  = addr;
        this.World = world;
    }

    /// <summary>
    /// Get the world manifold. 
    /// </summary>
    public WorldManifold GetWorldManifold()
    {
        int numContactPoints = jniGetWorldManifold( CheckedAddr, _tmp );

        WorldManifold.NumContactPoints = numContactPoints;
        WorldManifold.Normal.Set( _tmp[ 0 ], _tmp[ 1 ] );

        for ( int i = 0; i < numContactPoints; i++ )
        {
            Vector2 point = WorldManifold.ContactPoints[ i ];
            point.X = _tmp[ 2 + ( i * 2 ) ];
            point.Y = _tmp[ 2 + ( i * 2 ) + 1 ];
        }

        WorldManifold.Separations[ 0 ] = _tmp[ 6 ];
        WorldManifold.Separations[ 1 ] = _tmp[ 7 ];

        return WorldManifold;
    }

    /// <summary>
    /// 
    /// </summary>
    /// <returns></returns>
    public bool IsTouching()
    {
        return jniIsTouching( CheckedAddr );
    }

    /// <summary>
    /// Enable/disable this contact. This can be used inside the pre-solve contact listener.
    /// The contact is only disabled for the current time step (or sub-step in continuous
    /// collisions). 
    /// </summary>
    public void SetEnabled( bool flag )
    {
        jniSetEnabled( CheckedAddr, flag );
    }

    /// <summary>
    /// Has this contact been disabled? 
    /// </summary>
    public bool IsEnabled()
    {
        return jniIsEnabled( CheckedAddr );
    }

    /// <summary>
    /// Get the first fixture in this contact. 
    /// </summary>
    public Fixture GetFixtureA()
    {
        return World.Fixtures[ jniGetFixtureA( CheckedAddr ) ];
    }

    /// <summary>
    /// Get the second fixture in this contact. 
    /// </summary>
    public Fixture GetFixtureB()
    {
        return World.Fixtures[ jniGetFixtureB( CheckedAddr ) ];
    }

    /// <summary>
    /// Get the child primitive index for fixture A. 
    /// </summary>
    public int GetChildIndexA()
    {
        return jniGetChildIndexA( CheckedAddr );
    }

    /// <summary>
    /// Get the child primitive index for fixture B. 
    /// </summary>
    public int GetChildIndexB()
    {
        return jniGetChildIndexB( CheckedAddr );
    }

    /// <summary>
    /// Override the default friction mixture. You can call this in b2ContactListener::PreSolve.
    /// This value persists until set or reset. 
    /// </summary>
    public void SetFriction( float friction )
    {
        jniSetFriction( CheckedAddr, friction );
    }

    /// <summary>
    /// Get the friction. 
    /// </summary>
    public float GetFriction()
    {
        return jniGetFriction( CheckedAddr );
    }

    /// <summary>
    /// Reset the friction mixture to the default value. 
    /// </summary>
    public void ResetFriction()
    {
        jniResetFriction( CheckedAddr );
    }

    /// <summary>
    /// Override the default restitution mixture. You can call this in b2ContactListener::PreSolve.
    /// The value persists until you set or reset. 
    /// </summary>
    public void SetRestitution( float restitution )
    {
        jniSetRestitution( CheckedAddr, restitution );
    }

    /// <summary>
    /// Get the restitution. 
    /// </summary>
    public float GetRestitution()
    {
        return jniGetRestitution( CheckedAddr );
    }

    /// <summary>
    /// Reset the restitution to the default value. 
    /// </summary>
    public void ResetRestitution()
    {
        jniResetRestitution( CheckedAddr );
    }

    /// <summary>
    /// Get the tangent speed. 
    /// </summary>
    public float GetTangentSpeed()
    {
        return jniGetTangentSpeed( CheckedAddr );
    }

    /// <summary>
    /// Set the tangent speed. 
    /// </summary>
    public void SetTangentSpeed( float speed )
    {
        jniSetTangentSpeed( CheckedAddr, speed );
    }

    /// <summary>
    /// Gets the native contact address, throwing an exception if the contact is no longer valid.
    /// </summary>
    /// <exception cref="ObjectDisposedException">
    /// Thrown when the contact address is zero because the owning world has been disposed.
    /// </exception>
    private long CheckedAddr => Addr != 0
                                    ? Addr
                                    : throw new ObjectDisposedException( nameof( Contact ),
                                                                         "This contact is no longer valid: "
                                                                       + "its World was disposed." );

    // ========================================================================
    // ========================================================================
    
    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetWorldManifold", CallingConvention = CallingConvention.Cdecl )]
    private static extern int jniGetWorldManifold( long addr, [In, Out] float[] tmp );
    /*
        b2Contact* contact = (b2Contact*)addr;
        b2WorldManifold manifold;
        contact->GetWorldManifold(&manifold);
        int numPoints = contact->GetManifold()->pointCount;

        tmp[0] = manifold.normal.x;
        tmp[1] = manifold.normal.y;

        for( int i = 0; i < numPoints; i++ )
        {
            tmp[2 + i*2] = manifold.points[i].x;
            tmp[2 + i*2+1] = manifold.points[i].y;
        }

        tmp[6] = manifold.separations[0];
        tmp[7] = manifold.separations[1];

        return numPoints;
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniIsTouching", CallingConvention = CallingConvention.Cdecl )]
    [return: MarshalAs( UnmanagedType.U1 )]
    private static extern bool jniIsTouching( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->IsTouching();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniSetEnabled", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetEnabled( long addr, [MarshalAs( UnmanagedType.U1 )] bool flag );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->SetEnabled(flag);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniIsEnabled", CallingConvention = CallingConvention.Cdecl )]
    [return: MarshalAs( UnmanagedType.U1 )]
    private static extern bool jniIsEnabled( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->IsEnabled();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetFixtureA", CallingConvention = CallingConvention.Cdecl )]
    private static extern long jniGetFixtureA( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return (jlong)contact->GetFixtureA();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetFixtureB", CallingConvention = CallingConvention.Cdecl )]
    private static extern long jniGetFixtureB( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return (jlong)contact->GetFixtureB();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetChildIndexA", CallingConvention = CallingConvention.Cdecl )]
    private static extern int jniGetChildIndexA( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->GetChildIndexA();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetChildIndexB", CallingConvention = CallingConvention.Cdecl )]
    private static extern int jniGetChildIndexB( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->GetChildIndexB();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniSetFriction", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetFriction( long addr, float friction );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->SetFriction(friction);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetFriction", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetFriction( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->GetFriction();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniResetFriction", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniResetFriction( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->ResetFriction();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniSetRestitution", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetRestitution( long addr, float restitution );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->SetRestitution(restitution);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetRestitution", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetRestitution( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->GetRestitution();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniResetRestitution", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniResetRestitution( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->ResetRestitution();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniSetTangentSpeed", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetTangentSpeed( long addr, float speed );
    /*
        b2Contact* contact = (b2Contact*)addr;
        contact->SetTangentSpeed(speed);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_Contact_jniGetTangentSpeed", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetTangentSpeed( long addr );
    /*
        b2Contact* contact = (b2Contact*)addr;
        return contact->GetTangentSpeed();
    */
}

// ============================================================================
// ============================================================================
