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

namespace LughPhysics.Source.Joints;

/// <summary>
/// A revolute joint constrains two bodies to share a common point while they are
/// free to rotate about the point. The relative rotation about the shared point
/// is the joint angle. You can limit the relative rotation with a joint limit that
/// specifies a lower and upper angle. You can use a motor to drive the relative
/// rotation about the shared point. A maximum motor torque is provided so that
/// infinite forces are not generated.
/// </summary>
[PublicAPI]
public class RevoluteJoint : Joint
{
    private readonly float[] _tmp          = new float[ 2 ];
    private readonly Vector2 _localAnchorA = new();
    private readonly Vector2 _localAnchorB = new();

    // ========================================================================

    public RevoluteJoint( World world, long addr )
        : base( world, addr )
    {
    }

    /// <summary>
    /// Get the current joint angle in radians.
    /// </summary>
    public float GetJointAngle()
    {
        return jniGetJointAngle( CheckedAddr );
    }

    /// <summary>
    /// Get the current joint angle speed in radians per second.
    /// </summary>
    public float GetJointSpeed()
    {
        return jniGetJointSpeed( CheckedAddr );
    }

    /// <summary>
    /// Is the joint limit enabled?
    /// </summary>
    public bool IsLimitEnabled()
    {
        return jniIsLimitEnabled( CheckedAddr );
    }

    /// <summary>
    /// Enable/disable the joint limit.
    /// </summary>
    public void EnableLimit( bool flag )
    {
        jniEnableLimit( CheckedAddr, flag );
    }

    /// <summary>
    /// Get the lower joint limit in radians.
    /// </summary>
    public float GetLowerLimit()
    {
        return jniGetLowerLimit( CheckedAddr );
    }

    /// <summary>
    /// Get the upper joint limit in radians.
    /// </summary>
    public float GetUpperLimit()
    {
        return jniGetUpperLimit( CheckedAddr );
    }

    /// <summary>
    /// Set the joint limits in radians.
    /// </summary>
    /// <param name="lower"></param>
    /// <param name="upper"></param>
    public void SetLimits( float lower, float upper )
    {
        jniSetLimits( CheckedAddr, lower, upper );
    }

    /// <summary>
    /// Is the joint motor enabled?
    /// </summary>
    public bool IsMotorEnabled()
    {
        return jniIsMotorEnabled( CheckedAddr );
    }

    /// <summary>
    /// Enable/disable the joint motor.
    /// </summary>
    public void EnableMotor( bool flag )
    {
        jniEnableMotor( CheckedAddr, flag );
    }

    /// <summary>
    /// Set the motor speed in radians per second.
    /// </summary>
    public void SetMotorSpeed( float speed )
    {
        jniSetMotorSpeed( CheckedAddr, speed );
    }

    /// <summary>
    /// Get the motor speed in radians per second.
    /// </summary>
    public float GetMotorSpeed()
    {
        return jniGetMotorSpeed( CheckedAddr );
    }

    /// <summary>
    /// Set the maximum motor torque, usually in N-m.
    /// </summary>
    public void SetMaxMotorTorque( float torque )
    {
        jniSetMaxMotorTorque( CheckedAddr, torque );
    }

    /// <summary>
    /// Get the current motor torque, usually in N-m.
    /// </summary>
    public float GetMotorTorque( float invDt )
    {
        return jniGetMotorTorque( CheckedAddr, invDt );
    }

    public Vector2 GetLocalAnchorA()
    {
        jniGetLocalAnchorA( CheckedAddr, _tmp );
        
        _localAnchorA.Set( _tmp[ 0 ], _tmp[ 1 ] );

        return _localAnchorA;
    }

    public Vector2 GetLocalAnchorB()
    {
        jniGetLocalAnchorB( CheckedAddr, _tmp );

        _localAnchorB.Set( _tmp[ 0 ], _tmp[ 1 ] );

        return _localAnchorB;
    }

    /// <summary>
    /// Get the current motor torque, usually in N-m.
    /// </summary>
    public float GetReferenceAngle()
    {
        return jniGetReferenceAngle( CheckedAddr );
    }

    public float GetMaxMotorTorque()
    {
        return jniGetMaxMotorTorque( CheckedAddr );
    }
    // ========================================================================
    // ========================================================================

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetJointAngle", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetJointAngle( long addr );
    /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetJointAngle();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetJointSpeed", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetJointSpeed( long addr );
    /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetJointSpeed();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniIsLimitEnabled", CallingConvention = CallingConvention.Cdecl )]
    [return: MarshalAs( UnmanagedType.U1 )]
    private static extern bool jniIsLimitEnabled( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->IsLimitEnabled();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniEnableLimit", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniEnableLimit( long addr, [MarshalAs( UnmanagedType.U1 )] bool flag ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        joint->EnableLimit(flag);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetLowerLimit", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetLowerLimit( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetLowerLimit();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetUpperLimit", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetUpperLimit( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetUpperLimit();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniSetLimits", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetLimits( long addr, float lower, float upper ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        joint->SetLimits(lower, upper );
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniIsMotorEnabled", CallingConvention = CallingConvention.Cdecl )]
    [return: MarshalAs( UnmanagedType.U1 )]
    private static extern bool jniIsMotorEnabled( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->IsMotorEnabled();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniEnableMotor", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniEnableMotor( long addr, [MarshalAs( UnmanagedType.U1 )] bool flag ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        joint->EnableMotor(flag);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniSetMotorSpeed", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetMotorSpeed( long addr, float speed ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        joint->SetMotorSpeed(speed);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetMotorSpeed", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetMotorSpeed( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetMotorSpeed();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniSetMaxMotorTorque", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniSetMaxMotorTorque( long addr, float torque ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        joint->SetMaxMotorTorque(torque);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetMotorTorque", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetMotorTorque( long addr, float invDt ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetMotorTorque(invDt);
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetLocalAnchorA", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniGetLocalAnchorA( long addr, [In, Out] float[] anchor ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        anchor[0] = joint->GetLocalAnchorA().x;
        anchor[1] = joint->GetLocalAnchorA().y;
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetLocalAnchorB", CallingConvention = CallingConvention.Cdecl )]
    private static extern void jniGetLocalAnchorB( long addr, [In, Out] float[] anchor ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        anchor[0] = joint->GetLocalAnchorB().x;
        anchor[1] = joint->GetLocalAnchorB().y;
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetReferenceAngle", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetReferenceAngle( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetReferenceAngle();
    */

    [DllImport( Box2D.Box2DDllFile, EntryPoint = "lb2_RevoluteJoint_jniGetMaxMotorTorque", CallingConvention = CallingConvention.Cdecl )]
    private static extern float jniGetMaxMotorTorque( long addr ); /*
        b2RevoluteJoint* joint = (b2RevoluteJoint*)addr;
        return joint->GetMaxMotorTorque();
    */
}

// ============================================================================
// ============================================================================
